// SPDX-License-Identifier: GPL-2.0
/*
 * bptap: a read-only copy of the gen 2's backplate UART.
 *
 * nlclient owns /dev/ttyO2, the UART to the backplate, which reports the
 * near and far PIRs, temperature, humidity, light and the wires to it. This
 * module copies what crosses that UART, both ways, to two character
 * devices, without changing it:
 *
 *   /dev/backplate-rx   bytes the backplate sent (and bytes put into the
 *                       receive queue with TIOCSTI, as nestlocal's motion)
 *   /dev/backplate-tx   bytes nlclient sent to the backplate
 *
 * It holds the tty open, so the tty and its line discipline stay as they
 * are, and points that one tty at copies of its line discipline's and
 * driver's operations whose receive_buf and write copy the bytes and call
 * the originals. Every other tty keeps the shared operations. Bytes are kept
 * only while a device is open, one reader each; a reader that falls more
 * than a buffer behind loses bytes, counted in the module's rx_dropped and
 * tx_dropped parameters. Unloading puts the original operations back.
 *
 *     insmod bptap.ko [tty=/dev/ttyO2]
 */
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/kfifo.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/sched.h>
#include <linux/spinlock.h>
#include <linux/tty.h>
#include <linux/tty_ldisc.h>
#include <linux/wait.h>

#define BUFFER_SIZE 16384

static char *tty_path = "/dev/ttyO2";
module_param_named(tty, tty_path, charp, 0444);
MODULE_PARM_DESC(tty, "the backplate UART");

static unsigned long rx_bytes, tx_bytes, rx_dropped, tx_dropped;
module_param(rx_bytes, ulong, 0444);
module_param(tx_bytes, ulong, 0444);
module_param(rx_dropped, ulong, 0444);
module_param(tx_dropped, ulong, 0444);

struct tap {
	const char *name;
	struct miscdevice misc;
	DECLARE_KFIFO(fifo, unsigned char, BUFFER_SIZE);
	spinlock_t lock;     /* the fifo's writers and the open flag */
	struct mutex reader; /* the fifo's reader */
	wait_queue_head_t wait;
	int open;
	unsigned long *bytes, *dropped;
};

static struct tap rx = {.name = "backplate-rx", .bytes = &rx_bytes, .dropped = &rx_dropped};
static struct tap tx = {.name = "backplate-tx", .bytes = &tx_bytes, .dropped = &tx_dropped};

static struct file *held;
static struct tty_struct *tty;
static struct tty_ldisc *ldisc;
static struct tty_ldisc_ops *ldisc_ops, ldisc_copy;
static const struct tty_operations *tty_ops;
static struct tty_operations tty_copy;
static atomic_t in_flight = ATOMIC_INIT(0);

/* Called with interrupts off where the UART pushes from its interrupt. */
static void copy(struct tap *t, const unsigned char *bytes, int count)
{
	unsigned long flags;
	unsigned int in;

	if (count <= 0)
		return;
	spin_lock_irqsave(&t->lock, flags);
	*t->bytes += count;
	if (t->open) {
		in = kfifo_in(&t->fifo, bytes, count);
		*t->dropped += count - in;
	}
	spin_unlock_irqrestore(&t->lock, flags);
	wake_up_interruptible(&t->wait);
}

static void tap_receive_buf(struct tty_struct *t, const unsigned char *cp, char *fp, int count)
{
	atomic_inc(&in_flight);
	if (t == tty)
		copy(&rx, cp, count);
	ldisc_ops->receive_buf(t, cp, fp, count);
	atomic_dec(&in_flight);
}

static int tap_write(struct tty_struct *t, const unsigned char *buf, int count)
{
	int written;

	atomic_inc(&in_flight);
	written = tty_ops->write(t, buf, count);
	if (t == tty)
		copy(&tx, buf, written);
	atomic_dec(&in_flight);
	return written;
}

static struct tap *tap_of(struct file *f) { return container_of(f->private_data, struct tap, misc); }

static int tap_open(struct inode *inode, struct file *f)
{
	struct tap *t = tap_of(f);
	unsigned long flags;
	int busy;

	spin_lock_irqsave(&t->lock, flags);
	busy = t->open;
	if (!busy) {
		kfifo_reset(&t->fifo);
		t->open = 1;
	}
	spin_unlock_irqrestore(&t->lock, flags);
	return busy ? -EBUSY : nonseekable_open(inode, f);
}

static int tap_release(struct inode *inode, struct file *f)
{
	struct tap *t = tap_of(f);
	unsigned long flags;

	spin_lock_irqsave(&t->lock, flags);
	t->open = 0;
	spin_unlock_irqrestore(&t->lock, flags);
	return 0;
}

static ssize_t tap_read(struct file *f, char __user *buf, size_t len, loff_t *pos)
{
	struct tap *t = tap_of(f);
	unsigned int copied;
	int ret;

	for (;;) {
		if (mutex_lock_interruptible(&t->reader))
			return -ERESTARTSYS;
		ret = kfifo_to_user(&t->fifo, buf, len, &copied);
		mutex_unlock(&t->reader);
		if (ret)
			return ret;
		if (copied)
			return copied;
		if (f->f_flags & O_NONBLOCK)
			return -EAGAIN;
		if (wait_event_interruptible(t->wait, !kfifo_is_empty(&t->fifo)))
			return -ERESTARTSYS;
	}
}

static unsigned int tap_poll(struct file *f, poll_table *wait)
{
	struct tap *t = tap_of(f);

	poll_wait(f, &t->wait, wait);
	return kfifo_is_empty(&t->fifo) ? 0 : POLLIN | POLLRDNORM;
}

static const struct file_operations tap_fops = {
    .owner = THIS_MODULE,
    .open = tap_open,
    .release = tap_release,
    .read = tap_read,
    .poll = tap_poll,
    .llseek = no_llseek,
};

static int tap_register(struct tap *t)
{
	INIT_KFIFO(t->fifo);
	spin_lock_init(&t->lock);
	mutex_init(&t->reader);
	init_waitqueue_head(&t->wait);
	t->misc.minor = MISC_DYNAMIC_MINOR;
	t->misc.name = t->name;
	t->misc.fops = &tap_fops;
	return misc_register(&t->misc);
}

static int __init bptap_init(void)
{
	int err;

	held = filp_open(tty_path, O_RDONLY | O_NOCTTY | O_NONBLOCK, 0);
	if (IS_ERR(held)) {
		pr_err("bptap: %s: %ld\n", tty_path, PTR_ERR(held));
		return PTR_ERR(held);
	}
	if (!held->private_data || !((struct tty_file_private *)held->private_data)->tty) {
		pr_err("bptap: %s is not a tty\n", tty_path);
		err = -ENOTTY;
		goto close;
	}
	tty = ((struct tty_file_private *)held->private_data)->tty;

	err = tap_register(&rx);
	if (err)
		goto close;
	err = tap_register(&tx);
	if (err)
		goto rx;

	ldisc = tty_ldisc_ref(tty);
	if (!ldisc) {
		pr_err("bptap: %s has no line discipline\n", tty->name);
		err = -EIO;
		goto tx;
	}
	ldisc_ops = ldisc->ops;
	ldisc_copy = *ldisc_ops;
	ldisc_copy.receive_buf = tap_receive_buf;
	/*
	 * Should the tty drop this ldisc while the copy is in place, putting
	 * it takes no reference from this module and none from the original.
	 */
	ldisc_copy.owner = NULL;
	tty_ops = tty->ops;
	tty_copy = *tty_ops;
	tty_copy.write = tap_write;
	ldisc->ops = &ldisc_copy;
	tty->ops = &tty_copy;
	tty_ldisc_deref(ldisc);

	pr_info("bptap: copying %s (line discipline %s, driver %s) to /dev/%s and /dev/%s\n", tty->name,
	        ldisc_ops->name ? ldisc_ops->name : "?",
	        tty->driver->driver_name ? tty->driver->driver_name : tty->driver->name, rx.name, tx.name);
	return 0;
tx:
	misc_deregister(&tx.misc);
rx:
	misc_deregister(&rx.misc);
close:
	filp_close(held, NULL);
	return err;
}

static void __exit bptap_exit(void)
{
	struct tty_ldisc *ld = tty_ldisc_ref_wait(tty);

	/* The ldisc is replaced only if the tty changed or reset its discipline. */
	if (ld == ldisc && ld->ops == &ldisc_copy)
		ld->ops = ldisc_ops;
	tty_ldisc_deref(ld);
	if (tty->ops == &tty_copy)
		tty->ops = tty_ops;
	/* Calls that read the copies before they were swapped back. */
	synchronize_sched();
	while (atomic_read(&in_flight))
		msleep(1);
	msleep(20);

	misc_deregister(&tx.misc);
	misc_deregister(&rx.misc);
	filp_close(held, NULL);
	pr_info("bptap: stopped; %lu bytes received, %lu sent\n", rx_bytes, tx_bytes);
}

module_init(bptap_init);
module_exit(bptap_exit);
MODULE_DESCRIPTION("Read-only copy of the gen 2 backplate UART");
MODULE_LICENSE("GPL");
