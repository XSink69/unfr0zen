// SPDX-License-Identifier: GPL-2.0
/*
 * bplog: prints the backplate frames bptap.ko copies, one per line.
 *
 *   d5 aa 96 | type, u16 LE | length, u16 LE | payload | CRC-16/XMODEM, u16 LE
 *
 *     bplog [-c] [-t TYPE]...
 *
 *   -c   print a frame only when its payload differs from the last one of
 *        the same direction and type
 *   -t   only these types (decimal); may be given more than once
 *
 * Each line is the local time, the direction (rx: from the backplate, tx: to
 * it), the type, the length and the payload in hex; "crc!" marks a frame
 * whose CRC fails (such as one nestlocal's TIOCSTI landed inside), and
 * "skip N" bytes that were not part of a frame. On Ctrl-C it prints how
 * many frames of each type it saw.
 */
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#define MAX_PAYLOAD 1024
#define MAX_TYPES   64

struct stream {
	const char *name; /* rx or tx */
	const char *device;
	int fd;
	unsigned char buf[2 * (MAX_PAYLOAD + 16)];
	size_t len;
	unsigned long skipped;
};

struct seen {
	int dir;
	unsigned type;
	unsigned long frames, bad;
	unsigned min_len, max_len;
	unsigned last_len;
	unsigned char last[MAX_PAYLOAD];
};

static struct seen seen[MAX_TYPES];
static int nseen;
static int changes_only;
static unsigned only[32];
static int nonly;
static volatile sig_atomic_t stop;

static void on_signal(int sig)
{
	(void)sig;
	stop = 1;
}

static unsigned short crc16_xmodem(const unsigned char *p, size_t n)
{
	unsigned short crc = 0;
	while (n--) {
		crc ^= (unsigned short)(*p++ << 8);
		for (int i = 0; i < 8; i++)
			crc = crc & 0x8000 ? (unsigned short)((crc << 1) ^ 0x1021) : (unsigned short)(crc << 1);
	}
	return crc;
}

static void stamp(char *out, size_t n)
{
	struct timeval tv;
	struct tm tm;
	gettimeofday(&tv, NULL);
	localtime_r(&tv.tv_sec, &tm);
	snprintf(out, n, "%02d:%02d:%02d.%03d", tm.tm_hour, tm.tm_min, tm.tm_sec, (int)(tv.tv_usec / 1000));
}

static struct seen *lookup(int dir, unsigned type)
{
	for (int i = 0; i < nseen; i++)
		if (seen[i].dir == dir && seen[i].type == type)
			return &seen[i];
	if (nseen == MAX_TYPES)
		return NULL;
	struct seen *s = &seen[nseen++];
	memset(s, 0, sizeof(*s));
	s->dir = dir;
	s->type = type;
	s->min_len = ~0u;
	return s;
}

static int wanted(unsigned type)
{
	if (!nonly)
		return 1;
	for (int i = 0; i < nonly; i++)
		if (only[i] == type)
			return 1;
	return 0;
}

static void frame(int dir, const char *name, unsigned type, const unsigned char *payload, unsigned len, int crc_ok)
{
	struct seen *s = lookup(dir, type);
	int same = 0;
	if (s) {
		same = s->frames && s->last_len == len && !memcmp(s->last, payload, len);
		s->frames++;
		s->bad += !crc_ok;
		if (len < s->min_len)
			s->min_len = len;
		if (len > s->max_len)
			s->max_len = len;
		s->last_len = len;
		memcpy(s->last, payload, len);
	}
	if (!wanted(type) || (changes_only && same && crc_ok))
		return;
	char t[32];
	stamp(t, sizeof(t));
	printf("%s %s type=%-3u len=%-3u", t, name, type, len);
	for (unsigned i = 0; i < len; i++)
		printf("%s%02x", i % 4 ? "" : " ", payload[i]);
	printf("%s\n", crc_ok ? "" : " crc!");
	fflush(stdout);
}

/* Takes every whole frame off the front of the stream's buffer. */
static void parse(struct stream *st, int dir)
{
	size_t i = 0;
	for (;;) {
		size_t start = i;
		while (i + 3 <= st->len && !(st->buf[i] == 0xd5 && st->buf[i + 1] == 0xaa && st->buf[i + 2] == 0x96))
			i++;
		if (i > start)
			st->skipped += i - start;
		if (i + 7 > st->len)
			break;
		unsigned type = st->buf[i + 3] | st->buf[i + 4] << 8;
		unsigned len = st->buf[i + 5] | st->buf[i + 6] << 8;
		if (len > MAX_PAYLOAD) {
			i++;
			continue;
		}
		if (i + 7 + len + 2 > st->len)
			break;
		const unsigned char *payload = &st->buf[i + 7];
		unsigned crc = payload[len] | payload[len + 1] << 8;
		int ok = crc16_xmodem(&st->buf[i + 3], 4 + len) == crc;
		if (st->skipped && !nonly) {
			char t[32];
			stamp(t, sizeof(t));
			printf("%s %s skip %lu\n", t, st->name, st->skipped);
		}
		st->skipped = 0;
		frame(dir, st->name, type, payload, len, ok);
		i += 7 + len + 2;
	}
	memmove(st->buf, st->buf + i, st->len - i);
	st->len -= i;
}

/* /dev/NAME, else a node in /tmp made from /sys/class/misc/NAME/dev. */
static int open_device(const char *name)
{
	char path[128], sys[128], dev[32];
	const char *dir = getenv("BPLOG_DEV"); /* for tests */
	snprintf(path, sizeof(path), "%s/%s", dir ? dir : "/dev", name);
	int fd = open(path, O_RDONLY | O_NONBLOCK);
	if (fd >= 0 || errno != ENOENT)
		return fd;
	snprintf(sys, sizeof(sys), "/sys/class/misc/%s/dev", name);
	FILE *f = fopen(sys, "r");
	unsigned major, minor;
	if (!f)
		return -1;
	int got = fgets(dev, sizeof(dev), f) && sscanf(dev, "%u:%u", &major, &minor) == 2;
	fclose(f);
	if (!got) {
		errno = ENODEV;
		return -1;
	}
	snprintf(path, sizeof(path), "/tmp/%s", name);
	unlink(path);
	if (mknod(path, S_IFCHR | 0400, makedev(major, minor)) < 0)
		return -1;
	return open(path, O_RDONLY | O_NONBLOCK);
}

int main(int argc, char **argv)
{
	int opt;
	while ((opt = getopt(argc, argv, "ct:")) != -1) {
		if (opt == 'c')
			changes_only = 1;
		else if (opt == 't' && nonly < 32)
			only[nonly++] = (unsigned)strtoul(optarg, NULL, 10);
		else {
			fprintf(stderr, "usage: %s [-c] [-t TYPE]...\n", argv[0]);
			return 2;
		}
	}
	struct stream st[2] = {{.name = "rx", .device = "backplate-rx"}, {.name = "tx", .device = "backplate-tx"}};
	struct pollfd p[2];
	for (int i = 0; i < 2; i++) {
		st[i].fd = open_device(st[i].device);
		if (st[i].fd < 0) {
			fprintf(stderr, "bplog: %s: %s (is bptap.ko loaded?)\n", st[i].device, strerror(errno));
			return 1;
		}
		p[i].fd = st[i].fd;
		p[i].events = POLLIN;
	}
	signal(SIGINT, on_signal);
	signal(SIGTERM, on_signal);
	while (!stop) {
		if (poll(p, 2, 1000) < 0) {
			if (errno == EINTR)
				continue;
			perror("bplog: poll");
			return 1;
		}
		for (int i = 0; i < 2; i++) {
			if (!(p[i].revents & POLLIN))
				continue;
			ssize_t n = read(st[i].fd, st[i].buf + st[i].len, sizeof(st[i].buf) - st[i].len);
			if (n < 0 && errno != EAGAIN && errno != EINTR) {
				perror("bplog: read");
				return 1;
			}
			if (n > 0) {
				st[i].len += (size_t)n;
				parse(&st[i], i);
				if (st[i].len == sizeof(st[i].buf)) /* no frame fits: drop the oldest */
					st[i].len = 0;
			}
		}
	}
	printf("\n%-3s %5s %8s %5s %s\n", "dir", "type", "frames", "bad", "length");
	for (int i = 0; i < nseen; i++)
		printf("%-3s %5u %8lu %5lu %u-%u\n", seen[i].dir ? "tx" : "rx", seen[i].type, seen[i].frames,
		       seen[i].bad, seen[i].min_len, seen[i].max_len);
	return 0;
}
