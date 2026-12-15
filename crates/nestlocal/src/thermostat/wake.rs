//! Live motion: the screen lighting for someone seen. On the gen 2 both PIRs
//! reach nlclient over the backplate UART, which nlclient alone reads, and
//! the event log has them minutes late (occupancy.rs). What shows at once is
//! the screen: nlclient lights the backlight the moment its near PIR (or,
//! with Farsight, its far PIR) sees someone.
//!
//! The backlight's actual_brightness is read every POLL. Going from 0 to lit
//! is someone seen, unless within CAUSE before it the ring turned or the unit
//! was pressed (an event on any of its input devices but the beeper, read
//! beside nlclient, which keeps getting them), or within REQUEST_CAUSE
//! nestlocal itself asked for the wake (wake_screen, the motion command). It
//! stays live motion until the screen goes dark again; while it is lit,
//! nlclient lights it for no one new, so nothing more can be seen.

use std::sync::atomic::{AtomicI64, Ordering};
use std::sync::Arc;
use std::time::Duration;

use crate::logf;
use crate::thermostat::occupancy::Occupancy;

/// How often the backlight is read.
pub const POLL: Duration = Duration::from_millis(200);
/// How long before the screen lit an input still counts as its cause, ms.
pub const CAUSE: i64 = 1500;
/// How long a wake nestlocal asked for may take to light the screen, ms:
/// nlclient lights it at its next bucket commit.
pub const REQUEST_CAUSE: i64 = 5000;

static REQUESTED: AtomicI64 = AtomicI64::new(i64::MIN / 2);

/// Notes that nestlocal is about to light the screen itself, so that the
/// wake is not taken for someone seen.
pub fn requested() {
    REQUESTED.store(now_ms(), Ordering::Relaxed);
}

fn now_ms() -> i64 {
    chrono::Utc::now().timestamp_millis()
}

/// What a backlight reading means.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Change {
    /// The screen lit for someone seen.
    Someone,
    /// The screen lit for an input or a request.
    Other,
    /// The screen went dark.
    Dark,
}

/// Tells someone seen from the other reasons the screen lights.
#[derive(Default)]
pub struct Classifier {
    lit: Option<bool>,
    input_at: Option<i64>,
}

impl Classifier {
    /// An input event read at `at`, ms.
    pub fn input(&mut self, at: i64) {
        self.input_at = Some(at);
    }

    /// A backlight reading at `now`, ms, with nestlocal's last wake request
    /// at `requested`, ms. The first reading only sets where it starts.
    pub fn reading(&mut self, level: u32, now: i64, requested: i64) -> Option<Change> {
        let lit = level > 0;
        let was = self.lit.replace(lit)?;
        match (was, lit) {
            (false, true) => {
                let by_input = self.input_at.is_some_and(|t| now - t <= CAUSE);
                let by_request = now - requested <= REQUEST_CAUSE;
                Some(if by_input || by_request { Change::Other } else { Change::Someone })
            }
            (true, false) => Some(Change::Dark),
            _ => None,
        }
    }
}

/// Reads the backlight and the input devices on a thread of their own,
/// telling `occupancy` of live motion.
pub fn watch(occupancy: Arc<Occupancy>, backlight: &'static str) {
    let spawned = std::thread::Builder::new().name("screen-wake".into()).spawn(move || {
        let mut inputs = inputs::open();
        logf!("live motion: backlight {backlight}, {} input device(s)", inputs.len());
        let mut classifier = Classifier::default();
        let mut failed = false;
        loop {
            if inputs::drain(&mut inputs) {
                classifier.input(now_ms());
            }
            match std::fs::read_to_string(backlight).map(|t| t.trim().parse::<u32>()) {
                Ok(Ok(level)) => {
                    failed = false;
                    let now = now_ms();
                    match classifier.reading(level, now, REQUESTED.load(Ordering::Relaxed)) {
                        Some(Change::Someone) => {
                            logf!("live motion: the screen lit for someone");
                            occupancy.woke_for_someone(now / 1000);
                        }
                        Some(Change::Other | Change::Dark) => occupancy.no_one_live(now / 1000),
                        None => {}
                    }
                }
                other => {
                    if !failed {
                        logf!("live motion: {backlight}: {other:?}");
                        failed = true;
                    }
                }
            }
            std::thread::sleep(POLL);
        }
    });
    if let Err(e) = spawned {
        logf!("live motion: {e}");
    }
}

/// The unit's input devices: the ring and the press. Each reader of an
/// evdev device gets every event, so reading them takes none from nlclient.
mod inputs {
    use std::fs::File;

    /// The event devices /proc/bus/input/devices lists, but the beeper.
    pub fn names(devices: &str) -> Vec<String> {
        devices
            .split("\n\n")
            .filter(|block| !block.lines().any(|l| l.starts_with("N:") && l.contains("beeper")))
            .filter_map(|block| block.lines().find_map(|l| l.strip_prefix("H: Handlers=")))
            .filter_map(|handlers| handlers.split_whitespace().find(|h| h.starts_with("event")).map(String::from))
            .collect()
    }

    #[cfg(target_os = "linux")]
    pub fn open() -> Vec<File> {
        use std::os::unix::fs::OpenOptionsExt;
        let devices = std::fs::read_to_string("/proc/bus/input/devices").unwrap_or_default();
        names(&devices)
            .into_iter()
            .filter_map(|name| {
                std::fs::OpenOptions::new()
                    .read(true)
                    .custom_flags(libc::O_NONBLOCK | libc::O_CLOEXEC)
                    .open(format!("/dev/input/{name}"))
                    .map_err(|e| crate::logf!("live motion: /dev/input/{name}: {e}"))
                    .ok()
            })
            .collect()
    }

    #[cfg(not(target_os = "linux"))]
    pub fn open() -> Vec<File> {
        Vec::new()
    }

    /// Reads all that waits on each device. Whether any had an event.
    pub fn drain(devices: &mut [File]) -> bool {
        use std::io::Read;
        let mut any = false;
        let mut buffer = [0u8; 512];
        for device in devices {
            while let Ok(1..) = device.read(&mut buffer) {
                any = true;
            }
        }
        any
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const LONG_AGO: i64 = -1_000_000;

    #[test]
    fn the_first_reading_only_sets_where_it_starts() {
        let mut c = Classifier::default();
        assert_eq!(c.reading(108, 0, LONG_AGO), None);
        assert_eq!(c.reading(108, 200, LONG_AGO), None);
    }

    #[test]
    fn lighting_with_nothing_before_it_is_someone_until_dark() {
        let mut c = Classifier::default();
        c.reading(0, 0, LONG_AGO);
        assert_eq!(c.reading(0, 200, LONG_AGO), None);
        assert_eq!(c.reading(108, 400, LONG_AGO), Some(Change::Someone));
        assert_eq!(c.reading(80, 600, LONG_AGO), None, "a brightness change while lit is nothing");
        assert_eq!(c.reading(0, 20_000, LONG_AGO), Some(Change::Dark));
    }

    #[test]
    fn lighting_just_after_an_input_is_not_someone() {
        let mut c = Classifier::default();
        c.reading(0, 0, LONG_AGO);
        c.input(1000);
        assert_eq!(c.reading(108, 1000 + CAUSE, LONG_AGO), Some(Change::Other));
        c.reading(0, 30_000, LONG_AGO);
        assert_eq!(c.reading(108, 30_000 + 200, LONG_AGO), Some(Change::Someone), "an old input is no cause");
    }

    #[test]
    fn lighting_after_nestlocals_own_request_is_not_someone() {
        let mut c = Classifier::default();
        c.reading(0, 0, LONG_AGO);
        assert_eq!(c.reading(108, 4000, 0), Some(Change::Other));
        c.reading(0, 10_000, 0);
        assert_eq!(c.reading(108, 10_200, 0), Some(Change::Someone));
    }

    #[test]
    fn the_inputs_are_every_event_device_but_the_beeper() {
        // A gen 2's, 5.9.4-5.
        let devices = "I: Bus=0019 Vendor=001f Product=0001 Version=0100\nN: Name=\"pwm-beeper\"\nP: Phys=pwm/input0\nS: Sysfs=/devices/platform/pwm-beeper/input/input0\nU: Uniq=\nH: Handlers=kbd event0 \nB: EV=40001\nB: SND=6\n\n\
I: Bus=0019 Vendor=0000 Product=0000 Version=0000\nN: Name=\"avago-adbs-a330\"\nP: Phys=\nS: Sysfs=/devices/platform/omap/omap_i2c.2/i2c-2/2-0057/input/input1\nU: Uniq=\nH: Handlers=event1 \nB: EV=5\nB: REL=1\n\n\
I: Bus=0000 Vendor=0000 Product=0000 Version=0000\nN: Name=\"twl4030_pwrbutton\"\nP: Phys=twl4030_pwrbutton/input1\nS: Sysfs=/devices/platform/omap/omap_i2c.1/i2c-1/1-0049/twl4030_pwrbutton/input/input2\nU: Uniq=\nH: Handlers=kbd event2 \nB: EV=3\nB: KEY=100000 0 0 0\n\n";
        assert_eq!(inputs::names(devices), ["event1", "event2"]);
    }

    #[test]
    fn live_motion_is_motion_now_and_ends_when_the_screen_goes_dark() {
        let o = Occupancy::default();
        let t = 1_796_000_000;
        o.woke_for_someone(t);
        let seen = o.seen();
        assert!(seen.live);
        assert_eq!(seen.last_motion, Some(t));
        o.no_one_live(t + 20);
        assert!(!o.seen().live);
        assert_eq!(o.seen().last_motion, Some(t), "the motion stays");
    }
}
