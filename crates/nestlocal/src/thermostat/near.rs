//! Near motion: the gen 2's near PIR, live. The backplate sends nlclient the
//! near PIR's level about once a second over the UART nlclient owns, as
//! frame type 7 (motion.rs gives the framing): a u16 that rests at 0 to 5
//! and climbs to tens as someone comes within reach of the unit. Nest's own
//! threshold for it is 15 (the event log's BufferedNearPir).
//!
//! bptap.ko (platform/j49/bptap), which nestlocal carries and loads, copies
//! what the backplate sends to /dev/backplate-rx without changing it. A
//! level over the threshold, the device bucket's NEAR_THRESHOLD (default
//! DEFAULT_THRESHOLD), is near motion; it stays near motion until HOLD after
//! the last level over it. The level reported is the highest of the last
//! HOLD, so a one-second peak is not missed.

use std::collections::VecDeque;
use std::io::Read;
use std::ops::RangeInclusive;
use std::sync::Arc;
use std::time::Duration;

use crate::cloud::json::{number, Fields};
use crate::cloud::store::Store;
use crate::logf;
use crate::thermostat::occupancy::Occupancy;

/// The device bucket field of the near threshold.
pub const NEAR_THRESHOLD: &str = "unfr0zen_near_threshold";
pub const DEFAULT_THRESHOLD: u16 = 15;
pub const THRESHOLDS: RangeInclusive<u16> = 1..=1000;
/// How long near motion and the level's peak last after a reading, ms.
pub const HOLD: i64 = 5000;
/// The near PIR's frame type, as the backplate sends it.
const MSG_NEAR_PIR: u16 = 7;
/// What bptap.ko names the copy of what the backplate sends.
const DEVICE: &str = "backplate-rx";
const RETRY: Duration = Duration::from_secs(30);
/// The longest payload a frame is taken to have.
const MAX_PAYLOAD: usize = 1024;

/// The bptap.ko build carried (build.rs): empty where none was.
static MODULE: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/bptap.ko"));

/// The threshold the device bucket sets, else the default.
pub fn threshold(dev: &Fields) -> u16 {
    let range = f64::from(*THRESHOLDS.start())..=f64::from(*THRESHOLDS.end());
    number(dev.get(NEAR_THRESHOLD))
        .filter(|t| t.fract() == 0.0 && range.contains(t))
        .map_or(DEFAULT_THRESHOLD, |t| t as u16)
}

/// A threshold as a command gives it: a whole number in THRESHOLDS.
pub fn parse_threshold(arg: &str) -> Result<u16, String> {
    match arg.trim().parse::<u16>() {
        Ok(t) if THRESHOLDS.contains(&t) => Ok(t),
        _ => Err(format!("expected a whole number, {}-{}", THRESHOLDS.start(), THRESHOLDS.end())),
    }
}

/// Splits the backplate's bytes into frames: d5 aa 96, type, length,
/// payload, CRC. Bytes outside a frame, and frames failing their CRC, are
/// dropped.
#[derive(Default)]
pub struct Frames {
    buffer: Vec<u8>,
}

impl Frames {
    /// Takes more bytes; the whole frames among them, as type and payload.
    pub fn push(&mut self, bytes: &[u8]) -> Vec<(u16, Vec<u8>)> {
        self.buffer.extend_from_slice(bytes);
        let mut frames = Vec::new();
        let mut i = 0;
        loop {
            while i + 3 <= self.buffer.len() && self.buffer[i..i + 3] != [0xd5, 0xaa, 0x96] {
                i += 1;
            }
            if i + 7 > self.buffer.len() {
                break;
            }
            let b = &self.buffer;
            let kind = u16::from_le_bytes([b[i + 3], b[i + 4]]);
            let len = usize::from(u16::from_le_bytes([b[i + 5], b[i + 6]]));
            if len > MAX_PAYLOAD {
                i += 1;
                continue;
            }
            if i + 9 + len > b.len() {
                break;
            }
            let crc = u16::from_le_bytes([b[i + 7 + len], b[i + 8 + len]]);
            if crate::thermostat::motion::crc16_xmodem(&b[i + 3..i + 7 + len]) == crc {
                frames.push((kind, b[i + 7..i + 7 + len].to_vec()));
                i += 9 + len;
            } else {
                i += 1;
            }
        }
        // From i on: a frame not yet whole, or up to two bytes that may
        // begin one.
        self.buffer.drain(..i);
        frames
    }
}

/// What the near PIR's levels mean, as they come.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reading {
    /// Someone within reach: a level over the threshold in the last HOLD.
    pub near: bool,
    /// The highest level of the last HOLD.
    pub level: u16,
}

/// Keeps the last HOLD of levels.
#[derive(Default)]
pub struct Tracker {
    levels: VecDeque<(i64, u16)>,
}

impl Tracker {
    /// A level read at `now`, ms, against `threshold`.
    pub fn level(&mut self, level: u16, now: i64, threshold: u16) -> Reading {
        self.levels.push_back((now, level));
        while self.levels.front().is_some_and(|&(at, _)| now - at > HOLD) {
            self.levels.pop_front();
        }
        let peak = self.levels.iter().map(|&(_, l)| l).max().unwrap_or(level);
        Reading { near: peak > threshold, level: peak }
    }
}

/// Loads bptap.ko, unless it is loaded, and reads what the backplate sends
/// on a thread of its own, telling `occupancy` of near motion. The threshold
/// is the device bucket's, read as each level comes.
pub fn watch(occupancy: Arc<Occupancy>, store: Arc<Store>, serial: String) {
    let spawned = std::thread::Builder::new().name("near-pir".into()).spawn(move || {
        let key = format!("device.{serial}");
        let mut failed = None;
        loop {
            match open() {
                Ok(mut tap) => {
                    logf!("near motion: reading the backplate through bptap.ko");
                    failed = None;
                    let mut frames = Frames::default();
                    let mut tracker = Tracker::default();
                    let mut buffer = [0u8; 512];
                    loop {
                        let n = match tap.read(&mut buffer) {
                            Ok(0) => break,
                            Ok(n) => n,
                            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                            Err(e) => {
                                logf!("near motion: {e}");
                                break;
                            }
                        };
                        for (kind, payload) in frames.push(&buffer[..n]) {
                            if kind != MSG_NEAR_PIR || payload.len() < 2 {
                                continue;
                            }
                            let level = u16::from_le_bytes([payload[0], payload[1]]);
                            let dev = store.get(&key).map(|o| o.value).unwrap_or_default();
                            let now = chrono::Utc::now().timestamp_millis();
                            let reading = tracker.level(level, now, threshold(&dev));
                            occupancy.near(reading.near, reading.level, now / 1000);
                        }
                    }
                }
                Err(e) => {
                    if failed.as_ref() != Some(&e) {
                        logf!("near motion: {e}");
                        failed = Some(e);
                    }
                }
            }
            occupancy.near_lost(chrono::Utc::now().timestamp());
            std::thread::sleep(RETRY);
        }
    });
    if let Err(e) = spawned {
        logf!("near motion: {e}");
    }
}

/// bptap.ko's copy of what the backplate sends, loading the module first.
#[cfg(target_os = "linux")]
fn open() -> Result<std::fs::File, String> {
    use std::os::unix::fs::OpenOptionsExt;
    load()?;
    let node = node()?;
    std::fs::OpenOptions::new().read(true).custom_flags(libc::O_CLOEXEC).open(&node).map_err(|e| format!("{node}: {e}"))
}

#[cfg(not(target_os = "linux"))]
fn open() -> Result<std::fs::File, String> {
    let _ = (MODULE, DEVICE);
    Err("bptap.ko requires Linux".into())
}

#[cfg(target_os = "linux")]
fn load() -> Result<(), String> {
    if std::path::Path::new("/sys/module/bptap").exists() {
        return Ok(());
    }
    if MODULE.is_empty() {
        return Err("this nestlocal carries no bptap.ko; build it with utils/build-firmware.sh".into());
    }
    // SAFETY: the image and the empty parameter string outlive the call.
    let loaded = unsafe { libc::syscall(libc::SYS_init_module, MODULE.as_ptr(), MODULE.len(), c"".as_ptr()) } == 0;
    let e = std::io::Error::last_os_error();
    if loaded || e.raw_os_error() == Some(libc::EEXIST) {
        return Ok(());
    }
    Err(format!("loading bptap.ko: {e}"))
}

/// /dev/backplate-rx, else a node made in /var/run/unfr0zen from its
/// number, where nothing made the one in /dev.
#[cfg(target_os = "linux")]
fn node() -> Result<String, String> {
    let dev = format!("/dev/{DEVICE}");
    if std::path::Path::new(&dev).exists() {
        return Ok(dev);
    }
    let sys = format!("/sys/class/misc/{DEVICE}/dev");
    let number = std::fs::read_to_string(&sys).map_err(|e| format!("{sys}: {e}"))?;
    let (major, minor) = number
        .trim()
        .split_once(':')
        .and_then(|(a, b)| Some((a.parse::<u32>().ok()?, b.parse::<u32>().ok()?)))
        .ok_or_else(|| format!("{sys}: {number:?}"))?;
    let dir = "/var/run/unfr0zen";
    let _ = std::fs::create_dir_all(dir);
    let node = format!("{dir}/{DEVICE}");
    let _ = std::fs::remove_file(&node);
    let path = std::ffi::CString::new(node.clone()).map_err(|e| e.to_string())?;
    // SAFETY: the path is a valid C string for the call.
    if unsafe { libc::mknod(path.as_ptr(), libc::S_IFCHR | 0o400, libc::makedev(major, minor)) } != 0 {
        return Err(format!("{node}: {}", std::io::Error::last_os_error()));
    }
    Ok(node)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::thermostat::motion::frame;

    #[test]
    fn frames_are_split_from_the_bytes_around_them_however_they_arrive() {
        let near = frame(7, &[0x3b, 0x00]);
        let light = frame(10, &[0x0d, 0x02, 0x29, 0x00]);
        let mut bytes = vec![0x00];
        bytes.extend_from_slice(&near);
        bytes.push(0xd5);
        bytes.extend_from_slice(&light);
        let mut frames = Frames::default();
        let mut got = Vec::new();
        for chunk in bytes.chunks(3) {
            got.extend(frames.push(chunk));
        }
        assert_eq!(got, [(7, vec![0x3b, 0x00]), (10, vec![0x0d, 0x02, 0x29, 0x00])]);
    }

    #[test]
    fn a_frame_failing_its_crc_is_dropped_and_the_next_one_kept() {
        let mut bad = frame(7, &[0x40, 0x00]);
        *bad.last_mut().unwrap() ^= 1;
        bad.extend_from_slice(&frame(7, &[0x02, 0x00]));
        assert_eq!(Frames::default().push(&bad), [(7, vec![0x02, 0x00])]);
    }

    #[test]
    fn a_level_over_the_threshold_is_near_motion_until_the_hold_has_passed() {
        let mut t = Tracker::default();
        assert_eq!(t.level(3, 0, 15), Reading { near: false, level: 3 });
        assert_eq!(t.level(15, 1000, 15), Reading { near: false, level: 15 }, "at the threshold is not over it");
        assert_eq!(t.level(59, 2000, 15), Reading { near: true, level: 59 });
        assert_eq!(t.level(0, 3000, 15), Reading { near: true, level: 59 });
        assert_eq!(t.level(0, 7000, 15), Reading { near: true, level: 59 }, "the peak is HOLD old");
        assert_eq!(t.level(0, 7001, 15), Reading { near: false, level: 0 });
    }

    #[test]
    fn a_higher_threshold_takes_more_to_be_near() {
        let mut t = Tracker::default();
        assert!(!t.level(40, 0, 50).near);
        assert!(t.level(51, 1000, 50).near);
    }

    #[test]
    fn the_threshold_is_the_buckets_when_it_is_a_whole_number_in_range() {
        let dev = |v: serde_json::Value| {
            let mut f = Fields::new();
            f.insert(NEAR_THRESHOLD.into(), v);
            f
        };
        assert_eq!(threshold(&Fields::new()), DEFAULT_THRESHOLD);
        assert_eq!(threshold(&dev(serde_json::json!(40))), 40);
        for bad in [serde_json::json!(0), serde_json::json!(1001), serde_json::json!(2.5), serde_json::json!("x")] {
            assert_eq!(threshold(&dev(bad)), DEFAULT_THRESHOLD);
        }
        assert_eq!(parse_threshold("25"), Ok(25));
        assert!(parse_threshold("0").is_err());
        assert!(parse_threshold("1001").is_err());
        assert!(parse_threshold("-1").is_err());
    }
}
