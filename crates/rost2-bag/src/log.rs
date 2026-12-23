//! rclcpp/rcutils console logging (`[INFO] [<sec>.<nsec>] [<logger>]: <msg>`
//! on stderr) with a process-wide `--log-level`.

use std::sync::atomic::{AtomicU8, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    Debug = 10,
    Info = 20,
    Warn = 30,
    Error = 40,
    Fatal = 50,
}

static LEVEL: AtomicU8 = AtomicU8::new(Level::Info as u8);

impl Level {
    pub fn parse(s: &str) -> Option<Level> {
        Some(match s.to_ascii_lowercase().as_str() {
            "debug" => Level::Debug,
            "info" => Level::Info,
            "warn" => Level::Warn,
            "error" => Level::Error,
            "fatal" => Level::Fatal,
            _ => return None,
        })
    }
    fn name(self) -> &'static str {
        match self {
            Level::Debug => "DEBUG",
            Level::Info => "INFO",
            Level::Warn => "WARN",
            Level::Error => "ERROR",
            Level::Fatal => "FATAL",
        }
    }
}

pub fn set_level(l: Level) {
    LEVEL.store(l as u8, Ordering::Relaxed);
}

pub fn enabled(l: Level) -> bool {
    l as u8 >= LEVEL.load(Ordering::Relaxed)
}

pub fn log(level: Level, logger: &str, msg: &str) {
    if !enabled(level) {
        return;
    }
    let ns = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos();
    eprintln!("[{}] [{}.{:09}] [{logger}]: {msg}", level.name(), ns / 1_000_000_000, ns % 1_000_000_000);
}

pub fn debug(logger: &str, msg: &str) {
    log(Level::Debug, logger, msg)
}
pub fn info(logger: &str, msg: &str) {
    log(Level::Info, logger, msg)
}
pub fn warn(logger: &str, msg: &str) {
    log(Level::Warn, logger, msg)
}
pub fn error(logger: &str, msg: &str) {
    log(Level::Error, logger, msg)
}
