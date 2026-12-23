//! ROS 2 middleware layer for rost2: graph discovery, raw pub/sub, services
//! and the warm graph daemon. Pure Rust (RustDDS); no rcl/rmw libraries.

pub mod cyclone;
pub mod daemon;
pub mod ddsxml;
pub mod discovery_env;
pub mod fastdds_xml;
pub mod graph;
pub mod names;
pub mod proto;
pub mod qos;
pub mod raw;
pub mod security;
pub mod service;
pub mod session;
pub mod timing;

pub use graph::Graph;
pub use session::Session;

/// `ROST2_DDS_LOG=<level>[,<target prefix>]` (e.g. `debug,rustdds::discovery`):
/// RustDDS's own log records on stderr, for debugging interoperability.
pub fn init_dds_log() {
    struct L(log::LevelFilter, String);
    impl log::Log for L {
        fn enabled(&self, m: &log::Metadata) -> bool {
            m.level() <= self.0 && m.target().starts_with(&self.1)
        }
        fn log(&self, r: &log::Record) {
            if self.enabled(r.metadata()) {
                eprintln!("[{:.3}] {} {}: {}", std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0), r.level(), r.target(), r.args());
            }
        }
        fn flush(&self) {}
    }
    let Ok(v) = std::env::var("ROST2_DDS_LOG") else { return };
    let (lvl, target) = v.split_once(',').unwrap_or((v.as_str(), "rustdds"));
    let level: log::LevelFilter = lvl.parse().unwrap_or(log::LevelFilter::Debug);
    if log::set_boxed_logger(Box::new(L(level, target.to_string()))).is_ok() {
        log::set_max_level(level);
    }
}
