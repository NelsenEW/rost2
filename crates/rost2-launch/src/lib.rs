//! Native ROS 2 launch system for rost2.
//!
//! A port of Python `launch`, `launch_ros`, `launch_xml`, `launch_yaml` and
//! `ros2launch` (ROS 2 Jazzy): the launch description model, an event-driven
//! executor that spawns processes with the argv launch_ros produces, and the
//! XML/YAML frontends. `.launch.py` files run on an embedded RustPython
//! interpreter (feature `python`) against shim `launch`/`launch_ros` modules.

pub mod action;
pub mod cli;
pub mod context;
pub mod event;
pub mod exec;
pub mod frontend;
pub mod introspect;
pub mod logging;
pub mod params;
pub mod process;
pub mod pyexpr;
pub mod python;
pub mod ros;
pub mod subst;
pub mod val;

pub use cli::{RosClient, run_cli};

/// A launch error carrying the Python exception type name it mirrors.
#[derive(Debug, Clone)]
pub struct LaunchError {
    pub msg: String,
    pub kind: &'static str,
}

impl LaunchError {
    pub fn msg(m: impl Into<String>) -> LaunchError {
        LaunchError { msg: m.into(), kind: "RuntimeError" }
    }
    pub fn kind(kind: &'static str, m: impl Into<String>) -> LaunchError {
        LaunchError { msg: m.into(), kind }
    }
}

impl std::fmt::Display for LaunchError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.msg)
    }
}

impl std::error::Error for LaunchError {}

impl From<std::io::Error> for LaunchError {
    fn from(e: std::io::Error) -> Self {
        LaunchError::kind("OSError", e.to_string())
    }
}

pub type Result<T> = std::result::Result<T, LaunchError>;

#[macro_export]
macro_rules! fail {
    ($($arg:tt)*) => {
        return Err($crate::LaunchError::msg(format!($($arg)*)))
    };
}

/// `InvalidLaunchFileError(extension, likely_errors=...)`.
pub fn launch_file_error(ext: &str, errors: &[String]) -> LaunchError {
    let msg = if ext.is_empty() || errors.is_empty() {
        "The launch file may have a syntax error, or its format is unknown".to_string()
    } else {
        let mut m = format!(
            "Caught {} when trying to load file of format [{}]:",
            if errors.len() > 1 { "multiple exceptions" } else { "exception" },
            ext
        );
        for e in errors {
            m.push_str(&format!("\n - {e}"));
        }
        m
    };
    LaunchError::kind("InvalidLaunchFileError", msg)
}

/// Random bytes from the OS.
pub fn random_bytes<const N: usize>() -> [u8; N] {
    use std::io::Read;
    let mut b = [0u8; N];
    if std::fs::File::open("/dev/urandom").and_then(|mut f| f.read_exact(&mut b)).is_err() {
        let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default().as_nanos();
        for (i, x) in b.iter_mut().enumerate() {
            *x = (t >> ((i * 8) % 128)) as u8 ^ (std::process::id() as u8);
        }
    }
    b
}
