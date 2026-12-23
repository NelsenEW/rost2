//! `launch.logging`: the screen handler (stdout), the main `launch.log`
//! file below the per-run log directory, and per-process output loggers.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::Write;
use std::path::PathBuf;
use std::sync::Mutex;

#[derive(Clone, Copy, PartialEq, PartialOrd)]
pub enum Level {
    Debug = 10,
    Info = 20,
    Warning = 30,
    Error = 40,
    Critical = 50,
}

impl Level {
    fn name(self) -> &'static str {
        match self {
            Level::Debug => "DEBUG",
            Level::Info => "INFO",
            Level::Warning => "WARNING",
            Level::Error => "ERROR",
            Level::Critical => "CRITICAL",
        }
    }
}

struct State {
    level: Level,
    log_dir: Option<PathBuf>,
    files: BTreeMap<String, File>,
    screen_format: Option<String>,
    log_format: Option<String>,
    /// file logging disabled (introspection-only runs)
    no_files: bool,
    /// `launch_config.log_file_name` (`--log-file-name`)
    log_file: Option<String>,
}

static STATE: Mutex<State> = Mutex::new(State {
    level: Level::Info,
    log_dir: None,
    files: BTreeMap::new(),
    screen_format: None,
    log_format: None,
    no_files: false,
    log_file: None,
});

fn state() -> std::sync::MutexGuard<'static, State> {
    STATE.lock().unwrap_or_else(|e| e.into_inner())
}

pub fn set_debug(debug: bool) {
    state().level = if debug { Level::Debug } else { Level::Info };
}

/// `LaunchService(log_file_name=...)`: launch's own messages go to this file
/// (`.log` appended if missing); the output of processes stays in `launch.log`.
pub fn set_log_file_name(name: &str) {
    state().log_file = Some(if name.ends_with(".log") { name.to_string() } else { format!("{name}.log") });
}

/// The launch service's logger, named after the log file without `.log`.
pub fn service_logger() -> Logger {
    let name = state().log_file.as_deref().map(|f| f.strip_suffix(".log").unwrap_or(f).to_string());
    Logger { name: name.unwrap_or_else(|| "launch".into()) }
}

pub fn is_debug() -> bool {
    state().level == Level::Debug
}

pub fn disable_files() {
    state().no_files = true;
}

/// Read `OVERRIDE_LAUNCH_SCREEN_FORMAT` / `OVERRIDE_LAUNCH_LOG_FORMAT`.
pub fn init_formats() {
    let mut s = state();
    let decode = |v: String| unescape(&v);
    s.screen_format = std::env::var("OVERRIDE_LAUNCH_SCREEN_FORMAT").ok().filter(|v| !v.is_empty()).map(decode);
    s.log_format = std::env::var("OVERRIDE_LAUNCH_LOG_FORMAT").ok().filter(|v| !v.is_empty()).map(decode);
}

/// `.encode('latin1').decode('unicode_escape')` for the common escapes.
fn unescape(s: &str) -> String {
    let mut out = String::new();
    let mut it = s.chars();
    while let Some(c) = it.next() {
        if c != '\\' {
            out.push(c);
            continue;
        }
        match it.next() {
            Some('n') => out.push('\n'),
            Some('t') => out.push('\t'),
            Some('r') => out.push('\r'),
            Some('\\') => out.push('\\'),
            Some('e') => out.push('\x1b'),
            Some('x') => {
                let h: String = it.by_ref().take(2).collect();
                if let Ok(v) = u8::from_str_radix(&h, 16) {
                    out.push(v as char);
                }
            }
            Some('0') => out.push('\0'),
            Some(o) => {
                out.push('\\');
                out.push(o);
            }
            None => out.push('\\'),
        }
    }
    out
}

/// `_get_logging_directory()`.
fn base_log_dir() -> PathBuf {
    let home = std::env::var("HOME").unwrap_or_default();
    let expand = |p: String| if let Some(r) = p.strip_prefix('~') { format!("{home}{r}") } else { p };
    if let Ok(d) = std::env::var("ROS_LOG_DIR")
        && !d.is_empty()
    {
        return PathBuf::from(crate::subst::py_path_str(std::path::Path::new(&expand(d))));
    }
    let ros_home = std::env::var("ROS_HOME").ok().filter(|d| !d.is_empty()).unwrap_or_else(|| "~/.ros".into());
    PathBuf::from(crate::subst::py_path_str(std::path::Path::new(&expand(format!("{ros_home}/log")))))
}

pub fn now_f64() -> f64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0)
}

fn local_datetime_str() -> String {
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
    let secs = now.as_secs() as libc::time_t;
    let mut tm: libc::tm = unsafe { std::mem::zeroed() };
    unsafe { libc::localtime_r(&secs, &mut tm) };
    format!(
        "{:04}-{:02}-{:02}-{:02}-{:02}-{:02}-{:06}",
        tm.tm_year + 1900,
        tm.tm_mon + 1,
        tm.tm_mday,
        tm.tm_hour,
        tm.tm_min,
        tm.tm_sec,
        now.subsec_micros()
    )
}

fn ensure_log_dir(s: &mut State) -> PathBuf {
    if let Some(d) = &s.log_dir {
        return d.clone();
    }
    let base = base_log_dir();
    let dir = loop {
        let d = base.join(format!("{}-{}-{}", local_datetime_str(), crate::subst::hostname(), std::process::id()));
        if !d.is_dir() {
            let _ = std::fs::create_dir_all(&d);
            break d;
        }
    };
    let latest = base.join("latest");
    match std::fs::symlink_metadata(&latest) {
        Ok(m) if m.file_type().is_symlink() => {
            let _ = std::fs::remove_file(&latest);
            let _ = std::os::unix::fs::symlink(&dir, &latest);
        }
        Ok(_) => {}
        Err(_) => {
            let _ = std::os::unix::fs::symlink(&dir, &latest);
        }
    }
    s.log_dir = Some(dir.clone());
    dir
}

/// `launch_config.log_dir`
pub fn log_dir() -> PathBuf {
    ensure_log_dir(&mut state())
}

fn write_file(s: &mut State, file: &str, line: &str) {
    if s.no_files {
        return;
    }
    let dir = ensure_log_dir(s);
    if !s.files.contains_key(file) {
        match std::fs::OpenOptions::new().create(true).append(true).open(dir.join(file)) {
            Ok(f) => {
                s.files.insert(file.to_string(), f);
            }
            Err(_) => return,
        }
    }
    if let Some(f) = s.files.get_mut(file) {
        let _ = writeln!(f, "{line}");
        let _ = f.flush();
    }
}

fn write_screen(line: &str) {
    let mut o = std::io::stdout().lock();
    let _ = writeln!(o, "{line}");
    let _ = o.flush();
}

fn format_custom(fmt: &str, level: Level, name: &str, msg: &str, created: f64) -> String {
    fmt.replace("{levelname}", level.name())
        .replace("{name}", name)
        .replace("{msg}", msg)
        .replace("{message}", msg)
        .replace("{created:.7f}", &format!("{:.7}", created))
        .replace("{created}", &format!("{created}"))
}

/// A `launch.logging.get_logger(name)` logger: screen + launch.log.
pub struct Logger {
    pub name: String,
}

pub fn logger(name: &str) -> Logger {
    Logger { name: name.to_string() }
}

impl Logger {
    pub fn log(&self, level: Level, msg: &str) {
        let mut s = state();
        if level < s.level {
            return;
        }
        let created = now_f64();
        let screen = match &s.screen_format {
            Some(f) => format_custom(f, level, &self.name, msg, created),
            None => format!("[{}] [{}]: {}", level.name(), self.name, msg),
        };
        let file = match &s.log_format {
            Some(f) => format_custom(f, level, &self.name, msg, created),
            None => format!("{:.7} [{}] [{}]: {}", created, level.name(), self.name, msg),
        };
        write_screen(&screen);
        let path = s.log_file.clone().unwrap_or_else(|| "launch.log".into());
        write_file(&mut s, &path, &file);
    }
    pub fn debug(&self, msg: &str) {
        self.log(Level::Debug, msg)
    }
    pub fn info(&self, msg: &str) {
        self.log(Level::Info, msg)
    }
    pub fn warning(&self, msg: &str) {
        self.log(Level::Warning, msg)
    }
    pub fn error(&self, msg: &str) {
        self.log(Level::Error, msg)
    }
}

/// The file handlers of a process' output are created (with their files) when
/// it is launched, even if it never prints anything.
pub fn touch_file(name: &str) {
    let mut s = state();
    if s.no_files || s.files.contains_key(name) {
        return;
    }
    let dir = ensure_log_dir(&mut s);
    if let Ok(f) = std::fs::OpenOptions::new().create(true).append(true).open(dir.join(name)) {
        s.files.insert(name.into(), f);
    }
}

/// Normalized output configuration (`_normalize_output_configuration`).
#[derive(Clone, Default, Debug)]
pub struct OutputCfg {
    pub both: Vec<String>,
    pub stdout: Vec<String>,
    pub stderr: Vec<String>,
}

pub fn normalize_output(config: &str) -> crate::Result<OutputCfg> {
    let v = |x: &[&str]| x.iter().map(|s| s.to_string()).collect::<Vec<_>>();
    Ok(match config {
        "screen" => OutputCfg { both: v(&["screen"]), ..Default::default() },
        "log" => OutputCfg { both: v(&["log"]), stderr: v(&["screen"]), ..Default::default() },
        "both" => OutputCfg { both: v(&["log", "screen"]), ..Default::default() },
        "own_log" => OutputCfg { both: v(&["own_log"]), stdout: v(&["own_log"]), stderr: v(&["own_log"]) },
        "full" => OutputCfg { both: v(&["screen", "log", "own_log"]), stdout: v(&["own_log"]), stderr: v(&["own_log"]) },
        _ => crate::fail!("{} is not a valid standard output config i.e. \"screen\", \"log\" or \"both\"", config),
    })
}

pub fn normalize_output_dict(d: &[(String, Vec<String>)]) -> crate::Result<OutputCfg> {
    let mut c = OutputCfg::default();
    for (src, dests) in d {
        for dst in dests {
            if !matches!(dst.as_str(), "screen" | "log" | "own_log") {
                crate::fail!("{} is not a valid output destination i.e. \"screen\", \"log\" or \"own_log\"", dst);
            }
        }
        match src.as_str() {
            "both" => c.both = dests.clone(),
            "stdout" => c.stdout = dests.clone(),
            "stderr" => c.stderr = dests.clone(),
            _ => crate::fail!("{} is not a valid output source i.e. \"stdout\", \"stderr\" or \"both\"", src),
        }
    }
    Ok(c)
}

/// Emit one formatted output line of a process (`<name>-stdout`/`-stderr` loggers).
pub fn output_line(proc_name: &str, stderr: bool, cfg: &OutputCfg, msg: &str) {
    let src = if stderr { &cfg.stderr } else { &cfg.stdout };
    let has = |d: &str| cfg.both.iter().any(|x| x == d) || src.iter().any(|x| x == d);
    let mut s = state();
    if has("screen") {
        write_screen(msg);
    }
    if has("log") {
        let line = format!("{:.7} {}", now_f64(), msg);
        write_file(&mut s, "launch.log", &line);
    }
    if src.iter().any(|x| x == "own_log") {
        let f = format!("{}-{}.log", proc_name, if stderr { "stderr" } else { "stdout" });
        write_file(&mut s, &f, msg);
    }
    if cfg.both.iter().any(|x| x == "own_log") {
        write_file(&mut s, &format!("{proc_name}.log"), msg);
    }
}

/// `log_launch_config(logger)`.
pub fn log_launch_config() {
    let l = service_logger();
    let dir = log_dir();
    if !state().no_files {
        l.info(&format!("All log files can be found below {}", dir.display()));
    }
    let lvl = state().level;
    l.info(&format!("Default logging verbosity is set to {}", lvl.name()));
}
