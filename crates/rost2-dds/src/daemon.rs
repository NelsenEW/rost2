//! Warm graph daemon. Keeps a DDS participant alive so graph queries
//! (`topic list`, `node info`, ...) answer in about a millisecond instead of
//! waiting for discovery on every invocation.
//!
//! Protocol: one JSON request line per connection, one JSON reply line.

use crate::graph::Graph;
use crate::session::Session;
use crate::timing;
use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};
use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

#[derive(Debug, Serialize, Deserialize)]
#[serde(tag = "cmd", rename_all = "snake_case")]
pub enum Request {
    Graph,
    Status,
    Stop,
}

#[derive(Debug, Serialize, Deserialize)]
pub struct Status {
    pub pid: u32,
    pub domain: u16,
    pub uptime_ms: u64,
    pub version: String,
}

#[derive(Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Reply {
    Graph { graph: Graph },
    Status { status: Status },
    Ok,
}

/// Discovery-relevant environment, hashed into the socket name so daemons
/// with different settings never answer for each other.
fn env_tag() -> String {
    let tag = crate::discovery_env::config_fingerprint();
    if tag.is_empty() {
        return String::new();
    }
    let mut h: u64 = 0xcbf29ce484222325;
    for b in tag.bytes() {
        h ^= b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    format!("-{:08x}", h as u32)
}

/// Directory of the sockets: only this user may write to it, so whoever answers there is
/// this user's daemon.
fn socket_dir() -> PathBuf {
    match std::env::var_os("XDG_RUNTIME_DIR").filter(|d| Path::new(d).is_dir()) {
        Some(d) => d.into(),
        None => std::env::temp_dir().join(format!("rost2-{}", unsafe { libc::geteuid() })),
    }
}

/// Create the private directory in `/tmp`, or refuse one that belongs to somebody else.
fn check_socket_dir() -> Result<()> {
    use std::os::unix::fs::{DirBuilderExt, MetadataExt};
    let dir = socket_dir();
    if std::env::var_os("XDG_RUNTIME_DIR").is_some_and(|d| dir == Path::new(&d)) {
        return Ok(());
    }
    let _ = std::fs::DirBuilder::new().mode(0o700).create(&dir);
    let m = std::fs::symlink_metadata(&dir).with_context(|| format!("creating {}", dir.display()))?;
    if !m.is_dir() || m.uid() != unsafe { libc::geteuid() } || m.mode() & 0o077 != 0 {
        anyhow::bail!("{} is not a private directory of this user", dir.display());
    }
    Ok(())
}

pub fn socket_path(domain: u16) -> PathBuf {
    socket_dir().join(format!("rost2-d{domain}{}.sock", env_tag()))
}

fn request(domain: u16, req: &Request, timeout: Duration) -> Result<Reply> {
    check_socket_dir()?;
    let mut s = UnixStream::connect(socket_path(domain))?;
    s.set_read_timeout(Some(timeout))?;
    s.set_write_timeout(Some(timeout))?;
    let mut line = serde_json::to_string(req)?;
    line.push('\n');
    s.write_all(line.as_bytes())?;
    let mut buf = String::new();
    BufReader::new(s).read_line(&mut buf)?;
    Ok(serde_json::from_str(&buf)?)
}

/// Query the graph from a running daemon; `None` if no daemon is reachable.
pub fn query_graph(domain: u16) -> Option<Graph> {
    match request(domain, &Request::Graph, timing::DAEMON_QUERY_TIMEOUT) {
        Ok(Reply::Graph { graph }) => Some(graph),
        _ => None,
    }
}

pub fn status(domain: u16) -> Option<Status> {
    match request(domain, &Request::Status, timing::DAEMON_CONTROL_TIMEOUT) {
        Ok(Reply::Status { status }) => Some(status),
        _ => None,
    }
}

pub fn stop(domain: u16) -> bool {
    matches!(request(domain, &Request::Stop, timing::DAEMON_CONTROL_TIMEOUT), Ok(Reply::Ok))
}

/// Start a detached daemon process (`<exe> daemon __run`).
pub fn spawn(domain: u16) -> Result<()> {
    use std::os::unix::process::CommandExt;
    check_socket_dir()?;
    let exe = std::env::current_exe()?;
    std::process::Command::new(exe)
        .args(["daemon", "__run"])
        .env("ROS_DOMAIN_ID", domain.to_string())
        .stdin(std::process::Stdio::null())
        .stdout(std::process::Stdio::null())
        // ROST2_DAEMON_LOG=<file>: keep the daemon's stderr (ROST2_DEBUG output).
        .stderr(
            std::env::var_os("ROST2_DAEMON_LOG")
                .and_then(|p| std::fs::OpenOptions::new().create(true).append(true).open(p).ok())
                .map(std::process::Stdio::from)
                .unwrap_or_else(std::process::Stdio::null),
        )
        .process_group(0)
        .spawn()
        .context("spawning rost2 daemon")?;
    Ok(())
}

/// Run the daemon in the foreground until stopped.
pub fn run(domain: u16) -> Result<()> {
    check_socket_dir()?;
    let path = socket_path(domain);
    // Held until this process ends, however it ends: only its owner may replace the socket.
    let lock_path = path.with_extension("lock");
    let lock = std::fs::OpenOptions::new().create(true).truncate(false).write(true).open(&lock_path).with_context(|| format!("opening {}", lock_path.display()))?;
    let start = Instant::now();
    while lock.try_lock().is_err() {
        if UnixStream::connect(&path).is_ok() || start.elapsed() >= timing::DAEMON_SPAWN_WAIT {
            return Ok(()); // another daemon is serving
        }
        std::thread::sleep(timing::DAEMON_SPAWN_POLL); // one is starting or just stopping
    }
    let _ = std::fs::remove_file(&path); // left by a killed daemon
    let listener = UnixListener::bind(&path).with_context(|| format!("binding {}", path.display()))?;
    let session = Session::new(domain)?;
    let started = Instant::now();
    // Let discovery settle before answering the first query.
    // A cold daemon answers once; give every peer time for SPDP/SEDP.
    session.settle(timing::DAEMON_FIRST_SETTLE_MIN, timing::SETTLE_QUIET, session.settle_cap(timing::SETTLE_MAX_DEFAULT));
    loop {
        // Keep reading node reports while nobody asks: the reader holds a limited number.
        while !readable(&listener, timing::DAEMON_IDLE_POLL) {
            session.poll_discovery();
        }
        let Ok((stream, _)) = listener.accept() else { continue };
        let _ = stream.set_read_timeout(Some(timing::DAEMON_READ_TIMEOUT));
        let mut reader = BufReader::new(match stream.try_clone() {
            Ok(s) => s,
            Err(_) => continue,
        });
        let mut line = String::new();
        if reader.read_line(&mut line).is_err() {
            continue;
        }
        let reply = match serde_json::from_str::<Request>(&line) {
            Ok(Request::Graph) => Reply::Graph { graph: session.graph() },
            Ok(Request::Status) => Reply::Status {
                status: Status {
                    pid: std::process::id(),
                    domain,
                    uptime_ms: started.elapsed().as_millis() as u64,
                    version: env!("CARGO_PKG_VERSION").into(),
                },
            },
            Ok(Request::Stop) => {
                let _ = writeln!(&stream, "{}", serde_json::to_string(&Reply::Ok)?);
                let _ = std::fs::remove_file(&path);
                return Ok(());
            }
            Err(_) => continue,
        };
        let mut out = serde_json::to_string(&reply)?;
        out.push('\n');
        let _ = (&stream).write_all(out.as_bytes());
    }
}

/// Wait up to `timeout` for a connection.
fn readable(l: &UnixListener, timeout: Duration) -> bool {
    use std::os::fd::AsRawFd;
    let mut p = libc::pollfd { fd: l.as_raw_fd(), events: libc::POLLIN, revents: 0 };
    // SAFETY: `p` is one valid pollfd for the duration of the call.
    unsafe { libc::poll(&mut p, 1, timeout.as_millis() as i32) > 0 }
}
