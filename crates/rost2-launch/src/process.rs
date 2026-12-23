//! Child processes the way `osrf_pycommon.async_execute_process` starts
//! them (stdin/stdout/stderr pipes or ptys, same process group), with reader
//! and waiter threads feeding the executor's channel; plus the launch
//! process' own signal handling.

use std::fs::File;
use std::io::Read;
use std::os::fd::{FromRawFd, OwnedFd};
use std::os::unix::process::CommandExt;
use std::process::{Command, Stdio};
use std::sync::mpsc::{Sender, channel};
use std::time::Duration;

/// After a process has ended, wait at most this long for the rest of its
/// output: a grandchild may keep the pipe open forever.
const OUTPUT_DRAIN_WAIT: Duration = Duration::from_millis(250);

/// Messages from helper threads to the executor loop.
pub enum Ext {
    Output { proc: usize, stderr: bool, data: Vec<u8> },
    Exited { proc: usize, code: i32 },
    Signal(i32),
    /// A background job (service call) finished.
    Done { future: usize, result: std::result::Result<String, String> },
    /// `lifecycle_msgs/msg/TransitionEvent` received for a lifecycle node.
    Transition { node: String, transition_id: u8, transition: String, start_id: u8, start: String, goal_id: u8, goal: String, timestamp: u64 },
}

pub fn pipe() -> std::io::Result<(File, File)> {
    let mut fds = [0i32; 2];
    if unsafe { libc::pipe2(fds.as_mut_ptr(), libc::O_CLOEXEC) } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    unsafe { Ok((File::from_raw_fd(fds[0]), File::from_raw_fd(fds[1]))) }
}

fn openpty() -> std::io::Result<(OwnedFd, OwnedFd)> {
    let mut master = 0;
    let mut slave = 0;
    let r = unsafe { libc::openpty(&mut master, &mut slave, std::ptr::null_mut(), std::ptr::null(), std::ptr::null()) };
    if r != 0 {
        return Err(std::io::Error::last_os_error());
    }
    unsafe {
        libc::fcntl(master, libc::F_SETFD, libc::FD_CLOEXEC);
        Ok((OwnedFd::from_raw_fd(master), OwnedFd::from_raw_fd(slave)))
    }
}

pub struct Spawned {
    pub pid: u32,
    /// write end of the child's stdin pipe; kept open like asyncio does
    pub stdin: Option<std::process::ChildStdin>,
}

pub struct SpawnSpec<'a> {
    pub cmd: &'a [String],
    pub cwd: Option<&'a str>,
    pub env: &'a std::collections::BTreeMap<String, String>,
    pub shell: bool,
    pub emulate_tty: bool,
}

/// Start a process; output and exit status arrive on `tx` tagged `proc`.
pub fn spawn(spec: SpawnSpec, proc: usize, tx: Sender<Ext>) -> std::io::Result<Spawned> {
    let mut c = if spec.shell {
        let mut c = Command::new("/bin/sh");
        c.arg("-c").arg(spec.cmd.join(" "));
        c
    } else {
        let Some(first) = spec.cmd.first() else {
            return Err(std::io::Error::new(std::io::ErrorKind::InvalidInput, "empty command"));
        };
        let mut c = Command::new(first);
        c.args(&spec.cmd[1..]);
        c
    };
    c.env_clear().envs(spec.env.iter());
    if let Some(d) = spec.cwd {
        c.current_dir(d);
    }
    c.stdin(Stdio::piped());
    // children start with default signal dispositions
    unsafe {
        c.pre_exec(|| {
            libc::signal(libc::SIGINT, libc::SIG_DFL);
            libc::signal(libc::SIGTERM, libc::SIG_DFL);
            libc::signal(libc::SIGQUIT, libc::SIG_DFL);
            libc::signal(libc::SIGPIPE, libc::SIG_DFL);
            let mut set: libc::sigset_t = std::mem::zeroed();
            libc::sigemptyset(&mut set);
            libc::sigprocmask(libc::SIG_SETMASK, &set, std::ptr::null_mut());
            Ok(())
        });
    }
    let (out_r, err_r): (File, File);
    let mut child;
    if spec.emulate_tty {
        let (om, os) = openpty()?;
        let (em, es) = openpty()?;
        c.stdout(Stdio::from(os)).stderr(Stdio::from(es));
        child = c.spawn()?;
        out_r = File::from(om);
        err_r = File::from(em);
    } else {
        c.stdout(Stdio::piped()).stderr(Stdio::piped());
        child = c.spawn()?;
        out_r = File::from(OwnedFd::from(child.stdout.take().unwrap()));
        err_r = File::from(OwnedFd::from(child.stderr.take().unwrap()));
    }
    drop(c);
    let pid = child.id();
    let stdin = child.stdin.take();
    let (eof_tx, eof_rx) = channel::<()>();
    for (mut f, is_err) in [(out_r, false), (err_r, true)] {
        let tx = tx.clone();
        let eof_tx = eof_tx.clone();
        std::thread::spawn(move || {
            let mut buf = vec![0u8; 65536];
            loop {
                match f.read(&mut buf) {
                    Ok(0) => break,
                    Ok(n) => {
                        if tx.send(Ext::Output { proc, stderr: is_err, data: buf[..n].to_vec() }).is_err() {
                            break;
                        }
                    }
                    // EIO: pty slave closed
                    Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                    Err(_) => break,
                }
            }
            let _ = eof_tx.send(());
        });
    }
    drop(eof_tx);
    std::thread::spawn(move || {
        let st = child.wait();
        let code = match st {
            Ok(s) => {
                use std::os::unix::process::ExitStatusExt;
                match (s.code(), s.signal()) {
                    (Some(c), _) => c,
                    (None, Some(sig)) => -sig,
                    _ => -1,
                }
            }
            Err(_) => -1,
        };
        // let the readers drain what the process wrote (a grandchild may
        // hold the pipe open, so do not wait forever)
        for _ in 0..2 {
            if eof_rx.recv_timeout(OUTPUT_DRAIN_WAIT).is_err() {
                break;
            }
        }
        let _ = tx.send(Ext::Exited { proc, code });
    });
    Ok(Spawned { pid, stdin })
}

pub fn send_signal(pid: u32, sig: i32) -> std::io::Result<()> {
    if unsafe { libc::kill(pid as i32, sig) } != 0 {
        return Err(std::io::Error::last_os_error());
    }
    Ok(())
}

pub fn signal_name(sig: i32) -> &'static str {
    match sig {
        libc::SIGINT => "SIGINT",
        libc::SIGTERM => "SIGTERM",
        libc::SIGKILL => "SIGKILL",
        libc::SIGQUIT => "SIGQUIT",
        libc::SIGHUP => "SIGHUP",
        libc::SIGUSR1 => "SIGUSR1",
        libc::SIGUSR2 => "SIGUSR2",
        _ => "SIGNAL",
    }
}

static mut SIG_PIPE_W: i32 = -1;
/// Signals received but not yet handled (bit per signal number), so the
/// executor can handle them before anything else it already has queued.
static PENDING: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Signals delivered since the last call.
pub fn take_pending_signals() -> Vec<i32> {
    let bits = PENDING.swap(0, std::sync::atomic::Ordering::SeqCst);
    (0..64).filter(|i| bits & (1u64 << i) != 0).collect()
}

extern "C" fn on_signal(sig: libc::c_int) {
    let b = sig as u8;
    PENDING.fetch_or(1u64 << (sig as u64 & 63), std::sync::atomic::Ordering::SeqCst);
    unsafe {
        let fd = SIG_PIPE_W;
        if fd >= 0 {
            libc::write(fd, &b as *const u8 as *const libc::c_void, 1);
        }
    }
}

/// (Re-)install the launch signal handlers (the embedded interpreter
/// installs its own when it starts).
pub fn reinstall_signal_handlers() {
    unsafe {
        if SIG_PIPE_W < 0 {
            return;
        }
        for s in [libc::SIGINT, libc::SIGTERM, libc::SIGQUIT] {
            libc::signal(s, on_signal as *const () as libc::sighandler_t);
        }
    }
}

/// Route SIGINT/SIGTERM/SIGQUIT to the executor (`AsyncSafeSignalManager`).
pub fn install_signal_handlers(tx: Sender<Ext>) {
    let Ok((mut r, w)) = pipe() else { return };
    unsafe {
        use std::os::fd::IntoRawFd;
        SIG_PIPE_W = w.into_raw_fd();
    }
    reinstall_signal_handlers();
    std::thread::spawn(move || {
        let mut b = [0u8; 1];
        while let Ok(1) = r.read(&mut b) {
            if tx.send(Ext::Signal(b[0] as i32)).is_err() {
                break;
            }
        }
    });
}
