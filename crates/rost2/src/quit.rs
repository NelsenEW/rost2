//! Leaving the ROS graph when the process is stopped: Ctrl-C, SIGTERM, SIGHUP
//! and a closed stdout (`| head`) end most verbs without running destructors.

use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use std::sync::{Arc, Once, OnceLock};

static PIPE_WRITE: AtomicI32 = AtomicI32::new(-1);
static STOP_FLAG: OnceLock<Arc<AtomicBool>> = OnceLock::new();
static LEAVING: AtomicBool = AtomicBool::new(false);

/// `process::exit` after telling the graph that we are gone.
pub fn exit(code: i32) -> ! {
    if LEAVING.swap(true, Ordering::SeqCst) {
        // The signal thread is ending the process with the signal's status.
        loop {
            std::thread::park();
        }
    }
    rost2_dds::session::leave_graph();
    std::process::exit(code)
}

/// Let SIGTERM request a stop through `flag` instead of ending the process
/// (for verbs with something to finish, like a bag's metadata).
pub fn stop_on_sigterm(flag: Arc<AtomicBool>) {
    let _ = STOP_FLAG.set(flag);
    install();
}

extern "C" fn on_signal(sig: libc::c_int) {
    // Async-signal-safe: hand the number to the thread.
    let b = sig as u8;
    unsafe { libc::write(PIPE_WRITE.load(Ordering::Relaxed), (&b as *const u8).cast(), 1) };
}

/// Handle SIGINT/SIGTERM/SIGHUP where nothing else does: ignored signals stay
/// ignored, and verbs with their own SIGINT handler keep it. The process still
/// dies from the signal, so callers see the usual exit status.
pub fn install() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| unsafe {
        let mut fds = [0 as libc::c_int; 2];
        if libc::pipe2(fds.as_mut_ptr(), libc::O_CLOEXEC) != 0 {
            return;
        }
        PIPE_WRITE.store(fds[1], Ordering::Relaxed);
        let read_end = fds[0];
        let spawned = std::thread::Builder::new().name("signals".into()).spawn(move || {
            loop {
                let mut b = 0u8;
                let n = libc::read(read_end, (&mut b as *mut u8).cast(), 1);
                if n < 0 && std::io::Error::last_os_error().kind() == std::io::ErrorKind::Interrupted {
                    continue;
                }
                if n != 1 {
                    return;
                }
                let sig = b as libc::c_int;
                if let (libc::SIGTERM, Some(f)) = (sig, STOP_FLAG.get()) {
                    f.store(true, Ordering::SeqCst);
                    continue;
                }
                if !LEAVING.swap(true, Ordering::SeqCst) {
                    rost2_dds::session::leave_graph();
                }
                libc::signal(sig, libc::SIG_DFL);
                libc::kill(libc::getpid(), sig);
            }
        });
        if spawned.is_err() {
            return;
        }
        for sig in [libc::SIGINT, libc::SIGTERM, libc::SIGHUP] {
            let mut old: libc::sigaction = std::mem::zeroed();
            if libc::sigaction(sig, std::ptr::null(), &mut old) == 0 && old.sa_sigaction == libc::SIG_DFL {
                let mut new: libc::sigaction = std::mem::zeroed();
                new.sa_sigaction = on_signal as extern "C" fn(libc::c_int) as usize;
                new.sa_flags = libc::SA_RESTART;
                libc::sigemptyset(&mut new.sa_mask);
                libc::sigaction(sig, &new, std::ptr::null_mut());
            }
        }
    });
}
