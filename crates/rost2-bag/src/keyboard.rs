//! Keyboard controls (the `keyboard_handler` package): read keys from a TTY
//! stdin in raw mode on a background thread.

use std::sync::mpsc::{Receiver, channel};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Key {
    Space,
    CursorUp,
    CursorDown,
    CursorRight,
    CursorLeft,
    Other,
}

impl Key {
    /// `enum_key_code_to_str`.
    pub fn name(self) -> &'static str {
        match self {
            Key::Space => "SPACE",
            Key::CursorUp => "CURSOR_UP",
            Key::CursorDown => "CURSOR_DOWN",
            Key::CursorRight => "CURSOR_RIGHT",
            Key::CursorLeft => "CURSOR_LEFT",
            Key::Other => "UNKNOWN",
        }
    }
}

pub struct Keyboard {
    pub keys: Receiver<Key>,
    saved: Option<libc::termios>,
}

impl Keyboard {
    /// Start reading keys. Like `KeyboardHandler`, prints a notice and
    /// returns `None` when stdin is not a terminal.
    pub fn start() -> Option<Keyboard> {
        // SAFETY: isatty/tcgetattr/tcsetattr on fd 0 with a valid termios buffer.
        unsafe {
            if libc::isatty(0) == 0 {
                eprint!("stdin is not a terminal device. Keyboard handling disabled.");
                return None;
            }
            let mut t: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(0, &mut t) != 0 {
                return None;
            }
            let saved = t;
            t.c_lflag &= !(libc::ICANON | libc::ECHO);
            t.c_cc[libc::VMIN] = 1;
            t.c_cc[libc::VTIME] = 0;
            libc::tcsetattr(0, libc::TCSANOW, &t);
            let (tx, rx) = channel();
            std::thread::spawn(move || {
                let mut buf = [0u8; 8];
                loop {
                    // SAFETY: reading into a local buffer.
                    let n = libc::read(0, buf.as_mut_ptr() as *mut libc::c_void, buf.len());
                    if n <= 0 {
                        break;
                    }
                    let b = &buf[..n as usize];
                    let key = match b {
                        [b' ', ..] => Key::Space,
                        [0x1b, b'[', b'A', ..] => Key::CursorUp,
                        [0x1b, b'[', b'B', ..] => Key::CursorDown,
                        [0x1b, b'[', b'C', ..] => Key::CursorRight,
                        [0x1b, b'[', b'D', ..] => Key::CursorLeft,
                        _ => Key::Other,
                    };
                    if tx.send(key).is_err() {
                        break;
                    }
                }
            });
            Some(Keyboard { keys: rx, saved: Some(saved) })
        }
    }

    pub fn try_key(&self) -> Option<Key> {
        self.keys.try_recv().ok()
    }
}

impl Drop for Keyboard {
    fn drop(&mut self) {
        if let Some(t) = self.saved.take() {
            // SAFETY: restoring the attributes saved in `start`.
            unsafe {
                libc::tcsetattr(0, libc::TCSANOW, &t);
            }
        }
    }
}
