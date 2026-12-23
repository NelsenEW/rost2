//! Commands and verbs that are not built into rost2.
//!
//! A word the built-in parsers do not know is looked up, in this order:
//!
//! 1. an executable on `PATH`: `rost2-hello` is `ros2 hello`, `rost2-topic-wave` is
//!    `ros2 topic wave` (like `git` and `cargo`); it gets the arguments after the word
//! 2. a Python ros2cli extension (`ros2cli.command` / `ros2topic.verb` entry point): the
//!    whole command line goes to the installed Python `ros2`
//!
//! Built-in commands are parsed first, so neither can replace one.

use crate::cmd::extensions::{entry_points, find_ros2_script, first_line_doc};
use std::collections::BTreeMap;
use std::ffi::OsString;
use std::os::unix::fs::PermissionsExt;
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::Command;

/// Entry point group with the verbs of `command` ("" for the commands themselves).
fn group(command: &str) -> String {
    match command {
        "" => "ros2cli.command".into(),
        "security" => "sros2.verb".into(),
        "wtf" => "ros2doctor.verb".into(),
        c => format!("ros2{c}.verb"),
    }
}

fn prefix(command: &str) -> String {
    if command.is_empty() { "rost2-".into() } else { format!("rost2-{command}-") }
}

fn path_dirs() -> Vec<PathBuf> {
    let path = std::env::var_os("PATH").unwrap_or_default();
    std::env::split_paths(&path).filter(|d| !d.as_os_str().is_empty()).collect()
}

fn is_executable(p: &Path) -> bool {
    std::fs::metadata(p).is_ok_and(|m| m.is_file() && m.permissions().mode() & 0o111 != 0)
}

/// A word that can be part of a file name on `PATH` (no `/`, no leading `.` or `-`).
fn plain(word: &str) -> bool {
    word.starts_with(|c: char| c.is_ascii_alphanumeric() || c == '_')
        && word.chars().all(|c| c.is_ascii_alphanumeric() || "_-.".contains(c))
}

/// The `rost2-...` program that provides `word`.
pub fn program(command: &str, word: &str) -> Option<PathBuf> {
    if !plain(word) {
        return None;
    }
    let file = prefix(command) + word;
    path_dirs().into_iter().map(|d| d.join(&file)).find(|p| is_executable(p))
}

/// Added words of `command` with their one-line descriptions, without `builtin`.
/// `parents`: commands with verbs, whose `rost2-<command>-<verb>` programs are not
/// commands of their own.
pub fn added(command: &str, builtin: &[&str], parents: &[&str]) -> BTreeMap<String, String> {
    let mut out = BTreeMap::new();
    for ep in entry_points(&group(command)) {
        out.insert(ep.name.clone(), first_line_doc(&ep));
    }
    let pre = prefix(command);
    for dir in path_dirs().iter().rev() {
        for e in std::fs::read_dir(dir).into_iter().flatten().flatten() {
            let file = e.file_name().to_string_lossy().into_owned();
            let Some(word) = file.strip_prefix(&pre).filter(|w| plain(w)) else { continue };
            let is_verb = parents.iter().any(|p| word.strip_prefix(p).is_some_and(|r| r.starts_with('-')));
            if !(command.is_empty() && is_verb) && is_executable(&e.path()) {
                out.insert(word.to_string(), format!("Added by {file}"));
            }
        }
    }
    out.retain(|w, _| !builtin.contains(&w.as_str()));
    out
}

/// Merge added words into ros2cli's "name  description" list.
pub fn merge_list(list: &str, added: BTreeMap<String, String>) -> String {
    let mut all = added;
    for l in list.lines() {
        let (name, doc) = l.split_once(' ').unwrap_or((l, ""));
        all.insert(name.to_string(), doc.trim_start().to_string());
    }
    let width = all.keys().map(String::len).max().unwrap_or(0);
    all.iter().map(|(n, d)| format!("{n:width$}  {d}\n")).collect()
}

/// Run `word` of `command` if something provides it. `args`: the whole command line;
/// `at`: the index of `word` in it. Returns only if nothing does (None) or if
/// starting it failed (exit code).
pub fn run(command: &str, word: &str, args: &[String], at: usize) -> Option<i32> {
    let me = std::env::current_exe().ok();
    let mut cmd = if let Some(p) = program(command, word) {
        let mut c = Command::new(p);
        c.args(&args[at + 1..]);
        c
    } else {
        entry_points(&group(command)).iter().find(|e| e.name == word)?;
        // Not rost2 itself, where it was linked over the installed `ros2`.
        let is_me = |p: &PathBuf| p.canonicalize().ok().zip(me.as_ref()?.canonicalize().ok()).map(|(a, b)| a == b);
        let python = std::env::var_os("ROST2_PYTHON_ROS2").map(PathBuf::from).or_else(find_ros2_script);
        let Some(python) = python.filter(|p| is_me(p) != Some(true)) else {
            eprintln!("'{word}' is an extension of the Python ros2, which was not found");
            return Some(1);
        };
        let mut c = Command::new(python);
        c.args(args);
        c
    };
    // Lets a program call back: "$ROST2" topic list
    cmd.env("ROST2", me.map_or_else(|| OsString::from("rost2"), PathBuf::into_os_string));
    let e = cmd.exec();
    eprintln!("{}: {e}", cmd.get_program().to_string_lossy());
    Some(126)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn words() {
        assert!(plain("hello") && plain("my_tool-2.0"));
        for w in ["", "../x", "a/b", "-h", ".x", "a b"] {
            assert!(!plain(w), "{w:?}");
        }
        assert_eq!(prefix("") + "hello", "rost2-hello");
        assert_eq!(prefix("topic") + "wave", "rost2-topic-wave");
    }

    #[test]
    fn list_is_sorted_and_realigned() {
        let added = BTreeMap::from([("longer".to_string(), "Doc".to_string()), ("ab".into(), String::new())]);
        assert_eq!(merge_list("bw    Show  it\necho  Print\n", added), "ab      \nbw      Show  it\necho    Print\nlonger  Doc\n");
    }
}
