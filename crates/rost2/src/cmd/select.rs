//! `ros2cli.helpers.interactive_select`: pick an item with fzf.

use std::io::{IsTerminal, Write};
use std::process::{Command, Stdio};

pub fn interactive_select(items: &[String], prompt: &str) -> Option<String> {
    if !std::io::stdin().is_terminal() || !std::io::stdout().is_terminal() {
        eprintln!("Error: Interactive selection requires a TTY terminal.");
        return None;
    }
    let spawned = Command::new("fzf")
        .args(["--prompt", &format!("{prompt} "), "--height", "40%", "--reverse"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn();
    let mut child = match spawned {
        Ok(c) => c,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            eprintln!("Error: fzf is not installed...");
            return None;
        }
        Err(e) => {
            eprintln!("Error during interactive selection: {e}");
            return None;
        }
    };
    if let Some(mut stdin) = child.stdin.take() {
        // fzf may exit (ESC) before it has read everything
        let _ = stdin.write_all(items.join("\n").as_bytes());
    }
    let out = child.wait_with_output();
    let _ = Command::new("stty").arg("sane").status();
    let out = out.ok().filter(|o| o.status.success())?;
    let chosen = String::from_utf8_lossy(&out.stdout).trim().to_string();
    (!chosen.is_empty()).then_some(chosen)
}

/// The argument, or an interactive choice from `items`; `None` when the
/// selection was left (the caller then ends quietly with exit code 0).
pub fn arg_or_select(given: Option<String>, items: impl FnOnce() -> anyhow::Result<Vec<String>>, what: &str, prompt: &str) -> anyhow::Result<Option<String>> {
    if given.is_some() {
        return Ok(given);
    }
    let items = items()?;
    if items.is_empty() {
        anyhow::bail!("No {what} available to select from.");
    }
    Ok(interactive_select(&items, prompt))
}
