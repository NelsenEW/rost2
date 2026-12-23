//! `rost2 mcp`: a Model Context Protocol server on stdin/stdout.
//!
//! Three tools: `diagnose`, `snapshot`, and `ros2` for every ros2 command that only
//! looks. A short list keeps the agent's context small. Each call runs this binary
//! again, with a time limit and a size limit, so that `topic echo` or `topic hz` ends
//! by itself and a failing call cannot take the server down.

use rost2_dds::timing;
use serde_json::{Value, json};
use std::io::{BufRead, Read, Write};
use std::os::unix::process::CommandExt;
use std::process::{Command, Stdio};
use std::sync::mpsc;
use std::time::{Duration, Instant};

/// Newest protocol revision this server was written for; an older one that the
/// client asks for works as well (nothing here depends on the difference).
const PROTOCOL: &str = "2025-06-18";

/// Longest answer in bytes, about 5,000 tokens. The rest is cut, with a hint.
const MAX_ANSWER: usize = 20_000;

/// ros2 commands that cannot change anything on the robot or on disk.
const READ_ONLY: &[(&str, &[&str])] = &[
    ("action", &["echo", "find", "info", "list", "type"]),
    ("bag", &["info"]),
    ("component", &["list", "types"]),
    ("interface", &["list", "package", "packages", "proto", "show"]),
    ("lifecycle", &["get", "list", "nodes"]),
    ("node", &["info", "list"]),
    ("param", &["describe", "dump", "get", "list"]),
    ("pkg", &["executables", "list", "prefix", "xml"]),
    ("service", &["echo", "find", "info", "list", "type"]),
    ("topic", &["bw", "delay", "echo", "find", "hz", "info", "list", "type"]),
];

pub fn serve() -> i32 {
    let stdin = std::io::stdin().lock();
    for line in stdin.lines() {
        let Ok(line) = line else { break };
        if line.trim().is_empty() {
            continue;
        }
        let reply = match serde_json::from_str::<Value>(&line) {
            Ok(m) => handle(&m),
            Err(e) => Some(error(Value::Null, -32700, &format!("invalid JSON: {e}"))),
        };
        if let Some(r) = reply {
            let mut out = std::io::stdout().lock();
            if writeln!(out, "{r}").and_then(|_| out.flush()).is_err() {
                break;
            }
        }
    }
    0
}

fn error(id: Value, code: i32, message: &str) -> Value {
    json!({"jsonrpc": "2.0", "id": id, "error": {"code": code, "message": message}})
}

/// The answer to one message; `None` for notifications.
fn handle(m: &Value) -> Option<Value> {
    let id = m.get("id")?.clone();
    let method = m["method"].as_str().unwrap_or_default();
    let result = match method {
        "initialize" => json!({
            "protocolVersion": m["params"]["protocolVersion"].as_str().filter(|v| *v <= PROTOCOL).unwrap_or(PROTOCOL),
            "capabilities": {"tools": {}},
            "serverInfo": {"name": "rost2", "version": env!("CARGO_PKG_VERSION")},
            "instructions": "Looks at a running ROS 2 robot; cannot change it. Start with diagnose: it checks the whole robot in one call. Then use ros2 for details about what it names.",
        }),
        "ping" => json!({}),
        "tools/list" => json!({"tools": tools()}),
        "tools/call" => {
            let (name, args) = (m["params"]["name"].as_str().unwrap_or_default(), &m["params"]["arguments"]);
            let Some(call) = call(name, args) else { return Some(error(id, -32602, &format!("unknown tool '{name}'"))) };
            let (text, failed) = match call {
                Ok(text) => (text, false),
                Err(text) => (text, true),
            };
            json!({"content": [{"type": "text", "text": text}], "isError": failed})
        }
        _ => return Some(error(id, -32601, &format!("unknown method '{method}'"))),
    };
    Some(json!({"jsonrpc": "2.0", "id": id, "result": result}))
}

fn tools() -> Value {
    let seconds = json!({"type": "number", "description": "How long to watch (default 3). Use more for topics slower than 1 Hz."});
    let topics = json!({"type": "array", "items": {"type": "string"}, "description": "Image or point cloud topics to measure too; they are skipped by default to spare the robot's network."});
    let commands: Vec<String> = READ_ONLY.iter().map(|(c, v)| format!("{c} {}", v.join("|"))).collect();
    let read_only = json!({"readOnlyHint": true, "openWorldHint": false});
    json!([
        {
            "name": "diagnose",
            "description": "Check a whole ROS 2 robot in one call and get a short list of problems with evidence: QoS and type mismatches, wrong topic names, silent sensors, frozen, crashed or duplicate nodes, broken tf tree, wrong clocks, inactive lifecycle nodes, error logs, diagnostics. Call this first.",
            "annotations": read_only,
            "inputSchema": {"type": "object", "properties": {
                "seconds": seconds, "topics": topics,
                "since": {"type": "string", "description": "Snapshot file from when the robot worked: also lists what changed (parameters, rates, nodes, QoS, transforms)."},
            }},
        },
        {
            "name": "snapshot",
            "description": "Everything observed, as JSON: publishers and subscribers with QoS, rates, frames, stamp ages, parameters, transforms, logs. Large; name the parts of interest.",
            "annotations": read_only,
            "inputSchema": {"type": "object", "properties": {
                "names": {"type": "array", "items": {"type": "string"}, "description": "Only nodes, topics and services whose name contains one of these."},
                "seconds": seconds, "topics": topics,
            }},
        },
        {
            "name": "ros2",
            "description": format!("Run a ros2 command that only looks, with its usual options. Commands that stream (topic echo, hz, bw, delay) are stopped after `seconds`. Available: {}.", commands.join("; ")),
            "annotations": read_only,
            "inputSchema": {"type": "object", "required": ["args"], "properties": {
                "args": {"type": "array", "items": {"type": "string"}, "description": "Without 'ros2', e.g. [\"topic\", \"echo\", \"/odom\", \"--once\"]"},
                "seconds": {"type": "number", "description": "Time limit (default 5)"},
            }},
        },
    ])
}

fn strings(v: &Value) -> Vec<String> {
    v.as_array().into_iter().flatten().filter_map(Value::as_str).map(String::from).collect()
}

/// `None` for an unknown tool; `Err` is a message for the agent.
fn call(name: &str, a: &Value) -> Option<Result<String, String>> {
    let seconds = a["seconds"].as_f64().filter(|s| *s > 0.0);
    match name {
        "diagnose" | "snapshot" => {
            let window = seconds.map_or(timing::OBSERVE_DEFAULT, timing::seconds).min(timing::AGENT_CALL_MAX);
            let mut args = vec![name.to_string(), format!("--seconds={}", window.as_secs_f64())];
            args.extend(strings(&a["topics"]).into_iter().map(|t| format!("--topic={t}")));
            if let Some(f) = a["since"].as_str().filter(|_| name == "diagnose") {
                args.push(format!("--since={f}"));
            }
            if name == "snapshot" {
                args.push("--".into());
                args.extend(strings(&a["names"]));
            }
            Some(run(&args, window + timing::AGENT_CALL_OVERHEAD))
        }
        "ros2" => {
            let args = strings(&a["args"]);
            let limit = seconds.map_or(timing::AGENT_CALL_DEFAULT, timing::seconds).min(timing::AGENT_CALL_MAX);
            Some(allowed(&args).and_then(|()| run(&args, limit)))
        }
        _ => None,
    }
}

/// Options go after the verb, so that nothing can hide the verb from this check.
fn allowed(args: &[String]) -> Result<(), String> {
    let list = || READ_ONLY.iter().map(|(c, v)| format!("{c} {}", v.join("|"))).collect::<Vec<_>>().join("; ");
    let is_help = |a: Option<&String>| a.is_none_or(|a| a == "-h" || a == "--help");
    let Some(command) = args.first() else { return Err(format!("no command given. Available: {}", list())) };
    let Some((_, verbs)) = READ_ONLY.iter().find(|(c, _)| c == command) else {
        return Err(format!("'{command}' is not available: this server only looks at the robot. Available: {}", list()));
    };
    if is_help(args.get(1)) {
        return Ok(());
    }
    let verb = &args[1];
    if !verbs.contains(&verb.as_str()) {
        return Err(format!("'{command} {verb}' is not available: this server only looks at the robot. Available: {command} {}", verbs.join("|")));
    }
    Ok(())
}

/// Run this binary with `args` for at most `limit`; both outputs, cut to a readable size.
fn run(args: &[String], limit: Duration) -> Result<String, String> {
    let me = std::env::current_exe().map_err(|e| e.to_string())?;
    let mut child = Command::new(me)
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .process_group(0)
        .spawn()
        .map_err(|e| e.to_string())?;
    let (tx, rx) = mpsc::channel::<Vec<u8>>();
    let pipes: [Option<Box<dyn Read + Send>>; 2] =
        [child.stdout.take().map(|p| Box::new(p) as Box<dyn Read + Send>), child.stderr.take().map(|p| Box::new(p) as Box<dyn Read + Send>)];
    for mut p in pipes.into_iter().flatten() {
        let tx = tx.clone();
        std::thread::spawn(move || {
            let mut b = [0; 8192];
            while let Ok(n @ 1..) = p.read(&mut b) {
                if tx.send(b[..n].to_vec()).is_err() {
                    break;
                }
            }
        });
    }
    drop(tx);
    let deadline = Instant::now() + limit;
    let (mut out, mut stopped) = (vec![], None);
    loop {
        match rx.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
            Ok(b) if out.len() <= MAX_ANSWER => out.extend(b),
            Ok(_) => {
                stopped = Some(format!("cut after {MAX_ANSWER} characters; ask for less, e.g. one topic, --field, or --once"));
                break;
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {
                stopped = Some(format!("stopped after {:.0} s", limit.as_secs_f64()));
                break;
            }
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        }
    }
    if stopped.is_some() {
        end(&mut child);
        // what it still printed while it ended
        while let Ok(b) = rx.recv_timeout(timing::AGENT_STOP_POLL) {
            out.extend(b);
        }
    }
    let code = child.wait().ok().and_then(|s| s.code());
    let mut text = String::from_utf8_lossy(&out[..out.len().min(MAX_ANSWER)]).into_owned();
    if text.trim().is_empty() {
        text = "(no output)".into();
    }
    if let Some(s) = &stopped {
        text += &format!("\n[{s}]");
    }
    // 1 is also how `diagnose` says that it found errors
    match code {
        Some(0) | None => Ok(text),
        Some(1) if args[0] == "diagnose" => Ok(text),
        Some(_) if stopped.is_some() => Ok(text),
        Some(_) => Err(text),
    }
}

/// Ctrl-C first, so that it leaves the ROS graph; kill if that takes too long.
fn end(child: &mut std::process::Child) {
    unsafe { libc::kill(child.id() as libc::c_int, libc::SIGINT) };
    let start = Instant::now();
    while start.elapsed() < timing::AGENT_STOP_WAIT {
        if !matches!(child.try_wait(), Ok(None)) {
            return;
        }
        std::thread::sleep(timing::AGENT_STOP_POLL);
    }
    let _ = child.kill();
}

#[cfg(test)]
mod tests {
    use super::*;

    fn check(line: &str) -> bool {
        allowed(&line.split_whitespace().map(String::from).collect::<Vec<_>>()).is_ok()
    }

    #[test]
    fn only_looking_is_allowed() {
        for ok in ["topic list -t", "topic echo /x --once", "param get /n p", "topic -h", "node", "interface show std_msgs/msg/String"] {
            assert!(check(ok), "{ok}");
        }
        for no in [
            "", "topic pub /cmd_vel x", "param set /n p 1", "param load /n f", "service call /s t", "action send_goal /a t g", "lifecycle set /n activate",
            "run a b", "launch a b", "bag record -a", "bag play x", "component load /c p t", "doctor", "daemon stop", "security create_key a b", "mcp",
            "snapshot --save x", "topic --include-hidden-topics pub /x", "--use-python-default-buffering topic pub", "pkg create x", "multicast send", "topic pu",
        ] {
            assert!(!check(no), "{no}");
        }
    }

    #[test]
    fn commands_exist() {
        for (c, verbs) in READ_ONLY {
            for v in *verbs {
                assert!(crate::argparse::find(&format!("{c} {v}")).is_some(), "{c} {v}");
            }
        }
    }

    #[test]
    fn protocol() {
        let ask = |m: Value| handle(&m);
        let r = ask(json!({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}})).unwrap();
        assert_eq!(r["result"]["protocolVersion"], "2024-11-05");
        let r = ask(json!({"id": 1, "method": "initialize", "params": {"protocolVersion": "2099-01-01"}})).unwrap();
        assert_eq!(r["result"]["protocolVersion"], PROTOCOL);
        assert!(ask(json!({"method": "notifications/initialized"})).is_none());
        let r = ask(json!({"id": "a", "method": "tools/list"})).unwrap();
        assert_eq!((r["id"].as_str(), r["result"]["tools"].as_array().map(Vec::len)), (Some("a"), Some(3)));
        assert_eq!(ask(json!({"id": 2, "method": "tools/call", "params": {"name": "x"}})).unwrap()["error"]["code"], -32602);
        assert_eq!(ask(json!({"id": 3, "method": "nope"})).unwrap()["error"]["code"], -32601);
        let r = ask(json!({"id": 4, "method": "tools/call", "params": {"name": "ros2", "arguments": {"args": ["topic", "pub"]}}})).unwrap();
        assert_eq!(r["result"]["isError"], true);
    }
}
