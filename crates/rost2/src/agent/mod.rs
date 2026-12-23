//! Commands made for AI agents (and people in a hurry): one call that looks at
//! the whole robot, ends by itself and answers briefly. ros2 has none of them.
//!
//! * `diagnose`: what is wrong, or what changed since a saved snapshot
//! * `snapshot`: everything that was observed, as JSON
//! * `mcp`: these and all read-only ros2 commands as Model Context Protocol tools

mod findings;
mod mcp;
mod observe;

use crate::ctx::{Ctx, println};
use anyhow::{Context, Result, bail};
use clap::{Args, Parser};
use findings::{Finding, Level};
use observe::{Observation, Options};
use rost2_dds::timing;
use std::path::PathBuf;

#[derive(Parser)]
#[command(name = "rost2", bin_name = "rost2", disable_help_subcommand = true)]
enum AgentCli {
    /// Watch the robot for a few seconds and report what is wrong. Read-only.
    /// Exit code: 0 no errors, 1 errors found, 2 could not look (also when no node is visible).
    Diagnose(DiagnoseArgs),
    /// Watch the robot for a few seconds and print everything as JSON. Read-only.
    Snapshot(SnapshotArgs),
    /// Serve rost2 to AI agents over the Model Context Protocol (stdin/stdout).
    /// Offers read-only commands only: an agent can look, not move the robot.
    Mcp,
}

#[derive(Args)]
struct WatchArgs {
    /// How long to watch, in seconds
    #[arg(long, value_name = "SECONDS", default_value_t = timing::OBSERVE_DEFAULT.as_secs_f64(), value_parser = positive)]
    seconds: f64,
    /// Also measure this topic although its messages are large (images, point clouds); repeatable
    #[arg(long, value_name = "NAME")]
    topic: Vec<String>,
    /// Do not ask the nodes for their parameters
    #[arg(long)]
    no_params: bool,
}

#[derive(Args)]
struct DiagnoseArgs {
    #[command(flatten)]
    watch: WatchArgs,
    /// Also report what changed since this file, written by `rost2 snapshot --save` when the robot worked
    #[arg(long, value_name = "FILE")]
    since: Option<PathBuf>,
    /// Print JSON instead of text
    #[arg(long)]
    json: bool,
}

#[derive(Args)]
struct SnapshotArgs {
    #[command(flatten)]
    watch: WatchArgs,
    /// Write the snapshot to this file instead of printing it
    #[arg(long, value_name = "FILE")]
    save: Option<PathBuf>,
    /// Only nodes, topics and services whose name contains one of these
    name: Vec<String>,
}

fn positive(s: &str) -> std::result::Result<f64, String> {
    s.parse().ok().filter(|v: &f64| v.is_finite() && *v > 0.0).ok_or_else(|| "must be a number above 0".into())
}

/// Run `args` if they are one of these commands (they are not part of ros2's parsers).
pub fn front(args: &[String]) -> Option<i32> {
    if !args.first().is_some_and(|c| ["diagnose", "snapshot", "mcp"].contains(&c.as_str())) {
        return None;
    }
    let cli = match AgentCli::try_parse_from(std::iter::once("rost2").chain(args.iter().map(String::as_str))) {
        Ok(c) => c,
        Err(e) => {
            let _ = e.print();
            return Some(if e.use_stderr() { 2 } else { 0 });
        }
    };
    let result = match cli {
        AgentCli::Mcp => return Some(mcp::serve()),
        AgentCli::Diagnose(a) => diagnose(a),
        AgentCli::Snapshot(a) => snapshot(a),
    };
    rost2_dds::session::leave_graph();
    Some(result.unwrap_or_else(|e| {
        eprintln!("{e:#}");
        2
    }))
}

fn look(a: &WatchArgs) -> Result<(Ctx, Observation)> {
    let ctx = Ctx::new();
    let topics = a.topic.iter().map(|t| rost2_dds::names::expand(t)).collect();
    let o = observe::observe(&ctx, &Options { window: timing::seconds(a.seconds), topics, params: !a.no_params })?;
    Ok((ctx, o))
}

fn load(path: &PathBuf) -> Result<Observation> {
    let text = std::fs::read_to_string(path).with_context(|| format!("cannot read {}", path.display()))?;
    let o: Observation = serde_json::from_str(&text).with_context(|| format!("{} is not a snapshot", path.display()))?;
    if o.format != observe::FORMAT {
        bail!("{} was saved by another version of rost2; save a new snapshot", path.display());
    }
    Ok(o)
}

fn snapshot(a: SnapshotArgs) -> Result<i32> {
    let (_ctx, mut o) = look(&a.watch)?;
    if let Some(path) = &a.save {
        std::fs::write(path, serde_json::to_string(&o)?).with_context(|| format!("cannot write {}", path.display()))?;
        println(&format!("Saved {} nodes and {} topics to {}", o.nodes.len(), o.topics.len(), path.display()));
        return Ok(0);
    }
    if !a.name.is_empty() {
        let wanted = |n: &String| a.name.iter().any(|w| n.contains(w.as_str()));
        o.nodes.retain(|n, _| wanted(n));
        o.topics.retain(|n, _| wanted(n));
        o.services.retain(|n, _| wanted(n));
    }
    println(&serde_json::to_string(&o)?);
    Ok(0)
}

fn diagnose(a: DiagnoseArgs) -> Result<i32> {
    // before watching: a wrong file name should not cost the wait
    let old = a.since.as_ref().map(load).transpose()?;
    let (_ctx, o) = look(&a.watch)?;
    let found = findings::find(&o);
    let changed = old.as_ref().map(|old| findings::compare(old, &o));
    if a.json {
        println(&serde_json::to_string(&serde_json::json!({
            "nodes": o.nodes.len(), "topics": o.topics.len(), "seconds": o.seconds, "domain": o.domain, "rmw": o.rmw,
            "findings": found, "changes": changed, "quiet": quiet(&o), "not_measured": not_measured(&o),
        }))?);
    } else {
        println(report(&o, &found, changed.as_deref()).trim_end());
    }
    if o.nodes.is_empty() {
        return Ok(2);
    }
    let error = |v: &[Finding]| v.iter().any(|f| f.level == Level::Error);
    Ok(i32::from(error(&found) || changed.as_deref().is_some_and(error)))
}

/// Topics with a publisher and no message; normal for events and commands.
fn quiet(o: &Observation) -> Vec<&str> {
    let silent = |t: &observe::Topic| t.traffic.as_ref().is_some_and(|m| m.messages == 0);
    o.topics.iter().filter(|(n, t)| silent(t) && !["/rosout", "/parameter_events"].contains(&n.as_str())).map(|(n, _)| n.as_str()).collect()
}

fn not_measured(o: &Observation) -> Vec<String> {
    o.topics.iter().filter_map(|(n, t)| Some(format!("{n} ({})", t.not_measured.as_ref()?))).collect()
}

fn report(o: &Observation, found: &[Finding], changed: Option<&[Finding]>) -> String {
    let mut s = format!("{} nodes, {} topics, watched for {:.1} s ({}, domain {})\n", o.nodes.len(), o.topics.len(), o.seconds, o.rmw, o.domain);
    if o.nodes.is_empty() {
        s += "No ROS nodes are visible. Check that the robot runs, and that ROS_DOMAIN_ID, RMW_IMPLEMENTATION and\nROS_AUTOMATIC_DISCOVERY_RANGE / ROS_STATIC_PEERS are the same as on the robot.\n";
        return s;
    }
    let mut section = |title: &str, list: &[Finding], none: &str| {
        s += &format!("\n{title}\n");
        if list.is_empty() {
            s += &format!("  {none}\n");
        }
        for f in list {
            let level = match f.level {
                Level::Error => "ERROR",
                Level::Warning => "WARN ",
                Level::Note => "note ",
            };
            s += &format!("{level} {} [{}] {}\n", f.about, f.rule, f.what);
            if !f.next.is_empty() {
                s += &format!("      next: {}\n", f.next);
            }
        }
    };
    if let Some(c) = changed {
        section("CHANGED since the saved snapshot", c, "nothing");
    }
    section("PROBLEMS", found, "none found in connections, message flow, stamps, transforms, parameters, logs and diagnostics");
    let (quiet, skipped) = (quiet(o), not_measured(o));
    if !quiet.is_empty() {
        s += &format!("\nNo messages while watching (normal for events and commands): {}\n", quiet.join(", "));
    }
    if !skipped.is_empty() {
        s += &format!("\nNot measured: {}\n  add --topic NAME to measure one\n", skipped.join(", "));
    }
    s
}
