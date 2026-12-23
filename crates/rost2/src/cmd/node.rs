//! `ros2 node ...`

use crate::StrategyArgs;
use crate::cmd::select::arg_or_select;
use crate::ctx::{Ctx, print};
use anyhow::{Result, bail};
use clap::{Args, Subcommand};
use rost2_dds::names;
use std::collections::{BTreeMap, BTreeSet};

#[derive(Subcommand)]
pub enum NodeCmd {
    /// Output a list of available nodes
    List(ListArgs),
    /// Output information about a node
    Info(InfoArgs),
}

#[derive(Args)]
pub struct ListArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Display all nodes even hidden ones
    #[arg(short = 'a', long)]
    all: bool,
    /// Only display the number of nodes discovered
    #[arg(short = 'c', long)]
    count_nodes: bool,
}

#[derive(Args)]
pub struct InfoArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Display hidden topics, services, and actions as well
    #[arg(long)]
    include_hidden: bool,
    /// Node name to request information
    node_name: Option<String>,
}

pub fn run(ctx: &Ctx, cmd: NodeCmd) -> Result<i32> {
    match cmd {
        NodeCmd::List(a) => {
            let g = ctx.graph(&a.s.graph_opts())?;
            let names = g.node_names(a.all);
            if a.count_nodes {
                crate::ctx::println(&names.len().to_string());
            } else if !names.is_empty() {
                let mut dedup = names.clone();
                dedup.dedup();
                if dedup.len() != names.len() {
                    eprintln!("WARNING: Be aware that there are nodes in the graph that share an exact name, which can have unintended side effects.");
                }
                print(&(names.join("\n") + "\n"));
            }
            Ok(0)
        }
        NodeCmd::Info(a) => info(ctx, a),
    }
}

fn section(out: &mut String, title: &str, items: &BTreeMap<String, BTreeSet<String>>, include_hidden: bool) {
    out.push_str(&format!("  {title}:\n"));
    let rows: Vec<String> = items
        .iter()
        .filter(|(n, _)| include_hidden || !names::is_hidden(n))
        .map(|(n, t)| format!("    {n}: {}", t.iter().cloned().collect::<Vec<_>>().join(", ")))
        .collect();
    out.push_str(&rows.join("\n"));
    out.push('\n');
}

fn info(ctx: &Ctx, a: InfoArgs) -> Result<i32> {
    let g = ctx.graph(&a.s.graph_opts())?;
    let Some(node_name) = arg_or_select(a.node_name, || Ok(g.node_names(a.include_hidden)), "nodes", "Select node for info:")? else { return Ok(0) };
    let count = g.node_names(a.include_hidden).iter().filter(|n| **n == node_name).count();
    if count > 1 {
        eprintln!(
            "There are {count} nodes in the graph with the exact name \"{}\". You are seeing information about only one of them.",
            node_name
        );
    }
    let Some(ni) = (if count > 0 { g.node_interfaces(&node_name) } else { None }) else {
        bail!("Unable to find node '{node_name}'");
    };
    let mut out = format!("{node_name}\n");
    section(&mut out, "Subscribers", &ni.subscribers, a.include_hidden);
    section(&mut out, "Publishers", &ni.publishers, a.include_hidden);
    section(&mut out, "Service Servers", &ni.service_servers, a.include_hidden);
    section(&mut out, "Service Clients", &ni.service_clients, a.include_hidden);
    section(&mut out, "Action Servers", &ni.action_servers, a.include_hidden);
    section(&mut out, "Action Clients", &ni.action_clients, a.include_hidden);
    print(&out);
    Ok(0)
}
