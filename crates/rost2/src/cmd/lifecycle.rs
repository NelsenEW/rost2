//! `ros2 lifecycle ...` via the lifecycle_msgs services of managed nodes
//! (`ros2lifecycle`).

use crate::StrategyArgs;
use crate::ctx::{Ctx, println};
use anyhow::{Result, bail};
use clap::{Args, Subcommand};
use rost2_core::cdr;
use rost2_core::input::{InputOptions, message_from_yaml_str};
use rost2_core::value::{Array, Struct, Value};
use rost2_dds::Graph;

#[derive(Subcommand)]
pub enum LifecycleCmd {
    /// Output a list of nodes with lifecycle
    Nodes(NodesArgs),
    /// Output a list of available transitions
    List(ListArgs),
    /// Get lifecycle state for one or more nodes
    Get(GetArgs),
    /// Trigger lifecycle state transition
    Set(SetArgs),
}

#[derive(Args)]
pub struct NodesArgs {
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
pub struct ListArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Name of the ROS node
    node_name: String,
    /// Consider hidden nodes as well
    #[arg(long)]
    include_hidden_nodes: bool,
    /// Display all existing transitions
    #[arg(short = 'a', long)]
    all: bool,
    /// Maximum time to wait for response in seconds (default: waits indefinitely)
    #[arg(long, value_name = "N", allow_hyphen_values = true)]
    timeout: Option<f64>,
}

#[derive(Args)]
pub struct GetArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Name of the ROS node. If no name is provided, then get the state for all nodes.
    node_name: Option<String>,
    /// Consider hidden nodes as well
    #[arg(long)]
    include_hidden_nodes: bool,
    /// Maximum time to wait for response in seconds (default: waits indefinitely)
    #[arg(long, value_name = "N", allow_hyphen_values = true)]
    timeout: Option<f64>,
}

#[derive(Args)]
pub struct SetArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Name of the ROS node
    node_name: String,
    /// Consider hidden nodes as well
    #[arg(long)]
    include_hidden_nodes: bool,
    /// The lifecycle transition
    transition: String,
    /// Maximum time to wait for response in seconds (default: waits indefinitely)
    #[arg(long, value_name = "N", allow_hyphen_values = true)]
    timeout: Option<f64>,
}

pub fn run(ctx: &Ctx, cmd: LifecycleCmd) -> Result<i32> {
    match cmd {
        LifecycleCmd::Nodes(a) => {
            let g = ctx.graph(&a.s.graph_opts())?;
            let nodes = lifecycle_nodes(&g, a.all);
            if a.count_nodes {
                println(&nodes.len().to_string());
            } else if !nodes.is_empty() {
                let set: std::collections::BTreeSet<_> = nodes.into_iter().collect();
                println(&set.into_iter().collect::<Vec<_>>().join("\n"));
            }
            Ok(0)
        }
        LifecycleCmd::List(a) => list(ctx, a),
        LifecycleCmd::Get(a) => get(ctx, a),
        LifecycleCmd::Set(a) => set(ctx, a),
    }
}

/// `ros2lifecycle.api.get_node_names`: nodes that serve
/// `<node>/get_state` of type `lifecycle_msgs/srv/GetState` (duplicates kept).
pub fn lifecycle_nodes(g: &Graph, include_hidden: bool) -> Vec<String> {
    let services = g.services(include_hidden);
    g.node_names(include_hidden)
        .into_iter()
        .filter(|n| services.get(&format!("{n}/get_state")).is_some_and(|t| t.contains("lifecycle_msgs/srv/GetState")))
        .collect()
}

/// `ros2node.api.get_absolute_node_name`.
fn absolute(n: &str) -> String {
    if n.starts_with('/') { n.to_string() } else { format!("/{n}") }
}

/// No reply within `--timeout`: ros2lifecycle raises (exit code 1) instead of
/// reporting an exception of that node.
#[derive(Debug)]
struct TimedOut(String);

impl std::fmt::Display for TimedOut {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for TimedOut {}

/// Call `<node>/<service>`: wait for the service as long as it takes, then
/// for the reply up to `timeout`, like ros2lifecycle.
fn call(ctx: &Ctx, node: &str, service: &str, srv_type: &str, request_yaml: &str, timeout: Option<f64>) -> Result<Struct> {
    let full = format!("lifecycle_msgs/srv/{srv_type}");
    let req_schema = ctx.registry().resolve(&format!("{full}_Request"))?;
    let resp_schema = ctx.registry().resolve(&format!("{full}_Response"))?;
    let req = message_from_yaml_str(&req_schema, request_yaml, &InputOptions::default())?;
    let mut client = ctx.service_client(&format!("{node}/{service}"), &full)?;
    client.wait_for_service(ctx, None)?;
    let Some(bytes) = client.call_within(&cdr::encode(&req)?, timeout)? else {
        return Err(TimedOut(format!("Timed out waiting for {service} response (timeout: {})", crate::cmd::service::py_seconds(timeout))).into());
    };
    Ok(cdr::decode(&resp_schema, &bytes)?)
}

/// `(id, label)` of the lifecycle_msgs State or Transition in field `name`.
fn id_label(s: &Struct, name: &str) -> (i128, String) {
    let f = s.get(name).and_then(Value::as_struct);
    (
        f.and_then(|f| f.get("id")).and_then(Value::as_i128).unwrap_or(0),
        f.and_then(|f| f.get("label")).and_then(Value::as_str).unwrap_or("").to_string(),
    )
}

/// TransitionDescription: transition, start_state, goal_state.
struct Description {
    transition: (i128, String),
    start: String,
    goal: String,
}

fn transitions(ctx: &Ctx, node: &str, service: &str, timeout: Option<f64>) -> Result<Vec<Description>> {
    let resp = call(ctx, node, service, "GetAvailableTransitions", "{}", timeout)?;
    let Some(Value::Array(Array::Struct(list))) = resp.get("available_transitions") else {
        return Ok(vec![]);
    };
    Ok(list
        .iter()
        .map(|d| Description {
            transition: id_label(d, "transition"),
            start: id_label(d, "start_state").1,
            goal: id_label(d, "goal_state").1,
        })
        .collect())
}

/// Lifecycle node names known to the graph (set semantics, like the Python
/// verbs' `{n.full_name for n in node_names}`).
fn known(ctx: &Ctx, s: &StrategyArgs, include_hidden: bool) -> Result<Vec<String>> {
    let g = ctx.graph(&s.graph_opts())?;
    let mut v = lifecycle_nodes(&g, include_hidden);
    v.dedup();
    Ok(v)
}

fn list(ctx: &Ctx, a: ListArgs) -> Result<i32> {
    let node = absolute(&a.node_name);
    if !known(ctx, &a.s, a.include_hidden_nodes)?.contains(&node) {
        bail!("Node not found");
    }
    let service = if a.all { "get_transition_graph" } else { "get_available_transitions" };
    let ts = match transitions(ctx, &node, service, a.timeout) {
        Ok(t) => t,
        Err(e) if e.is::<TimedOut>() => return Err(e),
        Err(e) => bail!("Exception while calling service of node '{}': {e}", a.node_name),
    };
    let mut out = String::new();
    for t in ts {
        out.push_str(&format!("- {} [{}]\n\tStart: {}\n\tGoal: {}\n", t.transition.1, t.transition.0, t.start, t.goal));
    }
    crate::ctx::print(&out);
    Ok(0)
}

fn get(ctx: &Ctx, a: GetArgs) -> Result<i32> {
    let nodes = known(ctx, &a.s, a.include_hidden_nodes)?;
    // get_absolute_node_name('') is None, so an empty name means "all nodes".
    let named = a.node_name.as_deref().filter(|n| !n.is_empty());
    let query = match named {
        Some(n) => {
            let node = absolute(n);
            if !nodes.contains(&node) {
                bail!("Node not found");
            }
            vec![node]
        }
        None => nodes,
    };
    for node in query {
        match call(ctx, &node, "get_state", "GetState", "{}", a.timeout) {
            Ok(resp) => {
                let (id, label) = id_label(&resp, "current_state");
                let prefix = if named.is_some() { String::new() } else { format!("{node}: ") };
                println(&format!("{prefix}{label} [{id}]"));
            }
            Err(e) if e.is::<TimedOut>() => return Err(e),
            Err(e) => {
                eprintln!("Exception while calling service of node '{node}': {e}");
                if named.is_some() {
                    return Ok(1);
                }
            }
        }
    }
    Ok(0)
}

fn set(ctx: &Ctx, a: SetArgs) -> Result<i32> {
    let node = absolute(&a.node_name);
    if !known(ctx, &a.s, a.include_hidden_nodes)?.contains(&node) {
        bail!("Node not found");
    }
    let ts = match transitions(ctx, &node, "get_available_transitions", a.timeout) {
        Ok(t) => t,
        Err(e) if e.is::<TimedOut>() => return Err(e),
        Err(e) => bail!("Exception while calling service of node '{}': {e}", a.node_name),
    };
    // By label first, then by id (compared as text, like `str(id)`).
    let Some(t) = ts
        .iter()
        .find(|t| t.transition.1 == a.transition)
        .or_else(|| ts.iter().find(|t| t.transition.0.to_string() == a.transition))
    else {
        let avail: String = ts.iter().map(|t| format!("\n- {} [{}]", t.transition.1, t.transition.0)).collect();
        bail!("Unknown transition requested, available ones are:{avail}");
    };
    let (id, label) = &t.transition;
    let req = format!("{{transition: {{id: {id}, label: '{}'}}}}", label.replace('\'', "''"));
    match call(ctx, &node, "change_state", "ChangeState", &req, a.timeout) {
        Ok(resp) if resp.get("success") == Some(&Value::Bool(true)) => println("Transitioning successful"),
        Ok(_) => eprintln!("Transitioning failed"),
        Err(e) if e.is::<TimedOut>() => return Err(e),
        Err(e) => eprintln!("Exception while calling service of node '{}': {e}", a.node_name),
    }
    Ok(0)
}
