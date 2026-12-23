//! `ros2 service info` (`ros2service.verb.info`).

use crate::StrategyArgs;
use crate::ctx::{Ctx, println};
use anyhow::{Result, bail};
use clap::Args;
use rost2_dds::graph::{Endpoint, Graph, Kind, gid_str};
use rost2_dds::names;
use rost2_dds::qos;

#[derive(Args)]
pub struct InfoArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Consider hidden services as well (a `ros2 service` option in ros2cli;
    /// `--include-hidden-services` before the verb is moved here, see [`normalize_args`])
    #[arg(long, hide = true)]
    include_hidden_services: bool,
    /// Prints detailed information like the node name, type hash, GUIDs and QoS profiles
    #[arg(short = 'v', long)]
    verbose: bool,
    /// Name of the ROS service to get info (e.g. '/add_two_ints')
    service_name: String,
}

pub fn info(ctx: &Ctx, a: InfoArgs) -> Result<i32> {
    let g = ctx.graph(&a.s.graph_opts())?;
    // ros2cli compares the name as typed, without expanding it.
    let Some(types) = g.services(a.include_hidden_services).remove(&a.service_name) else {
        bail!("Unknown service '{}'", a.service_name);
    };
    let types: Vec<String> = types.into_iter().collect();
    let type_str = match types.as_slice() {
        [one] => one.clone(),
        many => format!("[{}]", many.iter().map(|t| format!("'{t}'")).collect::<Vec<_>>().join(", ")),
    };
    // rmw counts clients/servers from the request topic's writers/readers.
    let rq = names::service_request_dds(&a.service_name);
    let count = |k: Kind| g.endpoints.iter().filter(|e| e.dds_topic == rq && e.kind == k).count();
    println(&format!("Type: {type_str}"));
    let single = ctx.rmw != crate::backend::Rmw::Dds; // one Zenoh entity per client/server
    println(&format!("Clients count: {}", count(Kind::Writer)));
    if a.verbose {
        crate::ctx::print(&details(&g, &a.service_name, Kind::Writer, single));
    }
    println(&format!("Services count: {}", count(Kind::Reader)));
    if a.verbose {
        crate::ctx::print(&details(&g, &a.service_name, Kind::Reader, single));
    }
    Ok(0)
}

fn qos_lines(q: &qos::Qos, indent: &str) -> String {
    [
        format!("Reliability: {}", qos::rel_name(q.reliability)),
        format!("History (Depth): {} ({})", qos::hist_name(q.history), q.depth),
        format!("Durability: {}", qos::dur_name(q.durability)),
        format!("Lifespan: {}", qos::nanos_str(q.lifespan)),
        format!("Deadline: {}", qos::nanos_str(q.deadline)),
        format!("Liveliness: {}", qos::live_name(q.liveliness)),
        format!("Liveliness lease duration: {}", qos::nanos_str(q.lease)),
    ]
    .iter()
    .map(|l| format!("{indent}{l}\n"))
    .collect()
}

/// rclpy `ServiceEndpointInfo.__str__` of every client (`Kind::Writer` of the
/// request topic) or server of `service`.
fn details(g: &Graph, service: &str, request_side: Kind, single: bool) -> String {
    let (rq, rr) = (names::service_request_dds(service), names::service_reply_dds(service));
    let on = |topic: &str, writes: bool| -> Vec<&Endpoint> { g.endpoints.iter().filter(|e| e.dds_topic == topic && (e.kind == Kind::Writer) == writes).collect() };
    let is_client = request_side == Kind::Writer;
    let mut replies = on(&rr, !is_client);
    let mut out = String::new();
    for request in on(&rq, is_client) {
        let node = g.node_of(&request.gid).map(|n| (n.name.clone(), n.namespace.clone()));
        // the other half: an endpoint of the same node, in creation order
        let reply = replies.iter().position(|r| g.node_of(&r.gid).map(|n| (n.name.clone(), n.namespace.clone())) == node).map(|i| replies.remove(i));
        let bare = || "_CREATED_BY_BARE_DDS_APP_".to_string();
        let (name, namespace) = node.unwrap_or_else(|| (bare(), bare()));
        let ty = rost2_core::idl::dds_to_ros_type(&request.dds_type);
        let ty = ty.strip_suffix("_Request").unwrap_or(&ty);
        out.push_str(&format!(
            "Node name: {name}\nNode namespace: {namespace}\nService type: {ty}\nService type hash: {}\nEndpoint type: {}\n",
            request.type_hash.clone().or_else(|| reply.and_then(|r| r.type_hash.clone())).unwrap_or_else(|| "INVALID".into()),
            if is_client { "CLIENT" } else { "SERVER" }
        ));
        let (first, second) = if is_client { ("Request Writer", "Response Reader") } else { ("Request Reader", "Response Writer") };
        match reply.filter(|_| !single) {
            Some(reply) => out.push_str(&format!(
                "Endpoint count: 2\nGIDs:\n - {first} : {}\n - {second} : {}\nQoS profiles:\n - {first} :\n{} - {second} :\n{}\n",
                gid_str(&request.gid),
                gid_str(&reply.gid),
                qos_lines(&request.qos, "      "),
                qos_lines(&reply.qos, "      ")
            )),
            None => out.push_str(&format!("Endpoint count: 1\nGID: {}\nQoS profile:\n{}\n", gid_str(&request.gid), qos_lines(&request.qos, "  "))),
        }
    }
    out
}

/// `ros2 service --include-hidden-services <verb> ...`: ros2cli takes the
/// flag on the `service` command; rost2's verbs take it themselves, so move
/// it behind the verb for the verbs that accept it.
pub fn normalize_args(mut args: Vec<String>) -> Vec<String> {
    const FLAG: &str = "--include-hidden-services";
    if args.get(1).map(String::as_str) != Some("service") {
        return args;
    }
    let flag_at = args.iter().skip(2).position(|a| !a.starts_with('-') || a == FLAG).map(|i| i + 2);
    if let Some(i) = flag_at
        && args[i] == FLAG
        && let Some(verb) = args.get(i + 1)
        && ["list", "type", "find", "info"].contains(&verb.as_str())
    {
        let f = args.remove(i);
        args.insert(i + 1, f);
    }
    args
}

#[cfg(test)]
mod tests {
    use super::normalize_args;

    fn v(s: &str) -> Vec<String> {
        s.split(' ').map(String::from).collect()
    }

    #[test]
    fn moves_command_level_flag_behind_verb() {
        assert_eq!(normalize_args(v("ros2 service --include-hidden-services info /x")), v("ros2 service info --include-hidden-services /x"));
        assert_eq!(normalize_args(v("ros2 service info /x")), v("ros2 service info /x"));
        assert_eq!(normalize_args(v("ros2 topic --include-hidden-services list")), v("ros2 topic --include-hidden-services list"));
    }
}
