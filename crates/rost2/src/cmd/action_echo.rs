//! `ros2 action echo`: goal/cancel/result service introspection events,
//! feedback and status of one action.

use crate::StrategyArgs;
use crate::backend::Subscription;
use crate::cmd::topic::QosFlags;
use crate::ctx::{Ctx, println};
use crate::defaults;
use anyhow::{Result, anyhow, bail};
use clap::Args;
use rost2_core::cdr;
use rost2_core::format::{self, Options, yaml};
use rost2_core::idl::{InterfaceKind, InterfaceName, Schema};
use rost2_dds::names;
use rost2_dds::qos::{self, Qos};
use rost2_dds::timing;
use std::sync::Arc;

#[derive(Args)]
pub struct EchoArgs {
    #[command(flatten)]
    q: QosFlags,
    /// Action interfaces to output, separated by "|"
    #[arg(long, short = 'i', allow_hyphen_values = true)]
    interfaces: Option<String>,
    /// Output all recursive fields separated by commas
    #[arg(long)]
    csv: bool,
    /// Output all elements for arrays, bytes, and strings
    #[arg(long, short = 'f')]
    full_length: bool,
    /// The length to truncate arrays, bytes, and string to
    #[arg(long, short = 'l', default_value_t = defaults::ECHO_TRUNCATE_LENGTH)]
    truncate_length: usize,
    /// Don't print array fields of messages
    #[arg(long)]
    no_arr: bool,
    /// Don't print string fields of messages
    #[arg(long)]
    no_str: bool,
    /// Print collections in flow style
    #[arg(long)]
    flow_style: bool,
    /// Name of the ROS action to echo (e.g. '/fibonacci')
    action_name: String,
    /// Type of the ROS action (e.g. 'example_interfaces/action/Fibonacci')
    action_type: Option<String>,
}

/// ros2action `ActionInterfaces`, in subscription order.
const INTERFACES: [&str; 5] = ["GOAL_SERVICE", "CANCEL_SERVICE", "RESULT_SERVICE", "FEEDBACK_TOPIC", "STATUS_TOPIC"];

/// The `--interfaces` list, or the first name that is not an interface.
fn selected(list: &str) -> std::result::Result<Vec<&'static str>, String> {
    let mut out = vec![];
    for name in list.split('|').map(str::trim) {
        match INTERFACES.iter().find(|i| **i == name.to_uppercase()) {
            Some(i) => out.push(*i),
            None => return Err(name.to_string()),
        }
    }
    Ok(out)
}

struct Source {
    interface: &'static str,
    schema: Arc<Schema>,
    sub: Subscription,
}

/// `ros2action.api.get_action_class`: the name is matched as typed.
fn action_type(ctx: &Ctx, name: &str) -> Result<String> {
    let g = ctx.graph(&StrategyArgs::default().graph_opts())?;
    let Some(types) = g.actions().remove(name) else { bail!("Cannot find type for '{name}'") };
    let mut types = types.into_iter();
    match (types.next(), types.next()) {
        (None, _) => bail!("No types associated with '{name}'"),
        (Some(_), Some(_)) => bail!("More than one type associated with action '{name}'"),
        (Some(t), None) => Ok(t),
    }
}

pub fn echo(ctx: &Ctx, a: EchoArgs) -> Result<i32> {
    let wanted = match a.interfaces.as_deref() {
        None => INTERFACES.to_vec(),
        Some("") => bail!("Input action interface name is empty."),
        Some(list) => selected(list).map_err(|name| anyhow!("\"{name}\" is incorrect interface name."))?,
    };
    let ty = match &a.action_type {
        Some(t) => t.clone(),
        None => action_type(ctx, &a.action_name)?,
    };
    let invalid = || match &a.action_type {
        Some(t) => anyhow!("The service type '{t}' is invalid"), // sic
        None => anyhow!("The action type '{ty}' is invalid"),
    };
    let base = InterfaceName::parse(&ty).filter(|n| n.kind == InterfaceKind::Action).ok_or_else(invalid)?.full();
    let info_schema = ctx.registry().resolve("service_msgs/msg/ServiceEventInfo")?;
    let action = names::expand(&a.action_name);
    let events = qos::qos_from_args(&a.q.args(), "services_default");
    let status = Qos::preset("action_status_default").expect("built-in QoS preset");
    let mut sources = vec![];
    for interface in INTERFACES.into_iter().filter(|i| wanted.contains(i)) {
        let (topic, msg, q) = match interface {
            "GOAL_SERVICE" => ("send_goal/_service_event", format!("{base}_SendGoal_Event"), &events),
            "CANCEL_SERVICE" => ("cancel_goal/_service_event", "action_msgs/srv/CancelGoal_Event".to_string(), &events),
            "RESULT_SERVICE" => ("get_result/_service_event", format!("{base}_GetResult_Event"), &events),
            "FEEDBACK_TOPIC" => ("feedback", format!("{base}_FeedbackMessage"), &Qos::default()),
            _ => ("status", "action_msgs/msg/GoalStatusArray".to_string(), &status),
        };
        let schema = ctx.registry().resolve(&msg).map_err(|_| invalid())?;
        let sub = ctx.subscribe(&format!("{action}/_action/{topic}"), &schema.full_name, q)?;
        sources.push(Source { interface, schema, sub });
    }
    let opts = Options {
        truncate_length: if a.full_length { None } else { Some(a.truncate_length) },
        no_arr: a.no_arr,
        no_str: a.no_str,
    };
    loop {
        for s in &mut sources {
            while let Some(sample) = s.sub.try_next() {
                let Ok(msg) = cdr::decode(&s.schema, &sample.data) else { continue };
                let body = if a.csv {
                    format::to_csv(&msg, &opts)
                } else {
                    let mut node = format::struct_node(&msg, &opts);
                    crate::cmd::service_echo::name_event_type(&mut node, &info_schema);
                    format!("{}---", yaml::dump_message(&node, a.flow_style))
                };
                println(&format!("interface: {}\n{body}", s.interface));
            }
        }
        std::thread::sleep(timing::ECHO_POLL);
    }
}

#[cfg(test)]
mod tests {
    use super::selected;

    #[test]
    fn interface_list() {
        assert_eq!(selected("goal_service | STATUS_TOPIC"), Ok(vec!["GOAL_SERVICE", "STATUS_TOPIC"]));
        assert_eq!(selected("GOAL_SERVICE|nope"), Err("nope".into()));
        assert_eq!(selected("GOAL_SERVICE|"), Err(String::new()));
    }
}
