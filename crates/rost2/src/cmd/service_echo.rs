//! `ros2 service echo`: print service introspection events
//! (`<service>/_service_event`, type `<srv>_Event`).

use crate::StrategyArgs;
use crate::cmd::topic::QosFlags;
use crate::ctx::{Ctx, print, println};
use crate::defaults;
use anyhow::{Result, anyhow, bail};
use clap::Args;
use rost2_core::cdr;
use rost2_core::format::{self, Options, yaml};
use rost2_dds::graph::Kind;
use rost2_dds::names;
use rost2_dds::qos;
use rost2_dds::timing;

#[derive(Args)]
pub struct EchoArgs {
    #[command(flatten)]
    s: StrategyArgs,
    #[command(flatten)]
    q: QosFlags,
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
    /// Name of the ROS service to echo (e.g. '/add_two_ints')
    service_name: String,
    /// Type of the ROS service (e.g. 'example_interfaces/srv/AddTwoInts')
    service_type: Option<String>,
}

/// ros2cli shows an introspection event's type by its constant name.
pub fn name_event_type(node: &mut yaml::Node, info_schema: &rost2_core::idl::Schema) {
    if let yaml::Node::Map(top) = node
        && let Some((_, yaml::Node::Map(info))) = top.iter_mut().find(|(k, _)| k == "info")
        && let Some((_, v)) = info.iter_mut().find(|(k, _)| k == "event_type")
        && let yaml::Node::Int(n) = v
        && let Some(name) = info_schema.constant_name("", *n)
    {
        *v = yaml::Node::Str(name.to_string());
    }
}

pub fn echo(ctx: &Ctx, a: EchoArgs) -> Result<i32> {
    let service = names::expand(&a.service_name);
    let g = ctx.graph(&a.s.graph_opts())?;
    let srv_type = match &a.service_type {
        Some(t) => t.clone(),
        // ros2service.api.get_service_class: the name is matched as typed
        // (not expanded) against the graph's fully qualified service names.
        None => {
            let name = &a.service_name;
            let types = g.services(true).get(name).cloned().ok_or_else(|| anyhow!("Cannot find type for '{name}'"))?;
            let mut types = types.into_iter();
            match (types.next(), types.next()) {
                (None, _) => bail!("No types associated with '{name}'"),
                (Some(_), Some(_)) => bail!("More than one type associated with service '{name}'"),
                (Some(t), None) => t,
            }
        }
    };
    let schema = ctx
        .registry()
        .resolve(&format!("{srv_type}_Event"))
        .map_err(|_| anyhow!("The service type '{srv_type}' is invalid"))?;
    let info_schema = ctx.registry().resolve("service_msgs/msg/ServiceEventInfo")?;
    let event_topic = format!("{service}/_service_event");
    let q = qos::qos_from_args(&a.q.args(), "services_default");
    let mut sub = ctx.subscribe(&event_topic, &schema.full_name, &q)?;
    if g.topic_endpoints(&event_topic, Kind::Writer).is_empty() {
        println(&format!("No publishers on topic '{event_topic}'; is service introspection on the client or server enabled?"));
    }
    let opts = Options {
        truncate_length: if a.full_length { None } else { Some(a.truncate_length) },
        no_arr: a.no_arr,
        no_str: a.no_str,
    };
    loop {
        while let Some(sample) = sub.try_next() {
            let Ok(msg) = cdr::decode(&schema, &sample.data) else { continue };
            if a.csv {
                println(&format::to_csv(&msg, &opts));
                continue;
            }
            let mut node = format::struct_node(&msg, &opts);
            name_event_type(&mut node, &info_schema);
            print(&format!("{}---\n", yaml::dump_message(&node, a.flow_style)));
        }
        std::thread::sleep(timing::ECHO_POLL);
    }
}
