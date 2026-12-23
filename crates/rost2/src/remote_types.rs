//! Message definitions from the nodes that use them.
//!
//! Without the interface package installed (or without any ROS install), the
//! definition of a topic's type comes from a publisher: every rclcpp and rclpy
//! node since Jazzy serves `~/get_type_description`, whose reply holds the
//! original `.msg` files of the type and of everything it contains. The
//! result must hash to the type hash the publisher advertises (REP-2011),
//! so a wrong or altered definition is refused instead of decoding garbage.

use crate::cmd::service::call_once;
use crate::ctx::{Ctx, GraphOpts};
use anyhow::{Result, anyhow, bail};
use rost2_core::idl::{InterfaceKind, InterfaceName, RegistryError, Schema, type_hash};
use rost2_core::input::{InputOptions, message_from_yaml_str};
use rost2_core::value::{Array, Value};
use rost2_dds::graph::Kind;
use rost2_dds::timing;
use std::collections::BTreeMap;
use std::sync::Arc;

const SERVICE_TYPE: &str = "type_description_interfaces/srv/GetTypeDescription";

/// The schema of `ty` as installed here, else as `topic`'s publishers define it.
pub fn schema_for_topic(ctx: &Ctx, opts: &GraphOpts, topic: &str, ty: &str) -> Result<Arc<Schema>> {
    let missing = match ctx.registry().resolve(ty) {
        Ok(s) => return Ok(s),
        Err(e @ (RegistryError::NotFound(_) | RegistryError::IdlOnly(_))) => e,
        Err(e) => return Err(anyhow!("{e}")),
    };
    let name = InterfaceName::parse(ty).ok_or_else(|| anyhow!("{missing}"))?.full();
    let graph = ctx.graph(opts)?;
    // one entry per node: a node may publish the topic more than once
    let publishers: BTreeMap<String, String> = graph
        .topic_endpoints(topic, Kind::Writer)
        .iter()
        .filter_map(|e| Some((graph.node_of(&e.gid)?.fqn(), e.type_hash.clone()?)))
        .collect();
    let mut reasons = vec![];
    for (node, hash) in &publishers {
        match ask(ctx, node, &name, hash) {
            Ok(s) => return Ok(s),
            Err(e) => reasons.push(format!("{node}: {e}")),
        }
    }
    if reasons.is_empty() {
        bail!("{missing}");
    }
    bail!("{missing}\nIts publishers did not provide the definition either:\n  {}", reasons.join("\n  "))
}

fn ask(ctx: &Ctx, node: &str, ty: &str, hash: &str) -> Result<Arc<Schema>> {
    let request = ctx.registry().resolve(&format!("{SERVICE_TYPE}_Request"))?;
    let request = message_from_yaml_str(
        &request,
        &format!("{{type_name: '{ty}', type_hash: '{hash}', include_type_sources: true}}"),
        &InputOptions::default(),
    )?;
    let reply = call_once(ctx, &format!("{node}/get_type_description"), SERVICE_TYPE, &request, Some(timing::PARAM_SERVICE_WAIT), || {})?;
    let text = |s: &rost2_core::Struct, f: &str| s.get(f).and_then(Value::as_str).unwrap_or_default().to_string();
    if !matches!(reply.get("successful"), Some(Value::Bool(true))) {
        bail!("{}", text(&reply, "failure_reason"));
    }
    let Some(Value::Array(Array::Struct(sources))) = reply.get("type_sources") else { bail!("no type sources in the reply") };
    let mut definitions = vec![];
    for s in sources {
        // srv and action parts come as "implicit" sources without text; the
        // registry derives them from the .srv or .action file.
        let Some(kind) = InterfaceKind::parse(&text(s, "encoding")) else { continue };
        let name = InterfaceName::parse(&text(s, "type_name")).filter(|n| n.kind == kind);
        let name = name.ok_or_else(|| anyhow!("unexpected type source '{}'", text(s, "type_name")))?;
        definitions.push((name, text(s, "raw_file_contents")));
    }
    let schema = ctx.registry().resolve_with(ty, definitions, |schema| type_hash::schema_type_hash(schema) == hash)?;
    schema.ok_or_else(|| anyhow!("the definition does not match the advertised type hash {hash}"))
}
