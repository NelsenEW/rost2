//! launch_ros: Node command lines, namespaces, composable node requests,
//! and the ROS client interface the executor uses for services/topics.

use crate::action::{ComposableNode, Exec, NodeSpec, Typed};
use crate::context::{GlobalParam, LaunchContext, LcVal};
use crate::params::{Evaluated, ParamEntry};
use crate::subst::{Subs, Subst, perform, text};
use crate::val::Val;
use crate::{Result, fail};

pub const UNSPECIFIED_NODE_NAME: &str = "<node_name_unspecified>";
pub const UNSPECIFIED_NODE_NAMESPACE: &str = "<node_namespace_unspecified>";

pub struct NodeArgs {
    pub package: Option<Subs>,
    pub executable: Subs,
    pub name: Option<Subs>,
    pub namespace: Option<Subs>,
    pub parameters: Vec<ParamEntry>,
    pub remappings: Vec<(Subs, Subs)>,
    pub ros_arguments: Option<Vec<Subs>>,
    pub arguments: Option<Vec<Subs>>,
    pub lifecycle_autostart: Option<Typed>,
    pub composable: Option<Vec<ComposableNode>>,
}

/// `Node.__init__`: the base command (`--ros-args` and the node name local).
pub fn make_node(x: &mut Exec, a: NodeArgs) {
    let mut cmd: Vec<Subs> = vec![];
    match &a.package {
        Some(p) => cmd.push(vec![Subst::ExecInPkg { exec: a.executable.clone(), pkg: p.clone() }]),
        None => cmd.push(a.executable.clone()),
    }
    if let Some(args) = &a.arguments {
        cmd.extend(args.iter().cloned());
    }
    if let Some(ra) = &a.ros_arguments {
        cmd.push(text("--ros-args"));
        cmd.extend(ra.iter().cloned());
    }
    cmd.push(text("--ros-args"));
    if a.name.is_some() {
        cmd.push(text("-r"));
        cmd.push(vec![Subst::Local { expr: "ros_specific_arguments['name']".into(), description: Some("node name".into()) }]);
    }
    *x.cmd.borrow_mut() = cmd;
    x.node = Some(NodeSpec {
        package: a.package,
        executable: a.executable,
        name: a.name,
        namespace: a.namespace,
        parameters: a.parameters,
        remappings: a.remappings,
        ros_arguments: a.ros_arguments,
        arguments: a.arguments,
        lifecycle_autostart: a.lifecycle_autostart,
        composable: a.composable,
        final_node_name: Default::default(),
        expanded_namespace: Default::default(),
    });
}

pub fn is_namespace_absolute(ns: &str) -> bool {
    ns.starts_with('/')
}

/// `prefix_namespace(base_ns, ns)`.
pub fn prefix_namespace(base: Option<&str>, ns: Option<&str>) -> Option<String> {
    if base.is_none() && ns.is_none() {
        return None;
    }
    let combined = match (base, ns) {
        (b, None) => b.unwrap().to_string(),
        (b, Some(n)) if b.is_none_or(str::is_empty) || is_namespace_absolute(n) => n.to_string(),
        (Some(b), Some(n)) => {
            let b = if b == "/" { "" } else { b };
            format!("{b}/{n}")
        }
        (None, Some(n)) => n.to_string(),
    };
    Some(if combined == "/" { combined } else { combined.trim_end_matches('/').to_string() })
}

pub fn make_namespace_absolute(ns: Option<String>) -> Option<String> {
    ns.map(|n| if is_namespace_absolute(&n) { n } else { format!("/{n}") })
}

/// `rclpy.validate_node_name`.
pub fn validate_node_name(name: &str) -> Result<()> {
    let err = |msg: &str, idx: usize| -> Result<()> {
        fail!("Invalid node name: {}:\n  '{}'\n   {}^", msg, name, " ".repeat(idx))
    };
    if name.is_empty() {
        return err("node name must not be empty", 0);
    }
    if let Some((i, _)) = name.char_indices().find(|(_, c)| !(c.is_ascii_alphanumeric() || *c == '_')) {
        return err("node name must not contain characters other than alphanumerics or '_'", i);
    }
    if name.as_bytes()[0].is_ascii_digit() {
        return err("node name must not start with a number", 0);
    }
    if name.len() > 255 {
        return err("node name should not exceed '255'", 254);
    }
    Ok(())
}

/// `rclpy.validate_namespace`.
pub fn validate_namespace(ns: &str) -> Result<()> {
    let err = |msg: &str, idx: usize| -> Result<()> {
        fail!("Invalid namespace: {}:\n  '{}'\n   {}^", msg, ns, " ".repeat(idx))
    };
    if ns.is_empty() {
        return err("namespace must not be empty", 0);
    }
    if !ns.starts_with('/') {
        return err("namespace must be absolute, it must lead with a '/'", 0);
    }
    if ns.len() > 1 && ns.ends_with('/') {
        return err("namespace must not end with a '/', unless only a '/'", ns.len() - 1);
    }
    if let Some((i, _)) = ns.char_indices().find(|(_, c)| !(c.is_ascii_alphanumeric() || *c == '_' || *c == '/')) {
        return err("namespace must not contain characters other than alphanumerics, '_', or '/'", i);
    }
    if let Some(i) = ns.find("//") {
        return err("namespace must not contain repeated '/'", i + 1);
    }
    for (i, tok) in ns.split('/').enumerate() {
        if tok.as_bytes().first().is_some_and(|c| c.is_ascii_digit()) {
            let idx: usize = ns.split('/').take(i).map(|t| t.len() + 1).sum();
            return err("namespace must not have a token that starts with a number", idx);
        }
    }
    Ok(())
}

/// Result of `Node._perform_substitutions` + `Node.execute` preparation.
pub struct NodeExpansion {
    pub cmd_extension: Vec<String>,
    pub ros_specific: Vec<(String, String)>,
    pub final_node_name: String,
}

pub fn is_fully_specified(name: &str) -> bool {
    !name.contains(UNSPECIFIED_NODE_NAME) && !name.contains(UNSPECIFIED_NODE_NAMESPACE)
}

/// `Node._perform_substitutions` (returns the arguments appended to `cmd`).
pub fn expand_node(ctx: &mut LaunchContext, n: &NodeSpec) -> Result<NodeExpansion> {
    let mut ext: Vec<String> = vec![];
    let describe = || {
        let opt = |s: &Option<Subs>| match s {
            Some(s) => format!("[{}]", s.iter().map(|x| x.py_repr()).collect::<Vec<_>>().join(", ")),
            None => "None".into(),
        };
        format!(
            "package={}, executable={}, name={}, namespace={}",
            opt(&n.package),
            opt(&Some(n.executable.clone())),
            opt(&n.name),
            opt(&n.namespace)
        )
    };
    let wrap = |r: Result<()>| -> Result<()> {
        if r.is_err() {
            crate::logging::logger("launch_ros.actions.node")
                .error(&format!("Error while expanding or validating node name or namespace for '{}':", describe()));
        }
        r
    };
    let mut expanded_name = UNSPECIFIED_NODE_NAME.to_string();
    if let Some(name) = &n.name {
        let r = perform(ctx, name);
        let r = r.and_then(|v| {
            validate_node_name(&v)?;
            Ok(v)
        });
        match r {
            Ok(v) => expanded_name = v,
            Err(e) => {
                wrap(Err(e.clone()))?;
            }
        }
    }
    let mut expanded_ns_arg: Option<String> = None;
    if let Some(ns) = &n.namespace {
        match perform(ctx, ns) {
            Ok(v) => expanded_ns_arg = Some(v),
            Err(e) => wrap(Err(e))?,
        }
    }
    let base_ns = ctx.lc_str("ros_namespace");
    let expanded_ns = make_namespace_absolute(prefix_namespace(base_ns.as_deref(), expanded_ns_arg.as_deref()));
    let mut node_ns = UNSPECIFIED_NODE_NAMESPACE.to_string();
    if let Some(ns) = &expanded_ns {
        node_ns = ns.clone();
        ext.push("-r".into());
        ext.push(format!("__ns:={ns}"));
        wrap(validate_namespace(ns))?;
    }
    let final_name = prefix_namespace(Some(&node_ns), Some(&expanded_name)).unwrap_or_default();
    *n.final_node_name.borrow_mut() = Some(final_name.clone());
    *n.expanded_namespace.borrow_mut() = Some(node_ns.clone());
    // global parameters
    if let Some(LcVal::Params(gp)) = ctx.lc_get("global_params").cloned() {
        for p in gp.borrow().iter() {
            match p {
                GlobalParam::Value(k, v) => {
                    ext.push("-p".into());
                    ext.push(format!("{k}:={}", v.py_str()));
                }
                GlobalParam::File(f) => {
                    let abs = abspath(f);
                    if !std::path::Path::new(&abs).is_file() {
                        fail!("AssertionError");
                    }
                    ext.push("--params-file".into());
                    ext.push(abs);
                }
            }
        }
    }
    let fully = is_fully_specified(&final_name);
    for ev in crate::params::evaluate(ctx, &n.parameters)? {
        let (arg, is_file) = match ev {
            Evaluated::Dict(d) => (crate::params::params_file_from_dict(if fully { Some(&final_name) } else { None }, &d)?, true),
            Evaluated::File(f) => (f, true),
            Evaluated::Rule(k, v) => (format!("{k}:={}", crate::val::yaml_dump(&v)), false),
        };
        if is_file && !std::path::Path::new(&arg).is_file() {
            crate::logging::logger("launch_ros.actions.node").warning(&format!("Parameter file path is not a file: {arg}"));
            continue;
        }
        ext.push(if is_file { "--params-file" } else { "-p" }.into());
        ext.push(arg);
    }
    // remappings
    let mut remaps: Vec<(String, String)> = vec![];
    if let Some(LcVal::Remaps(r)) = ctx.lc_get("ros_remaps").cloned() {
        remaps.extend(r.borrow().iter().cloned());
    }
    for (s, d) in &n.remappings {
        let s = perform(ctx, s)?;
        let d = perform(ctx, d)?;
        remaps.push((s, d));
    }
    for (s, d) in remaps {
        ext.push("-r".into());
        ext.push(format!("{s}:={d}"));
    }
    let mut ros_specific = vec![];
    if n.name.is_some() {
        ros_specific.push(("name".to_string(), format!("__node:={expanded_name}")));
    }
    if !node_ns.is_empty() {
        ros_specific.push(("ns".to_string(), format!("__ns:={node_ns}")));
    }
    Ok(NodeExpansion { cmd_extension: ext, ros_specific, final_node_name: final_name })
}

pub fn abspath(p: &str) -> String {
    let path = std::path::Path::new(p);
    let full = if path.is_absolute() {
        path.to_path_buf()
    } else {
        std::env::current_dir().unwrap_or_default().join(path)
    };
    // normpath
    let mut parts: Vec<&str> = vec![];
    let s = full.to_string_lossy().to_string();
    for c in s.split('/') {
        match c {
            "" | "." => {}
            ".." => {
                parts.pop();
            }
            o => parts.push(o),
        }
    }
    format!("/{}", parts.join("/"))
}

// ---- composition -------------------------------------------------------------

/// A `composition_interfaces/srv/LoadNode` request.
#[derive(Clone, Debug, Default)]
pub struct LoadNodeRequest {
    pub package_name: String,
    pub plugin_name: String,
    pub node_name: String,
    pub node_namespace: String,
    pub log_level: u8,
    pub remap_rules: Vec<String>,
    pub parameters: Vec<(String, Val)>,
    pub extra_arguments: Vec<(String, Val)>,
}

#[derive(Clone, Debug, Default)]
pub struct LoadNodeResponse {
    pub success: bool,
    pub error_message: String,
    pub full_node_name: String,
    pub unique_id: u64,
}

/// `__normalize_parameters_dict`: `/ns: {node: {ros__parameters: ...}}` as `ns/node`.
fn node_sections(d: &[(Val, Val)], keys: &mut Vec<String>, out: &mut Vec<(String, Val)>) {
    for (k, v) in d {
        let key = k.py_str();
        if key == "ros__parameters" {
            let name = keys.join("/");
            out.retain(|(k, _)| *k != name);
            out.push((name, v.clone()));
            return;
        }
        if let Val::Dict(inner) = v {
            keys.push(key.trim_start_matches('/').to_string());
            node_sections(inner, keys, out);
            keys.pop();
        }
    }
}

/// `is_node_name_matched`: `/*` is one name, `/**` any number of them.
fn is_node_name_matched(pattern: &str, full: &str) -> bool {
    let re = format!("/{}", regex::escape(pattern)).replace(r"/\*", r"(/\w+)").replace(r"\*", "*");
    regex::Regex::new(&format!("^(?:{re})$")).is_ok_and(|r| r.is_match(&format!("/{full}")))
}

/// `to_parameters_list`: flatten evaluated parameter sets for a node.
fn to_parameters_list(node_name: &str, namespace: Option<&str>, evaluated: Vec<Evaluated>) -> Result<Vec<(String, Val)>> {
    let mut out: Vec<(String, Val)> = vec![];
    let push = |out: &mut Vec<(String, Val)>, k: String, v: Val| out.push((k, v));
    for e in evaluated {
        match e {
            Evaluated::Dict(d) => {
                for (k, v) in d {
                    push(&mut out, k, v);
                }
            }
            Evaluated::Rule(k, v) => push(&mut out, k, v),
            Evaluated::File(f) => {
                let text = std::fs::read_to_string(&f).map_err(|e| crate::LaunchError::msg(format!("{f}: {e}")))?;
                let y = crate::val::yaml_load(&text).map_err(crate::LaunchError::msg)?;
                let Val::Dict(top) = y else { continue };
                let mut nodes = vec![];
                node_sections(&top, &mut vec![], &mut nodes);
                if nodes.is_empty() {
                    flatten("", Val::Dict(top), &mut out); // plain names and values
                    continue;
                }
                let name = node_name.trim_start_matches('/');
                let full = match namespace.map(|n| n.trim_matches('/')) {
                    Some(ns) if !ns.is_empty() => format!("{ns}/{name}"),
                    _ => name.to_string(),
                };
                // wildcards and the name itself in file order, then the name once more: it wins
                let exact = nodes.iter().filter(|(k, _)| *k == full);
                for (_, params) in nodes.iter().filter(|(k, _)| is_node_name_matched(k, &full)).chain(exact) {
                    flatten("", params.clone(), &mut out);
                }
            }
        }
    }
    Ok(out)
}

fn flatten(prefix: &str, v: Val, out: &mut Vec<(String, Val)>) {
    match v {
        Val::Dict(d) => {
            for (k, v) in d {
                let key = if prefix.is_empty() { k.py_str() } else { format!("{prefix}.{}", k.py_str()) };
                flatten(&key, v, out);
            }
        }
        v => out.push((prefix.to_string(), v)),
    }
}

/// `get_composable_node_load_request`.
pub fn load_request(ctx: &mut LaunchContext, n: &ComposableNode) -> Result<Option<LoadNodeRequest>> {
    if let Some(c) = &n.condition
        && !c.evaluate(ctx)?
    {
        return Ok(None);
    }
    let mut req = LoadNodeRequest { package_name: perform(ctx, &n.package)?, plugin_name: perform(ctx, &n.plugin)?, ..Default::default() };
    if let Some(name) = &n.name {
        req.node_name = perform(ctx, name)?;
    }
    let expanded_ns = match &n.namespace {
        Some(ns) => Some(perform(ctx, ns)?),
        None => None,
    };
    let base = ctx.lc_str("ros_namespace");
    let combined = make_namespace_absolute(prefix_namespace(base.as_deref(), expanded_ns.as_deref()));
    if let Some(c) = &combined {
        req.node_namespace = c.clone();
    }
    if let Some(LcVal::Remaps(r)) = ctx.lc_get("ros_remaps").cloned() {
        req.remap_rules.extend(r.borrow().iter().map(|(s, d)| format!("{s}:={d}")));
    }
    if let Some(rs) = &n.remappings {
        for (s, d) in rs {
            let s = perform(ctx, s)?;
            let d = perform(ctx, d)?;
            req.remap_rules.push(format!("{s}:={d}"));
        }
    }
    let mut params: Vec<ParamEntry> = vec![];
    if let Some(LcVal::Params(gp)) = ctx.lc_get("global_params").cloned() {
        for p in gp.borrow().iter() {
            match p {
                GlobalParam::Value(k, v) => params.push(ParamEntry::Dict(vec![(text(k.clone()), crate::params::PValue::Lit(v.clone()))])),
                GlobalParam::File(f) => params.push(ParamEntry::File { path: text(abspath(f)), allow_substs: Typed::Lit(Val::Bool(false)), cache: None }),
            }
        }
    }
    if let Some(p) = &n.parameters {
        params.extend(p.iter().cloned());
    }
    if !params.is_empty() {
        let ev = crate::params::evaluate(ctx, &params)?;
        req.parameters = to_parameters_list(&req.node_name, combined.as_deref(), ev)?;
    }
    if let Some(x) = &n.extra_arguments {
        let ev = crate::params::evaluate(ctx, x)?;
        req.extra_arguments = to_parameters_list(&req.node_name, combined.as_deref(), ev)?;
    }
    Ok(Some(req))
}

/// `RosClient` error: launch shut down while the call still waited for its
/// service to appear (as opposed to `"cancelled"`, while waiting for the
/// reply).
pub const CANCELLED_WAITING_FOR_SERVICE: &str = "cancelled waiting for service";

/// rclpy's `InvalidHandle` message when a client of a destroyed node is used:
/// what Python launch usually reports for a load/change_state call that was
/// still waiting for its service when the ROS adapter shut down.
pub const DESTROYED_NODE_ERROR: &str = "cannot use Destroyable because destruction was requested";

/// What the executor needs from a ROS middleware (implemented by the rost2
/// binary on top of its DDS/Zenoh backends). Calls block and run on helper
/// threads.
pub trait RosClient: Send + Sync {
    /// Create a service client now, like `node.create_client` in the action's
    /// `execute` (before the action's processes start); calls reuse it.
    fn create_client(&self, _service: &str, _srv_type: &str) -> std::result::Result<(), String> {
        Ok(())
    }
    /// Wait for and call `<container>/_container/load_node`; give up with
    /// `Err("cancelled")` once `cancel` is set (launch shutting down).
    fn load_node(&self, service: &str, req: &LoadNodeRequest, cancel: &std::sync::Arc<std::sync::atomic::AtomicBool>) -> std::result::Result<LoadNodeResponse, String>;
    /// Wait for and call `<node>/change_state`; returns `success`.
    fn change_state(&self, service: &str, transition_id: u8, cancel: &std::sync::Arc<std::sync::atomic::AtomicBool>) -> std::result::Result<bool, String>;
    /// Subscribe to `<node>/transition_event`; callback args:
    /// (transition id, transition label, start id, start label, goal id, goal label, timestamp).
    fn subscribe_transition_events(
        &self,
        topic: &str,
        cb: Box<dyn Fn(u8, String, u8, String, u8, String, u64) + Send>,
    ) -> std::result::Result<(), String>;
    /// `SetUseSimTime`: set `use_sim_time` on the launch node.
    fn set_use_sim_time(&self, _value: bool) -> std::result::Result<(), String> {
        Ok(())
    }
}

/// Labels of `lifecycle_msgs/msg/Transition` ids.
pub fn transition_name(id: u8) -> Option<&'static str> {
    Some(match id {
        0 => "TRANSITION_CREATE",
        1 => "TRANSITION_CONFIGURE",
        2 => "TRANSITION_CLEANUP",
        3 => "TRANSITION_ACTIVATE",
        4 => "TRANSITION_DEACTIVATE",
        5 => "TRANSITION_UNCONFIGURED_SHUTDOWN",
        6 => "TRANSITION_INACTIVE_SHUTDOWN",
        7 => "TRANSITION_ACTIVE_SHUTDOWN",
        8 => "TRANSITION_DESTROY",
        _ => return None,
    })
}

/// `LifecycleTransition.transition_targets`
pub fn transition_targets(id: u8) -> Option<(&'static str, &'static str)> {
    Some(match id {
        1 => ("configuring", "inactive"),
        2 => ("cleaningup", "unconfigured"),
        3 => ("activating", "active"),
        4 => ("deactivating", "inactive"),
        5..=7 => ("shuttingdown", "finalized"),
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn namespaces() {
        assert_eq!(prefix_namespace(None, None), None);
        assert_eq!(prefix_namespace(Some("/a"), Some("b")), Some("/a/b".into()));
        assert_eq!(prefix_namespace(Some("/"), Some("b")), Some("/b".into()));
        assert_eq!(prefix_namespace(Some("/a"), Some("/b")), Some("/b".into()));
        assert_eq!(prefix_namespace(Some("/a"), None), Some("/a".into()));
        assert_eq!(prefix_namespace(None, Some("b/")), Some("b".into()));
        assert!(validate_namespace("/a/b").is_ok());
        assert!(validate_namespace("/a//b").is_err());
        assert!(validate_node_name("talker").is_ok());
        assert!(validate_node_name("1x").is_err());
    }
}
