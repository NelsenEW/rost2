//! `ros2 param ...` via the rcl_interfaces parameter services.

use crate::StrategyArgs;
use crate::defaults;
use rost2_dds::timing;
use crate::cmd::service::py_seconds;
use rost2_core::cdr;
use crate::ctx::{Ctx, print, println};
use anyhow::{Result, anyhow, bail};
use clap::{Args, Subcommand};
use rost2_core::format::{py, yaml};
use rost2_core::input::{InputOptions, message_from_yaml_str};
use rost2_core::value::{Array, Struct, Value};
use yaml_rust2::Yaml;

#[derive(Subcommand)]
pub enum ParamCmd {
    /// Output a list of available parameters
    List(ListArgs),
    /// Get parameter
    Get(GetArgs),
    /// Set parameter
    Set(SetArgs),
    /// Show descriptive information about declared parameters
    Describe(DescribeArgs),
    /// Show all of the parameters of a node in a YAML file format
    Dump(DumpArgs),
    /// Delete parameter
    Delete(DeleteArgs),
    /// Load parameter file for a node
    Load(LoadArgs),
}

#[derive(Args)]
pub struct ListArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Consider hidden nodes as well
    #[arg(long)]
    include_hidden_nodes: bool,
    /// Only list parameters with the provided prefixes
    #[arg(long, num_args = 0..)]
    param_prefixes: Vec<String>,
    /// Print parameter types with parameter names
    #[arg(long)]
    param_type: bool,
    /// Only parameters matching the regex expression will be showed
    #[arg(long)]
    filter: Option<String>,
    /// Name of the ROS node
    node_name: Option<String>,
    /// Maximum time to wait for service responses in seconds
    #[arg(long, value_name = "N", default_value_t = 5.0, allow_hyphen_values = true)]
    service_timeout: f64,
}

#[derive(Args)]
pub struct GetArgs {
    #[command(flatten)]
    s: StrategyArgs,
    #[arg(long)]
    include_hidden_nodes: bool,
    /// Hide the type information
    #[arg(long)]
    hide_type: bool,
    /// Wait for N seconds until node becomes available (default 1 sec)
    #[arg(long, value_name = "N", default_value_t = defaults::PARAM_NODE_TIMEOUT_S)]
    timeout: f64,
    /// The node; alone, a parameter name to query on all nodes
    node_name: Option<String>,
    #[arg(allow_hyphen_values = true)]
    parameter_name: Vec<String>,
    /// Maximum time to wait for service response in seconds (default: waits indefinitely)
    #[arg(long, value_name = "N", allow_hyphen_values = true)]
    service_timeout: Option<f64>,
}

#[derive(Args)]
pub struct SetArgs {
    #[command(flatten)]
    s: StrategyArgs,
    #[arg(long)]
    include_hidden_nodes: bool,
    #[arg(long, value_name = "N", default_value_t = defaults::PARAM_NODE_TIMEOUT_S)]
    timeout: f64,
    /// Set all parameters in one SetParametersAtomically call
    #[arg(long)]
    atomic: bool,
    node_name: String,
    /// name value [name value ...]
    #[arg(required = true, allow_hyphen_values = true)]
    params_and_values: Vec<String>,
    /// Maximum time to wait for service response in seconds (default: waits indefinitely)
    #[arg(long, value_name = "N", allow_hyphen_values = true)]
    service_timeout: Option<f64>,
}

#[derive(Args)]
pub struct DescribeArgs {
    #[command(flatten)]
    s: StrategyArgs,
    #[arg(long)]
    include_hidden_nodes: bool,
    #[arg(long, value_name = "N", default_value_t = defaults::PARAM_NODE_TIMEOUT_S)]
    timeout: f64,
    node_name: String,
    #[arg(required = true)]
    parameter_names: Vec<String>,
    /// Maximum time to wait for service response in seconds (default: waits indefinitely)
    #[arg(long, value_name = "N", allow_hyphen_values = true)]
    service_timeout: Option<f64>,
}

#[derive(Args)]
pub struct DumpArgs {
    #[command(flatten)]
    s: StrategyArgs,
    #[arg(long)]
    include_hidden_nodes: bool,
    #[arg(long, value_name = "N", default_value_t = defaults::PARAM_NODE_TIMEOUT_S)]
    timeout: f64,
    node_name: String,
    /// Maximum time to wait for service response in seconds (default: waits indefinitely)
    #[arg(long, value_name = "N", allow_hyphen_values = true)]
    service_timeout: Option<f64>,
}

#[derive(Args)]
pub struct LoadArgs {
    #[command(flatten)]
    s: StrategyArgs,
    #[arg(long)]
    include_hidden_nodes: bool,
    /// Do not load parameters in the '/**' namespace into the node
    #[arg(long)]
    no_use_wildcard: bool,
    #[arg(long, value_name = "N", default_value_t = defaults::PARAM_NODE_TIMEOUT_S)]
    timeout: f64,
    node_name: String,
    parameter_file: String,
    /// Maximum time to wait for service response in seconds (default: waits indefinitely)
    #[arg(long, value_name = "N", allow_hyphen_values = true)]
    service_timeout: Option<f64>,
}

#[derive(Args)]
pub struct DeleteArgs {
    #[command(flatten)]
    s: StrategyArgs,
    #[arg(long)]
    include_hidden_nodes: bool,
    #[arg(long, value_name = "N", default_value_t = defaults::PARAM_NODE_TIMEOUT_S)]
    timeout: f64,
    node_name: String,
    parameter_name: String,
    /// Maximum time to wait for service response in seconds (default: waits indefinitely)
    #[arg(long, value_name = "N", allow_hyphen_values = true)]
    service_timeout: Option<f64>,
}

/// `rcl_interfaces/msg/ParameterType` constants.
mod ptype {
    pub const NOT_SET: u8 = 0;
    pub const BOOL: u8 = 1;
    pub const INTEGER: u8 = 2;
    pub const DOUBLE: u8 = 3;
    pub const STRING: u8 = 4;
    pub const BYTE_ARRAY: u8 = 5;
    pub const BOOL_ARRAY: u8 = 6;
    pub const INTEGER_ARRAY: u8 = 7;
    pub const DOUBLE_ARRAY: u8 = 8;
    pub const STRING_ARRAY: u8 = 9;
}
use ptype::*;

/// Indexed by ParameterType (ros2param `get_parameter_type_string`).
const TYPE_NAMES: [&str; 10] = [
    "not set",
    "boolean",
    "integer",
    "double",
    "string",
    "byte array",
    "boolean array",
    "integer array",
    "double array",
    "string array",
];

fn abs_node(n: &str) -> String {
    if n.starts_with('/') { n.to_string() } else { format!("/{n}") }
}

fn ensure_node(ctx: &Ctx, s: &StrategyArgs, node: &str, include_hidden: bool, timeout: f64) -> Result<()> {
    let start = std::time::Instant::now();
    let mut g = ctx.graph(&s.graph_opts())?;
    loop {
        if g.node_names(include_hidden).iter().any(|n| n == node) {
            return Ok(());
        }
        if start.elapsed().as_secs_f64() >= timeout {
            bail!("Node not found");
        }
        std::thread::sleep(timing::NODE_WAIT_POLL);
        g = ctx.live_graph()?;
    }
}

fn request(ctx: &Ctx, srv: &str, yaml_req: &str) -> Result<Struct> {
    let schema = ctx.registry().resolve(&format!("rcl_interfaces/srv/{srv}_Request"))?;
    message_from_yaml_str(&schema, yaml_req, &InputOptions::default())
}

/// Why a parameter service gave no answer (ros2param.api messages).
#[derive(Debug)]
enum SvcError {
    NoService(String),
    TimedOut { what: String, node: String, timeout: String },
}

impl std::fmt::Display for SvcError {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            SvcError::NoService(node) => write!(f, "Wait for service timed out waiting for parameter services for node {node}"),
            SvcError::TimedOut { what, node, timeout } => write!(f, "Timed out waiting for {what} response from node {node} (timeout: {timeout})"),
        }
    }
}

impl std::error::Error for SvcError {}

/// Call a parameter service of `node`, named in errors as the user typed it.
fn svc(ctx: &Ctx, node: &str, srv: &str, req: &Struct, timeout: Option<f64>) -> Result<Struct> {
    let snake = match srv {
        "ListParameters" => "list_parameters",
        "GetParameters" => "get_parameters",
        "SetParameters" => "set_parameters",
        "DescribeParameters" => "describe_parameters",
        "SetParametersAtomically" => "set_parameters_atomically",
        _ => unreachable!(),
    };
    let srv_type = format!("rcl_interfaces/srv/{srv}");
    let mut client = ctx.service_client(&format!("{}/{snake}", abs_node(node)), &srv_type)?;
    if !client.wait_for_service(ctx, Some(timing::PARAM_SERVICE_WAIT))? {
        return Err(SvcError::NoService(node.to_string()).into());
    }
    let schema = ctx.registry().resolve(&format!("{srv_type}_Response"))?;
    match client.call_within(&cdr::encode(req)?, timeout)? {
        Some(bytes) => Ok(cdr::decode(&schema, &bytes)?),
        None => Err(SvcError::TimedOut { what: snake.into(), node: node.to_string(), timeout: py_seconds(timeout) }.into()),
    }
}

pub(crate) fn yaml_list(items: &[String]) -> String {
    format!("[{}]", items.iter().map(|s| format!("'{}'", s.replace('\'', "''"))).collect::<Vec<_>>().join(", "))
}

fn list_names(ctx: &Ctx, node: &str, prefixes: &[String], timeout: Option<f64>) -> Result<Vec<String>> {
    let req = request(ctx, "ListParameters", &format!("{{prefixes: {}, depth: 0}}", yaml_list(prefixes)))?;
    let resp = svc(ctx, node, "ListParameters", &req, timeout)?;
    let mut names = match resp.get("result").and_then(|r| r.as_struct()).and_then(|r| r.get("names")) {
        Some(Value::Array(Array::String(v))) => v.clone(),
        _ => vec![],
    };
    names.sort();
    Ok(names)
}

fn describe_types(ctx: &Ctx, node: &str, names: &[String], timeout: Option<f64>) -> Result<Vec<(String, u8, Struct)>> {
    let req = request(ctx, "DescribeParameters", &format!("{{names: {}}}", yaml_list(names)))?;
    let resp = svc(ctx, node, "DescribeParameters", &req, timeout)?;
    let mut out = vec![];
    if let Some(Value::Array(Array::Struct(ds))) = resp.get("descriptors") {
        for d in ds {
            let name = d.get("name").and_then(|v| v.as_str()).unwrap_or("").to_string();
            let ty = d.get("type").and_then(|v| v.as_i128()).unwrap_or(0) as u8;
            out.push((name, ty, d.clone()));
        }
    }
    Ok(out)
}

fn list(ctx: &Ctx, a: ListArgs) -> Result<i32> {
    let filter = match &a.filter {
        Some(f) => match regex::Regex::new(&format!("^(?:{f})")) {
            Ok(r) => Some(r),
            Err(e) => bail!("re.error: {e}"),
        },
        None => None,
    };
    let g = ctx.graph(&a.s.graph_opts())?;
    let mut nodes = g.node_names(a.include_hidden_nodes);
    nodes.dedup();
    if let Some(n) = &a.node_name {
        let n = abs_node(n);
        if !nodes.contains(&n) {
            bail!("Node not found");
        }
        nodes = vec![n];
    }
    let services = g.services(true);
    for node in nodes {
        if !services.contains_key(&format!("{node}/list_parameters")) {
            continue;
        }
        let mut names = match list_names(ctx, &node, &a.param_prefixes, Some(a.service_timeout)) {
            Ok(n) => n,
            Err(e) => {
                // ros2param formats the `NodeName` tuple itself here
                let (ns, name) = node.rsplit_once('/').unwrap_or(("", &node));
                let tuple = format!(
                    "NodeName(name={}, namespace={}, full_name={})",
                    py::str_repr(name),
                    py::str_repr(if ns.is_empty() { "/" } else { ns }),
                    py::str_repr(&node)
                );
                match e.downcast::<SvcError>() {
                    Ok(SvcError::NoService(_)) => println(&SvcError::NoService(tuple).to_string()),
                    Ok(SvcError::TimedOut { what, timeout, .. }) => println(&SvcError::TimedOut { what, node: tuple, timeout }.to_string()),
                    Err(e) => eprintln!("Exception while calling service of node '{node}': {e}"),
                }
                continue;
            }
        };
        if let Some(re) = &filter {
            // `re.compile(f).match(name)`: anchored at the start only
            names.retain(|n| re.is_match(n));
        }
        let mut out = String::new();
        if a.node_name.is_none() && !names.is_empty() {
            out.push_str(&format!("{node}:\n"));
        }
        let types = if a.param_type { describe_types(ctx, &node, &names, Some(a.service_timeout))? } else { vec![] };
        for n in &names {
            if a.param_type {
                let t = types.iter().find(|(name, _, _)| name == n).map(|t| t.1).unwrap_or(0);
                out.push_str(&format!("  {n} (type: {})\n", TYPE_NAMES.get(t as usize).unwrap_or(&"unknown")));
            } else {
                out.push_str(&format!("  {n}\n"));
            }
        }
        print(&out);
    }
    Ok(0)
}

/// Python rendering of a ParameterValue (`print(label, value)`).
pub(crate) fn value_py(v: &Struct) -> (u8, Option<String>) {
    let ty = v.get("type").and_then(|t| t.as_i128()).unwrap_or(0) as u8;
    let s = |f: &str| v.get(f).cloned();
    let list = |items: Vec<String>| format!("[{}]", items.join(", "));
    let txt = match ty {
        BOOL => s("bool_value").map(|b| if b == Value::Bool(true) { "True".into() } else { "False".into() }),
        INTEGER => s("integer_value").and_then(|x| x.as_i128()).map(|x| x.to_string()),
        DOUBLE => s("double_value").and_then(|x| x.as_f64()).map(py::float_repr),
        STRING => s("string_value").and_then(|x| x.as_str().map(String::from)),
        BYTE_ARRAY => match s("byte_array_value") {
            Some(Value::Array(Array::Byte(b))) => Some(list(b.iter().map(|x| py::bytes_repr(&[*x])).collect())),
            _ => Some("[]".into()),
        },
        BOOL_ARRAY => match s("bool_array_value") {
            Some(Value::Array(Array::Bool(b))) => Some(list(b.iter().map(|x| if *x { "True".into() } else { "False".into() }).collect())),
            _ => Some("[]".into()),
        },
        INTEGER_ARRAY => match s("integer_array_value") {
            Some(Value::Array(Array::I64(b))) => Some(list(b.iter().map(|x| x.to_string()).collect())),
            _ => Some("[]".into()),
        },
        DOUBLE_ARRAY => match s("double_array_value") {
            Some(Value::Array(Array::F64(b))) => Some(list(b.iter().map(|x| py::float_repr(*x)).collect())),
            _ => Some("[]".into()),
        },
        STRING_ARRAY => match s("string_array_value") {
            Some(Value::Array(Array::String(b))) => Some(list(b.iter().map(|x| py::str_repr(x)).collect())),
            _ => Some("[]".into()),
        },
        _ => None,
    };
    (ty, txt)
}

/// ParameterValue as a YAML node for `param dump`.
fn value_node(v: &Struct) -> yaml::Node {
    use yaml::Node;
    let ty = v.get("type").and_then(|t| t.as_i128()).unwrap_or(0) as u8;
    let g = |f: &str| v.get(f).cloned();
    match (ty, g(match ty {
        BOOL => "bool_value",
        INTEGER => "integer_value",
        DOUBLE => "double_value",
        STRING => "string_value",
        BYTE_ARRAY => "byte_array_value",
        BOOL_ARRAY => "bool_array_value",
        INTEGER_ARRAY => "integer_array_value",
        DOUBLE_ARRAY => "double_array_value",
        STRING_ARRAY => "string_array_value",
        _ => "type",
    })) {
        (BOOL, Some(Value::Bool(b))) => Node::Bool(b),
        (INTEGER, Some(x)) => Node::Int(x.as_i128().unwrap_or(0)),
        (DOUBLE, Some(x)) => Node::Float(x.as_f64().unwrap_or(0.0)),
        (STRING, Some(Value::String(s))) => Node::Str(s),
        (BYTE_ARRAY, Some(Value::Array(Array::Byte(b)))) => Node::Seq(b.iter().map(|x| Node::Str(char::from(*x).to_string())).collect()),
        (BOOL_ARRAY, Some(Value::Array(Array::Bool(b)))) => Node::Seq(b.into_iter().map(Node::Bool).collect()),
        (INTEGER_ARRAY, Some(Value::Array(Array::I64(b)))) => Node::Seq(b.into_iter().map(|x| Node::Int(x as i128)).collect()),
        (DOUBLE_ARRAY, Some(Value::Array(Array::F64(b)))) => Node::Seq(b.into_iter().map(Node::Float).collect()),
        (STRING_ARRAY, Some(Value::Array(Array::String(b)))) => Node::Seq(b.into_iter().map(Node::Str).collect()),
        _ => Node::Str("None".into()),
    }
}

/// `(node, parameters)` chosen with fzf when neither was given; `Err(code)`
/// ends the command.
fn select_parameter(ctx: &Ctx, a: &GetArgs) -> Result<std::result::Result<(String, Vec<String>), i32>> {
    use crate::cmd::select::interactive_select;
    let nodes = ctx.graph(&a.s.graph_opts())?.node_names(a.include_hidden_nodes);
    if nodes.is_empty() {
        bail!("No nodes available to select from.");
    }
    let Some(node) = interactive_select(&nodes, "Select node:") else { bail!("No node selected") };
    let names = list_names(ctx, &node, &[], None).map_err(|e| match e.is::<SvcError>() {
        true => anyhow!("Unable to get parameters: service call timed out."),
        false => anyhow!("Unable to get parameters: service call failed."),
    })?;
    if names.is_empty() {
        bail!("No parameters available to select from.");
    }
    Ok(match interactive_select(&names, "Select parameter:") {
        Some(p) => Ok((node, vec![p])),
        None => Err(0),
    })
}

fn get(ctx: &Ctx, a: GetArgs) -> Result<i32> {
    // One argument alone is a parameter name to look up on every node.
    let (single, params) = match (&a.node_name, a.parameter_name.is_empty()) {
        (None, _) => match select_parameter(ctx, &a)? {
            Ok((node, params)) => (Some(node), params),
            Err(code) => return Ok(code),
        },
        (Some(p), true) => (None, vec![p.clone()]),
        (Some(n), false) => (Some(n.clone()), a.parameter_name.clone()),
    };
    let nodes = match &single {
        Some(n) => {
            ensure_node(ctx, &a.s, &abs_node(n), a.include_hidden_nodes, a.timeout)?;
            vec![n.clone()]
        }
        None => {
            let mut nodes = ctx.graph(&a.s.graph_opts())?.node_names(a.include_hidden_nodes);
            nodes.sort();
            if nodes.is_empty() {
                bail!("No nodes found");
            }
            nodes
        }
    };
    let req = request(ctx, "GetParameters", &format!("{{names: {}}}", yaml_list(&params)))?;
    let mut found = false;
    for node in &nodes {
        let resp = match svc(ctx, node, "GetParameters", &req, a.service_timeout) {
            Ok(r) => r,
            Err(e) if single.is_some() => return Err(e),
            Err(e) => {
                eprintln!("{node}: Error: {e}");
                continue;
            }
        };
        let values = match resp.get("values") {
            Some(Value::Array(Array::Struct(v))) if !v.is_empty() => v,
            _ if single.is_none() => continue,
            _ => bail!("Parameter(s) {} not available on node", params.iter().map(|p| format!("'{p}'")).collect::<Vec<_>>().join(", ")),
        };
        found = true;
        for (name, v) in params.iter().zip(values.iter()) {
            let (ty, txt) = value_py(v);
            let label = match ty {
                BOOL => "Boolean value is:",
                INTEGER => "Integer value is:",
                DOUBLE => "Double value is:",
                STRING => "String value is:",
                BYTE_ARRAY => "Byte values are:",
                BOOL_ARRAY => "Boolean values are:",
                INTEGER_ARRAY => "Integer values are:",
                DOUBLE_ARRAY => "Double values are:",
                STRING_ARRAY => "String values are:",
                NOT_SET => "Parameter not set.",
                t if single.is_none() => {
                    eprintln!("{node}: Unknown parameter type '{t}'");
                    continue;
                }
                t => {
                    eprintln!("Unknown parameter type '{t}' for parameter '{name}'");
                    continue;
                }
            };
            // prefixed by the node when several are queried, by the parameter
            // when several were asked for
            let prefix = match &single {
                None => Some(node),
                Some(_) if params.len() > 1 => Some(name),
                Some(_) => None,
            };
            let text = match (a.hide_type, txt) {
                (true, t) => t.unwrap_or_else(|| "None".into()),
                (false, Some(t)) => format!("{label} {t}"),
                (false, None) => label.to_string(),
            };
            println(&match (prefix, a.hide_type) {
                (Some(p), true) => format!("{p}: {text}"),
                (Some(p), false) => format!("{p}:\n  {text}"),
                (None, _) => text,
            });
        }
    }
    if single.is_none() && !found {
        println(&format!("Parameter '{}' not set on any node", params[0]));
    }
    Ok(0)
}

/// `ros2param.api.get_parameter_value`: YAML-typed ParameterValue.
pub(crate) fn parameter_value_yaml(value: &str) -> String {
    let y = rost2_core::input::parse_yaml(value).unwrap_or(Yaml::String(value.to_string()));
    parameter_value_from_yaml(&y, value)
}

/// ParameterValue (as YAML request text) for a parsed YAML value, typed like
/// rclpy `Parameter.Type.from_value`; `raw` is used for untyped fallbacks.
fn parameter_value_from_yaml(y: &Yaml, raw: &str) -> String {
    // JSON strings are YAML double-quoted strings; single quotes would fold newlines
    let quote = |s: &str| serde_json::Value::from(s).to_string();
    let all = |a: &Vec<Yaml>, f: fn(&Yaml) -> bool| a.iter().all(f);
    match y {
        Yaml::Boolean(b) => format!("{{type: {BOOL}, bool_value: {b}}}"),
        Yaml::Integer(i) => format!("{{type: {INTEGER}, integer_value: {i}}}"),
        Yaml::Real(r) => format!("{{type: {DOUBLE}, double_value: {r}}}"),
        Yaml::Array(a) if all(a, |v| matches!(v, Yaml::Boolean(_))) => format!(
            "{{type: {BOOL_ARRAY}, bool_array_value: [{}]}}",
            a.iter().map(|v| if let Yaml::Boolean(b) = v { b.to_string() } else { String::new() }).collect::<Vec<_>>().join(", ")
        ),
        Yaml::Array(a) if all(a, |v| matches!(v, Yaml::Integer(_))) => format!(
            "{{type: {INTEGER_ARRAY}, integer_array_value: [{}]}}",
            a.iter().map(|v| if let Yaml::Integer(i) = v { i.to_string() } else { String::new() }).collect::<Vec<_>>().join(", ")
        ),
        Yaml::Array(a) if all(a, |v| matches!(v, Yaml::Real(_))) => format!(
            "{{type: {DOUBLE_ARRAY}, double_array_value: [{}]}}",
            a.iter().map(|v| if let Yaml::Real(r) = v { r.clone() } else { String::new() }).collect::<Vec<_>>().join(", ")
        ),
        Yaml::Array(a) if all(a, |v| matches!(v, Yaml::String(_))) => format!(
            "{{type: {STRING_ARRAY}, string_array_value: [{}]}}",
            a.iter().map(|v| if let Yaml::String(s) = v { quote(s) } else { String::new() }).collect::<Vec<_>>().join(", ")
        ),
        Yaml::String(s) => format!("{{type: {STRING}, string_value: {}}}", quote(s)),
        _ => format!("{{type: {STRING}, string_value: {}}}", quote(raw)),
    }
}

/// `successful` and `: reason` of a SetParametersResult.
fn outcome(r: &Struct) -> (bool, String) {
    let reason = r.get("reason").and_then(|v| v.as_str()).unwrap_or("");
    (r.get("successful") == Some(&Value::Bool(true)), if reason.is_empty() { String::new() } else { format!(": {reason}") })
}

fn set_result(resp: &Struct) -> (bool, String) {
    match resp.get("results") {
        Some(Value::Array(Array::Struct(rs))) if !rs.is_empty() => {
            let (ok, reason) = outcome(&rs[0]);
            (ok, reason.trim_start_matches(": ").to_string())
        }
        _ => (false, String::new()),
    }
}

fn set(ctx: &Ctx, a: SetArgs) -> Result<i32> {
    if a.params_and_values.len() % 2 != 0 {
        bail!(
            "Parameters must be provided as name/value pairs: name value [name value ...]. Got {} argument(s).",
            a.params_and_values.len()
        );
    }
    ensure_node(ctx, &a.s, &abs_node(&a.node_name), a.include_hidden_nodes, a.timeout)?;
    let pairs: Vec<(&String, &String)> = a.params_and_values.chunks_exact(2).map(|c| (&c[0], &c[1])).collect();
    let items: Vec<String> = pairs.iter().map(|(n, v)| format!("{{name: '{}', value: {}}}", n.replace('\'', "''"), parameter_value_yaml(v))).collect();
    let body = format!("{{parameters: [{}]}}", items.join(", "));
    if a.atomic {
        let req = request(ctx, "SetParametersAtomically", &body)?;
        let resp = svc(ctx, &a.node_name, "SetParametersAtomically", &req, a.service_timeout)?;
        let (ok, reason) = resp.get("result").and_then(|r| r.as_struct()).map(outcome).unwrap_or_default();
        if ok {
            println(&format!("Set parameters atomically successful{reason}"));
        } else {
            eprintln!("Setting parameters atomically failed{reason}");
        }
        return Ok(0);
    }
    let req = request(ctx, "SetParameters", &body)?;
    let resp = svc(ctx, &a.node_name, "SetParameters", &req, a.service_timeout)?;
    let results = match resp.get("results") {
        Some(Value::Array(Array::Struct(rs))) => rs.clone(),
        _ => vec![],
    };
    for ((name, _), r) in pairs.iter().zip(&results) {
        let prefix = if pairs.len() > 1 { format!("{name}: ") } else { String::new() };
        let (ok, reason) = outcome(r);
        if ok {
            println(&format!("{prefix}Set parameter successful{reason}"));
        } else {
            eprintln!("{prefix}Setting parameter failed{reason}");
        }
    }
    Ok(0)
}

fn delete(ctx: &Ctx, a: DeleteArgs) -> Result<i32> {
    let node = abs_node(&a.node_name);
    ensure_node(ctx, &a.s, &node, a.include_hidden_nodes, a.timeout)?;
    let req = request(ctx, "SetParameters", &format!("{{parameters: [{{name: '{}', value: {{type: {NOT_SET}}}}}]}}", a.parameter_name.replace('\'', "''")))?;
    let resp = svc(ctx, &a.node_name, "SetParameters", &req, a.service_timeout)?;
    let (ok, reason) = set_result(&resp);
    let suffix = if reason.is_empty() { String::new() } else { format!(": {reason}") };
    if ok {
        println(&format!("Deleted parameter successfully{suffix}"));
    } else {
        eprintln!("Deleting parameter failed{suffix}");
    }
    Ok(0)
}

fn describe(ctx: &Ctx, a: DescribeArgs) -> Result<i32> {
    let node = abs_node(&a.node_name);
    ensure_node(ctx, &a.s, &node, a.include_hidden_nodes, a.timeout)?;
    let ds = describe_types(ctx, &a.node_name, &a.parameter_names, a.service_timeout)?;
    let mut out = String::new();
    for (name, ty, d) in ds {
        out.push_str(&format!("Parameter name: {name}\n  Type: {}\n", TYPE_NAMES.get(ty as usize).unwrap_or(&"unknown")));
        let desc = d.get("description").and_then(|v| v.as_str()).unwrap_or("");
        if !desc.is_empty() {
            out.push_str(&format!("  Description: {desc}\n"));
        }
        let read_only = d.get("read_only") == Some(&Value::Bool(true));
        let addl = d.get("additional_constraints").and_then(|v| v.as_str()).unwrap_or("");
        // ros2param prints the header unconditionally (`if True:`).
        out.push_str("  Constraints:\n");
        if read_only {
            out.push_str("    Read only: true\n");
        }
        // `ranges = floating_point_range + integer_range; range_ = ranges[0]`
        let first_range = [("floating_point_range", true), ("integer_range", false)].into_iter().find_map(|(field, is_float)| match d.get(field) {
            Some(Value::Array(Array::Struct(rs))) if !rs.is_empty() => Some((rs[0].clone(), is_float)),
            _ => None,
        });
        if let Some((r, is_float)) = first_range {
            let f = |k: &str| {
                let v = r.get(k).cloned().unwrap_or(Value::I64(0));
                if is_float { py::float_repr(v.as_f64().unwrap_or(0.0)) } else { v.as_i128().unwrap_or(0).to_string() }
            };
            out.push_str(&format!("    Min value: {}\n    Max value: {}\n", f("from_value"), f("to_value")));
            if r.get("step").and_then(|v| v.as_f64()).unwrap_or(0.0) != 0.0 {
                out.push_str(&format!("    Step: {}\n", f("step")));
            }
        }
        if !addl.is_empty() {
            out.push_str(&format!("    Additional constraints: {addl}\n"));
        }
    }
    print(&out);
    Ok(0)
}

/// False if a parent of the name is a parameter itself (`a` and `a.b`).
fn insert_nested(map: &mut Vec<(String, yaml::Node)>, path: &[&str], val: yaml::Node) -> bool {
    if path.len() == 1 {
        if map.iter().any(|(k, _)| k == path[0]) {
            return false;
        }
        map.push((path[0].to_string(), val));
        return true;
    }
    let idx = match map.iter().position(|(k, _)| k == path[0]) {
        Some(i) => i,
        None => {
            map.push((path[0].to_string(), yaml::Node::Map(vec![])));
            map.len() - 1
        }
    };
    if let yaml::Node::Map(inner) = &mut map[idx].1 {
        insert_nested(inner, &path[1..], val)
    } else {
        false
    }
}

fn sort_node(n: &mut yaml::Node) {
    if let yaml::Node::Map(m) = n {
        m.sort_by(|a, b| a.0.cmp(&b.0));
        for (_, v) in m.iter_mut() {
            sort_node(v);
        }
    }
}

fn dump(ctx: &Ctx, a: DumpArgs) -> Result<i32> {
    let node = abs_node(&a.node_name);
    ensure_node(ctx, &a.s, &node, a.include_hidden_nodes, a.timeout)?;
    let names = match list_names(ctx, &node, &[], None) {
        Ok(n) => n,
        Err(e) if e.is::<SvcError>() => {
            eprintln!("{e}");
            return Ok(0);
        }
        Err(e) => {
            eprintln!("Exception while calling list_parameters service of node '{node}': {e}");
            return Ok(0);
        }
    };
    let req = request(ctx, "GetParameters", &format!("{{names: {}}}", yaml_list(&names)))?;
    let resp = match svc(ctx, &node, "GetParameters", &req, a.service_timeout) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("Exception while calling get_parameters service of node '{node}': {e}");
            return Ok(0);
        }
    };
    let vals = match resp.get("values") {
        Some(Value::Array(Array::Struct(v))) => v.clone(),
        _ => vec![],
    };
    let mut params: Vec<(String, yaml::Node)> = vec![];
    for (n, v) in names.iter().zip(vals.iter()) {
        let parts: Vec<&str> = n.split('.').collect();
        if !insert_nested(&mut params, &parts, value_node(v)) {
            bail!("Cannot save parameter '{}': a parameter and a group of parameters have the same name", parts.join("."));
        }
    }
    let mut root = yaml::Node::Map(vec![(node.clone(), yaml::Node::Map(vec![("ros__parameters".into(), yaml::Node::Map(params))]))]);
    sort_node(&mut root);
    println(&yaml::dump(&root, false));
    Ok(0)
}

pub fn run(ctx: &Ctx, cmd: ParamCmd) -> Result<i32> {
    match cmd {
        ParamCmd::List(a) => list(ctx, a),
        ParamCmd::Get(a) => get(ctx, a),
        ParamCmd::Set(a) => set(ctx, a),
        ParamCmd::Describe(a) => describe(ctx, a),
        ParamCmd::Dump(a) => dump(ctx, a),
        ParamCmd::Delete(a) => delete(ctx, a),
        ParamCmd::Load(a) => load(ctx, a),
    }
}

/// Keys of a parameter file. `/**` applies to every node, `/*` to every node
/// in a single-level namespace, `/**/name` to `name` in any namespace.
const WILDCARD_ALL: &str = "/**";
const WILDCARD_NS: &str = "/*";
const WILDCARD_ANY_NS_PREFIX: &str = "/**/";
const ROS_PARAMETERS_KEY: &str = "ros__parameters";

/// rclpy `parameter_dict_from_yaml_file(file, use_wildcard)` with no target
/// nodes (what `ros2 param load` uses): wildcard sections first, then every
/// other section, later values overriding earlier ones.
fn parameters_from_file(path: &str, use_wildcard: bool) -> Result<Vec<(String, Yaml)>> {
    let text = std::fs::read_to_string(path).map_err(|e| anyhow!("{path}: {e}"))?;
    let docs = rost2_core::yaml11::load(&text).map_err(|e| anyhow!("{path}: {e}"))?;
    let Some(Yaml::Hash(file)) = docs.into_iter().next() else {
        bail!("YAML file is not a valid ROS parameter file");
    };
    let key_str = |k: &Yaml| k.as_str().map(String::from).unwrap_or_default();
    let is_wild = |k: &str| k == WILDCARD_ALL || k == WILDCARD_NS || k.starts_with(WILDCARD_ANY_NS_PREFIX);
    let mut keys: Vec<String> = vec![];
    if use_wildcard {
        for (k, _) in &file {
            let k = key_str(k);
            if k == WILDCARD_ALL {
                keys.insert(0, k);
            } else if is_wild(&k) {
                keys.push(k);
            }
        }
    }
    keys.extend(file.iter().map(|(k, _)| key_str(k)).filter(|k| !is_wild(k)));
    if keys.is_empty() {
        bail!("Param file does not contain selected parameters");
    }
    let mut merged: Vec<(String, Yaml)> = vec![];
    let mut merge = |params: &Yaml| {
        if let Yaml::Hash(h) = params {
            for (k, v) in h {
                let k = key_str(k);
                match merged.iter_mut().find(|(n, _)| *n == k) {
                    Some(slot) => slot.1 = v.clone(),
                    None => merged.push((k, v.clone())),
                }
            }
        }
    };
    for k in &keys {
        let value = &file[&Yaml::String(k.clone())];
        let Yaml::Hash(h) = value else { bail!("YAML file is not a valid ROS parameter file for node {k}") };
        if let Some(params) = h.get(&Yaml::String(ROS_PARAMETERS_KEY.into())) {
            merge(params);
            continue;
        }
        // A namespace section: every child must be a node with parameters.
        for (child, v) in h {
            match v.as_hash().and_then(|n| n.get(&Yaml::String(ROS_PARAMETERS_KEY.into()))) {
                Some(params) => merge(params),
                None => bail!("YAML file is not a valid ROS parameter file for node {k}/{}", key_str(child)),
            }
        }
    }
    // Flatten nested dictionaries into dotted names (`_unpack_parameter_dict`).
    fn flatten(prefix: &str, items: &[(String, Yaml)], out: &mut Vec<(String, Yaml)>) {
        for (k, v) in items {
            let name = if prefix.is_empty() { k.clone() } else { format!("{prefix}.{k}") };
            match v {
                Yaml::Hash(h) => {
                    let inner: Vec<(String, Yaml)> = h.iter().map(|(k, v)| (k.as_str().map(String::from).unwrap_or_default(), v.clone())).collect();
                    flatten(&name, &inner, out);
                }
                other => out.push((name, other.clone())),
            }
        }
    }
    let mut out = vec![];
    flatten("", &merged, &mut out);
    Ok(out)
}

fn load(ctx: &Ctx, a: LoadArgs) -> Result<i32> {
    let node = abs_node(&a.node_name);
    ensure_node(ctx, &a.s, &node, a.include_hidden_nodes, a.timeout)?;
    let params = parameters_from_file(&a.parameter_file, !a.no_use_wildcard)?;
    let items: Vec<String> = params
        .iter()
        .map(|(name, v)| format!("{{name: '{}', value: {}}}", name.replace('\'', "''"), parameter_value_from_yaml(v, "")))
        .collect();
    let req = request(ctx, "SetParameters", &format!("{{parameters: [{}]}}", items.join(", ")))?;
    let resp = svc(ctx, &a.node_name, "SetParameters", &req, a.service_timeout).map_err(|e| match e.downcast::<SvcError>() {
        Ok(SvcError::TimedOut { node, timeout, .. }) => SvcError::TimedOut { what: "load parameter file".into(), node, timeout }.into(),
        Ok(other) => other.into(),
        Err(e) => e,
    })?;
    let results = match resp.get("results") {
        Some(Value::Array(Array::Struct(rs))) => rs.clone(),
        _ => vec![],
    };
    if results.len() != params.len() {
        bail!("Not all parameters set");
    }
    for ((name, _), r) in params.iter().zip(results.iter()) {
        let reason = r.get("reason").and_then(|v| v.as_str()).unwrap_or("");
        let suffix = if reason.is_empty() { String::new() } else { format!(": {reason}") };
        if r.get("successful") == Some(&Value::Bool(true)) {
            println(&format!("Set parameter {name} successful{suffix}"));
        } else {
            eprintln!("Set parameter {name} failed{suffix}");
        }
    }
    Ok(0)
}
