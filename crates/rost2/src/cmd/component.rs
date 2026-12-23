//! `ros2 component ...`: component types from the ament index and the
//! composition_interfaces services of component containers (`ros2component`).

use crate::StrategyArgs;
use crate::ctx::{Ctx, print, println};
use anyhow::{Result, anyhow, bail};
use clap::{Args, Subcommand};
use rost2_core::cdr;
use rost2_core::input::{InputOptions, message_from_yaml_str};
use rost2_core::value::{Struct, Value};
use rost2_dds::{Graph, names, timing};
use std::path::PathBuf;
use std::time::{Duration, Instant};

/// ament resource type listing component plugins.
const COMPONENTS_RESOURCE_TYPE: &str = "rclcpp_components";
/// `ros2component.api`: how long load/unload wait for the container's service.
const CONTAINER_SERVICE_WAIT: Duration = Duration::from_secs(5);
#[derive(Subcommand)]
pub enum ComponentCmd {
    /// Output a list of components registered in the ament index
    Types(TypesArgs),
    /// Output a list of running containers and components
    List(ListArgs),
    /// Load a component into a container node
    Load(LoadArgs),
    /// Unload a component from a container node
    Unload(UnloadArgs),
    /// Run a component into its own standalone container node
    Standalone(StandaloneArgs),
}

#[derive(Args)]
pub struct TypesArgs {
    /// Package name to look for registered components in
    package_name: Option<String>,
}

#[derive(Args)]
pub struct ListArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Name of the container node to list components from
    container_node_name: Option<String>,
    /// List found containers nodes only
    #[arg(long)]
    containers_only: bool,
    /// Maximum time to wait for listing components in seconds
    #[arg(long, value_name = "N", default_value_t = 5.0, allow_hyphen_values = true)]
    timeout: f64,
}

/// `ros2component.api.add_component_arguments`.
#[derive(Args)]
pub struct ComponentArgs {
    /// Name of the package where the component is to be found
    package_name: String,
    /// Type name of the component to be loaded
    plugin_name: String,
    /// Component node name
    #[arg(short = 'n', long)]
    node_name: Option<String>,
    /// Component node namespace
    #[arg(long)]
    node_namespace: Option<String>,
    /// Component node log level
    #[arg(long)]
    log_level: Option<String>,
    /// Component node remapping rules, in the 'from:=to' form
    #[arg(short = 'r', long = "remap-rule", allow_hyphen_values = true)]
    remap_rules: Vec<String>,
    /// Component node parameters, in the 'name:=value' form
    #[arg(short = 'p', long = "parameter", allow_hyphen_values = true)]
    parameters: Vec<String>,
    /// Extra arguments for the container, in the 'name:=value' form
    #[arg(short = 'e', long = "extra-argument", allow_hyphen_values = true)]
    extra_arguments: Vec<String>,
}

#[derive(Args)]
pub struct LoadArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Container node name to load component into
    container_node_name: String,
    #[command(flatten)]
    c: ComponentArgs,
    /// Only print component unique IDs and names
    #[arg(short = 'q', long)]
    quiet: bool,
    /// Maximum time to wait for the response in seconds (default: waits indefinitely)
    #[arg(long, value_name = "N", allow_hyphen_values = true)]
    timeout: Option<f64>,
}

#[derive(Args)]
pub struct UnloadArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Container node name to unload component from
    container_node_name: String,
    /// Unique ID of the component to be unloaded
    #[arg(required = true, allow_negative_numbers = true)]
    component_uid: Vec<String>,
    /// Only print component unique IDs
    #[arg(short = 'q', long)]
    quiet: bool,
    /// Maximum time to wait for the response in seconds (default: waits indefinitely)
    #[arg(long, value_name = "N", allow_hyphen_values = true)]
    timeout: Option<f64>,
}

#[derive(Args)]
pub struct StandaloneArgs {
    #[command(flatten)]
    s: StrategyArgs,
    #[command(flatten)]
    c: ComponentArgs,
    /// Name of the standalone container node to be run
    #[arg(short = 'c', long)]
    container_node_name: Option<String>,
}

pub fn run(ctx: &Ctx, cmd: ComponentCmd) -> Result<i32> {
    match cmd {
        ComponentCmd::Types(a) => types(ctx, a),
        ComponentCmd::List(a) => list(ctx, a),
        ComponentCmd::Load(a) => load(ctx, a),
        ComponentCmd::Unload(a) => unload(ctx, a),
        ComponentCmd::Standalone(a) => standalone(ctx, a),
    }
}

// ---------------------------------------------------------------- types

/// `ament_index_python.get_resources`: resource names in directory order
/// (`os.listdir`, unsorted), first prefix wins, sub-directories and dotfiles skipped.
fn resources_in_dir_order(prefixes: &[PathBuf], resource_type: &str) -> Vec<(String, PathBuf)> {
    let mut out: Vec<(String, PathBuf)> = vec![];
    for prefix in prefixes {
        let dir = prefix.join("share/ament_index/resource_index").join(resource_type);
        let Ok(rd) = std::fs::read_dir(&dir) else { continue };
        for e in rd.flatten() {
            let name = e.file_name().to_string_lossy().into_owned();
            if name.starts_with('.') || e.path().is_dir() || out.iter().any(|(n, _)| *n == name) {
                continue;
            }
            out.push((name, prefix.clone()));
        }
    }
    out
}

/// Python `str.splitlines()` (no trailing empty element).
fn splitlines(s: &str) -> Vec<&str> {
    let mut v: Vec<&str> = s.split('\n').map(|l| l.strip_suffix('\r').unwrap_or(l)).collect();
    if s.ends_with('\n') || s.is_empty() {
        v.pop();
    }
    v
}

/// `get_package_component_types`: first `;` field of each line.
fn component_types(ctx: &Ctx, pkg: &str) -> Vec<String> {
    match ctx.registry().index.resource(COMPONENTS_RESOURCE_TYPE, pkg) {
        Some((_, content)) => splitlines(&content).iter().map(|l| l.split(';').next().unwrap_or("").to_string()).collect(),
        None => vec![],
    }
}

/// Python `print(*items, sep='\n')`: one line per item, a bare newline if empty.
fn print_lines(items: &[String]) {
    println(&items.join("\n"));
}

fn types(ctx: &Ctx, a: TypesArgs) -> Result<i32> {
    let idx = &ctx.registry().index;
    match a.package_name {
        Some(pkg) => {
            if idx.package_prefix(&pkg).is_none() {
                bail!("Unable to find package '{pkg}'");
            }
            print_lines(&component_types(ctx, &pkg));
        }
        None => {
            let mut out = String::new();
            for (pkg, _) in resources_in_dir_order(&idx.prefixes, COMPONENTS_RESOURCE_TYPE) {
                let types: Vec<String> = component_types(ctx, &pkg).into_iter().map(|t| format!("  {t}")).collect();
                out.push_str(&format!("{pkg}\n{}\n", types.join("\n")));
            }
            print(&out);
        }
    }
    Ok(0)
}

// ------------------------------------------------------------ containers

/// `find_container_node_names`: non-hidden nodes serving `*_container/load_node`,
/// `*_container/unload_node` and `*_container/list_nodes` with the
/// composition_interfaces types (graph order, duplicates kept).
fn find_containers(g: &Graph) -> Vec<String> {
    let required = [
        ("_container/load_node", "composition_interfaces/srv/LoadNode"),
        ("_container/unload_node", "composition_interfaces/srv/UnloadNode"),
        ("_container/list_nodes", "composition_interfaces/srv/ListNodes"),
    ];
    g.node_names(false)
        .into_iter()
        .filter(|n| {
            let Some(ni) = g.node_interfaces(n) else { return false };
            required.iter().all(|(suffix, ty)| ni.service_servers.iter().any(|(s, t)| s.ends_with(suffix) && t.contains(*ty)))
        })
        .collect()
}

fn containers(ctx: &Ctx, s: &StrategyArgs) -> Result<Vec<String>> {
    Ok(find_containers(&ctx.graph(&s.graph_opts())?))
}

fn request(ctx: &Ctx, srv: &str, yaml: &str) -> Result<Struct> {
    let schema = ctx.registry().resolve(&format!("composition_interfaces/srv/{srv}_Request"))?;
    message_from_yaml_str(&schema, yaml, &InputOptions::default())
}

fn response(ctx: &Ctx, srv: &str, bytes: &[u8]) -> Result<Struct> {
    let schema = ctx.registry().resolve(&format!("composition_interfaces/srv/{srv}_Response"))?;
    Ok(cdr::decode(&schema, bytes)?)
}

fn str_field(s: &Struct, name: &str) -> String {
    s.get(name).and_then(Value::as_str).unwrap_or("").to_string()
}

fn u64_field(s: &Struct, name: &str) -> u64 {
    s.get(name).and_then(Value::as_i128).unwrap_or(0) as u64
}

/// `(unique_id, full_node_name)` of the components in a container, or the
/// reason the `list_nodes` call failed, within `deadline`.
fn list_components(ctx: &Ctx, container: &str, deadline: Option<Instant>) -> Result<std::result::Result<Vec<(u64, String)>, &'static str>> {
    let srv_type = "composition_interfaces/srv/ListNodes";
    let mut client = ctx.service_client(&format!("{}/_container/list_nodes", names::expand(container)), srv_type)?;
    if !client.wait_for_service(ctx, deadline.map(|d| d.saturating_duration_since(Instant::now())))? {
        return Ok(Err("No 'list_nodes' service found"));
    }
    let pending = client.send(&cdr::encode(&request(ctx, "ListNodes", "{}")?)?)?;
    let bytes = loop {
        if let Some(b) = client.try_reply(&pending)? {
            break b;
        }
        if deadline.is_some_and(|d| Instant::now() >= d) {
            return Ok(Err("No 'list_nodes' service response"));
        }
        std::thread::sleep(timing::SERVICE_REPLY_POLL);
    };
    let resp = response(ctx, "ListNodes", &bytes)?;
    let ids: Vec<u64> = match resp.get("unique_ids") {
        Some(Value::Array(a)) => a.iter().map(|v| v.as_i128().unwrap_or(0) as u64).collect(),
        _ => vec![],
    };
    let names: Vec<String> = match resp.get("full_node_names") {
        Some(Value::Array(a)) => a.iter().map(|v| v.as_str().unwrap_or("").to_string()).collect(),
        _ => vec![],
    };
    Ok(Ok(ids.into_iter().zip(names).collect()))
}

fn list(ctx: &Ctx, a: ListArgs) -> Result<i32> {
    let found = containers(ctx, &a.s)?;
    // one deadline for all containers; a negative timeout waits forever
    let deadline = Duration::try_from_secs_f64(a.timeout).ok().and_then(|t| Instant::now().checked_add(t));
    if let Some(c) = &a.container_node_name {
        if !found.contains(c) {
            bail!("Unable to find container node '{c}'");
        }
        if !a.containers_only {
            match list_components(ctx, c, deadline)? {
                Err(reason) => bail!("{reason} when listing components in {c}"),
                Ok(comps) if !comps.is_empty() => {
                    print_lines(&comps.iter().map(|(uid, name)| format!("{uid}  {name}")).collect::<Vec<_>>())
                }
                Ok(_) => {}
            }
        }
        return Ok(0);
    }
    // Results are a dict keyed by container name: duplicates collapse.
    let mut seen = std::collections::BTreeSet::new();
    for c in found.into_iter().filter(|c| seen.insert(c.clone())) {
        // Python queries every container even with --containers-only.
        let r = list_components(ctx, &c, deadline)?;
        println(&c);
        if a.containers_only {
            continue;
        }
        match r {
            Err(reason) => println(&format!("{reason} when listing components")),
            Ok(comps) if !comps.is_empty() => {
                print_lines(&comps.iter().map(|(uid, name)| format!("  {uid}  {name}")).collect::<Vec<_>>())
            }
            Ok(_) => {}
        }
    }
    Ok(0)
}

// ------------------------------------------------------------------ load

/// Single-quoted YAML scalar.
fn quote(s: &str) -> String {
    serde_json::Value::from(s).to_string() // a YAML double-quoted string
}

/// `name:=value` arguments as rcl_interfaces/msg/Parameter YAML, typed like
/// `rclpy.parameter.get_parameter_value`.
fn parameters_yaml(args: &[String]) -> String {
    let items: Vec<String> = args
        .iter()
        .map(|a| {
            let (name, value) = a.split_once(":=").unwrap_or((a.as_str(), ""));
            format!("{{name: {}, value: {}}}", quote(name), crate::cmd::param::parameter_value_yaml(value))
        })
        .collect();
    format!("[{}]", items.join(", "))
}

/// Python `str.capitalize()`.
fn capitalize(s: &str) -> String {
    let mut c = s.chars();
    match c.next() {
        Some(f) => f.to_uppercase().chain(c.flat_map(char::to_lowercase)).collect(),
        None => String::new(),
    }
}

/// `--log-level`: a number of rcl_interfaces/msg/Log or its name.
fn log_level(s: &str) -> Result<u8> {
    match s.to_ascii_lowercase().as_str() {
        "debug" => Ok(10),
        "info" => Ok(20),
        "warn" | "warning" => Ok(30),
        "error" => Ok(40),
        "fatal" => Ok(50),
        n => n.parse().map_err(|_| anyhow::anyhow!("Invalid log level '{s}': use debug, info, warn, error, fatal or a number up to 255")),
    }
}

/// `load_component_into_container`: `(unique_id, full_node_name)`, or `None`
/// when `stop()` turned true while waiting for the reply.
fn load_into(ctx: &Ctx, container: &str, c: &ComponentArgs, timeout: Option<f64>, stop: &dyn Fn() -> bool) -> Result<Option<(u64, String)>> {
    let srv_type = "composition_interfaces/srv/LoadNode";
    let mut client = ctx.service_client(&format!("{}/_container/load_node", names::expand(container)), srv_type)?;
    if !client.wait_for_service(ctx, Some(CONTAINER_SERVICE_WAIT))? {
        bail!("No 'load_node' service found for '{container}' container");
    }
    // ros2component puts the text into the uint8 field and crashes.
    let log_level = c.log_level.as_deref().map(log_level).transpose()?;
    let mut yaml = format!("{{package_name: {}, plugin_name: {}", quote(&c.package_name), quote(&c.plugin_name));
    if let Some(n) = &c.node_name {
        yaml.push_str(&format!(", node_name: {}", quote(n)));
    }
    if let Some(n) = &c.node_namespace {
        yaml.push_str(&format!(", node_namespace: {}", quote(n)));
    }
    if let Some(l) = log_level {
        yaml.push_str(&format!(", log_level: {l}"));
    }
    let remaps: Vec<String> = c.remap_rules.iter().map(|r| quote(r)).collect();
    yaml.push_str(&format!(", remap_rules: [{}]", remaps.join(", ")));
    yaml.push_str(&format!(", parameters: {}", parameters_yaml(&c.parameters)));
    yaml.push_str(&format!(", extra_arguments: {}}}", parameters_yaml(&c.extra_arguments)));
    let req = request(ctx, "LoadNode", &yaml)?;
    // Like ros2component, wait for the reply as long as it takes.
    let timeout = timeout.filter(|t| *t >= 0.0);
    let start = Instant::now();
    let pending = client.send(&cdr::encode(&req)?)?;
    let bytes = loop {
        if let Some(b) = client.try_reply(&pending)? {
            break b;
        }
        if stop() {
            return Ok(None);
        }
        if timeout.is_some_and(|t| start.elapsed().as_secs_f64() >= t) {
            bail!(
                "Timed out waiting for load_node response from {} container (timeout: {})",
                rost2_core::format::py::str_repr(container),
                crate::cmd::service::py_seconds(timeout)
            );
        }
        std::thread::sleep(timing::SERVICE_REPLY_POLL);
    };
    let resp = response(ctx, "LoadNode", &bytes)?;
    if resp.get("success") != Some(&Value::Bool(true)) {
        bail!("Failed to load component: {}", capitalize(&str_field(&resp, "error_message")));
    }
    Ok(Some((u64_field(&resp, "unique_id"), str_field(&resp, "full_node_name"))))
}

fn load(ctx: &Ctx, a: LoadArgs) -> Result<i32> {
    if !containers(ctx, &a.s)?.contains(&a.container_node_name) {
        bail!("Unable to find container node '{}'", a.container_node_name);
    }
    let Some((uid, name)) = load_into(ctx, &a.container_node_name, &a.c, a.timeout, &|| false)? else {
        unreachable!("load_into only stops when asked to")
    };
    if a.quiet {
        println(&format!("{uid}  {name}"));
    } else {
        println(&format!("Loaded component {uid} into '{}' container node as '{name}'", a.container_node_name));
    }
    Ok(0)
}

// ---------------------------------------------------------------- unload

/// Python `int(text)`: `Some(Ok(u))` for 0..=u64::MAX, `Some(Err(()))` for
/// valid integers outside that range, `None` when not an integer at all.
fn py_int(text: &str) -> Option<std::result::Result<u64, ()>> {
    let t = text.trim();
    let (neg, digits) = match t.as_bytes().first() {
        Some(b'-') => (true, &t[1..]),
        Some(b'+') => (false, &t[1..]),
        _ => (false, t),
    };
    let ok_underscores = !digits.starts_with('_') && !digits.ends_with('_') && !digits.contains("__");
    if digits.is_empty() || !ok_underscores || !digits.chars().all(|c| c.is_ascii_digit() || c == '_') {
        return None;
    }
    let clean: String = digits.chars().filter(|c| *c != '_').collect();
    if neg && clean.chars().any(|c| c != '0') {
        return Some(Err(()));
    }
    Some(clean.parse::<u64>().map_err(|_| ()))
}

fn unload(ctx: &Ctx, a: UnloadArgs) -> Result<i32> {
    // argparse `type=int` rejects bad values before anything else runs.
    let mut uids = vec![];
    for u in &a.component_uid {
        match py_int(u) {
            Some(v) => uids.push(v),
            None => {
                eprintln!("usage: ros2 component unload [-h] [--spin-time SPIN_TIME] [-s] [--no-daemon] [-q]");
                eprintln!("                             container_node_name component_uid [component_uid ...]");
                eprintln!("ros2 component unload: error: argument component_uid: invalid int value: '{u}'");
                return Ok(2);
            }
        }
    }
    let container = &a.container_node_name;
    if !containers(ctx, &a.s)?.contains(container) {
        bail!("Unable to find container node '{container}'");
    }
    let srv_type = "composition_interfaces/srv/UnloadNode";
    let mut client = ctx.service_client(&format!("{}/_container/unload_node", names::expand(container)), srv_type)?;
    if !client.wait_for_service(ctx, Some(CONTAINER_SERVICE_WAIT))? {
        bail!("No 'unload_node' service found for '{container}' container");
    }
    for uid in uids {
        let Ok(uid) = uid else {
            // Out of uint64 range: rclpy fails converting the request.
            bail!(
                "OverflowError: can't convert int to uint64\n\nSystemError: <built-in method send_request of PyCapsule object> returned a result with an exception set"
            );
        };
        let Some(bytes) = client.call_within(&cdr::encode(&request(ctx, "UnloadNode", &format!("{{unique_id: {uid}}}"))?)?, a.timeout)? else {
            bail!(
                "Timed out waiting for unload_node response from {} container (timeout: {})",
                rost2_core::format::py::str_repr(container),
                crate::cmd::service::py_seconds(a.timeout)
            );
        };
        let resp = response(ctx, "UnloadNode", &bytes)?;
        if resp.get("success") != Some(&Value::Bool(true)) {
            bail!(
                "Failed to unload component {uid} from '{container}' container node\n    {}",
                capitalize(&str_field(&resp, "error_message"))
            );
        }
        if a.quiet {
            println(&uid.to_string());
        } else {
            println(&format!("Unloaded component {uid} from '{container}' container node"));
        }
    }
    Ok(0)
}

// ------------------------------------------------------------ standalone

/// `ros2pkg.api.get_executable_paths`: top-down walk, sorted names per
/// directory, dot-directories skipped.
fn executable_paths(prefix: &std::path::Path, pkg: &str) -> Vec<PathBuf> {
    use std::os::unix::fs::PermissionsExt;
    fn walk(dir: &std::path::Path, out: &mut Vec<PathBuf>) {
        let Ok(rd) = std::fs::read_dir(dir) else { return };
        let mut files = vec![];
        let mut dirs = vec![];
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                if !e.file_name().to_string_lossy().starts_with('.') {
                    dirs.push(p);
                }
            } else {
                files.push(p);
            }
        }
        files.sort();
        dirs.sort();
        for f in files {
            if std::fs::metadata(&f).is_ok_and(|m| m.permissions().mode() & 0o111 != 0) {
                out.push(f);
            }
        }
        for d in dirs {
            walk(&d, out);
        }
    }
    let mut out = vec![];
    walk(&prefix.join("lib").join(pkg), &mut out);
    out
}

/// 12 hex digits, like `uuid.uuid4().hex[:12]`.
fn random_suffix() -> String {
    crate::ctx::random_bytes::<6>().iter().map(|b| format!("{b:02x}")).collect()
}

fn standalone(ctx: &Ctx, a: StandaloneArgs) -> Result<i32> {
    let container = a.container_node_name.clone().unwrap_or_else(|| format!("standalone_container_{}", random_suffix()));
    let pkg = "rclcpp_components";
    let prefix = ctx.registry().index.package_prefix(pkg).ok_or_else(|| anyhow!("Package '{pkg}' not found"))?;
    let exe = executable_paths(&prefix, pkg)
        .into_iter()
        .find(|p| p.to_string_lossy().contains("component_container"))
        .ok_or_else(|| anyhow!("No component container node found!"))?;
    let child = std::process::Command::new(&exe)
        .args(["--ros-args", "-r", &format!("__node:={container}")])
        .spawn()
        .map_err(|e| anyhow!("failed to execute {}: {e}", exe.display()))?;
    // Ctrl-C reaches the container through the process group. While the load
    // is pending it ends rost2 like the KeyboardInterrupt ends ros2component
    // (exit code SIGINT = 2); afterwards rost2 keeps waiting for the container.
    use std::sync::atomic::{AtomicBool, Ordering};
    let interrupted = std::sync::Arc::new(AtomicBool::new(false));
    let flag = interrupted.clone();
    let _ = ctrlc::set_handler(move || flag.store(true, Ordering::SeqCst));
    let child = std::cell::RefCell::new(child);
    let exited = std::cell::Cell::new(None);
    let stop = || {
        if interrupted.load(Ordering::SeqCst) {
            return true;
        }
        // A container that died will never answer.
        if let Ok(Some(st)) = child.borrow_mut().try_wait() {
            exited.set(Some(st));
            return true;
        }
        false
    };
    match load_into(ctx, &container, &a.c, None, &stop) {
        Err(e) => {
            println(&format!("{e}, interrupting container node"));
            // SAFETY: plain kill(2) on our own child's pid.
            unsafe {
                libc_kill(child.borrow().id() as i32, 2);
            }
        }
        Ok(None) if exited.get().is_none() => return Ok(2),
        Ok(_) => {}
    }
    let status = match exited.get() {
        Some(st) => st,
        None => child.borrow_mut().wait()?,
    };
    use std::os::unix::process::ExitStatusExt;
    // Python exits with `returncode`: negative for a signal, i.e. 256 - signo.
    Ok(match (status.code(), status.signal()) {
        (Some(c), _) => c,
        (None, Some(sig)) => (256 - sig) & 0xff,
        _ => 1,
    })
}

unsafe extern "C" {
    #[link_name = "kill"]
    fn libc_kill(pid: i32, sig: i32) -> i32;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn python_int_parsing() {
        assert_eq!(py_int("5"), Some(Ok(5)));
        assert_eq!(py_int(" 1_000 "), Some(Ok(1000)));
        assert_eq!(py_int("+7"), Some(Ok(7)));
        assert_eq!(py_int("-0"), Some(Ok(0)));
        assert_eq!(py_int("-3"), Some(Err(())));
        assert_eq!(py_int("99999999999999999999999"), Some(Err(())));
        assert_eq!(py_int("0x5"), None);
        assert_eq!(py_int("1__0"), None);
        assert_eq!(py_int(""), None);
    }

    #[test]
    fn python_str_helpers() {
        assert_eq!(capitalize("no node found with id: 7"), "No node found with id: 7");
        assert_eq!(capitalize("Could NOT find"), "Could not find");
        assert_eq!(splitlines("a;b\nc;d\n"), vec!["a;b", "c;d"]);
        assert_eq!(splitlines("a\n\nb"), vec!["a", "", "b"]);
        assert!(splitlines("").is_empty());
    }

    #[test]
    fn parameter_arguments() {
        assert_eq!(
            parameters_yaml(&["a:=1".into(), "b:=x".into()]),
            r#"[{name: "a", value: {type: 2, integer_value: 1}}, {name: "b", value: {type: 4, string_value: "x"}}]"#
        );
    }
}
