//! Frontend entity -> action conversion (the `parse` classmethods exposed
//! with `@expose_action`).

use super::subst_parser::{parse_substitution, replace_escaped};
use super::{AttrValue, FEntity};
use crate::action::*;
use crate::params::{PValue, ParamEntry, VType};
use crate::subst::{Subs, Subst, shlex_split, text};
use crate::val::Val;
use crate::{Result, fail};
use std::rc::Rc;

/// `Parser.parse_description(root)`.
pub fn parse_description(root: &FEntity) -> Result<Rc<LaunchDescription>> {
    if root.type_name != "launch" {
        fail!("Expected 'launch' as root tag");
    }
    let deprecated = root.attr_opt("deprecated")?;
    let mut actions = vec![];
    for c in root.children()? {
        actions.push(Entity::Action(parse_action(&c)?));
    }
    Ok(Rc::new(LaunchDescription { entities: std::cell::RefCell::new(actions), deprecated, py: None }))
}

fn ps(s: &str) -> Result<Subs> {
    parse_substitution(s)
}

/// `Action.parse`: if/unless.
fn condition(e: &FEntity) -> Result<Option<Condition>> {
    let ifc = e.attr_opt("if")?;
    let unless = e.attr_opt("unless")?;
    match (ifc, unless) {
        (Some(_), Some(_)) => fail!("if and unless conditions can't be used simultaneously"),
        (Some(i), None) => Ok(Some(Condition::If(ps(&i)?))),
        (None, Some(u)) => Ok(Some(Condition::Unless(ps(&u)?))),
        (None, None) => Ok(None),
    }
}

/// `parse_if_substitutions` of a typed attribute value.
fn typed(v: AttrValue) -> Result<Typed> {
    Ok(match v {
        AttrValue::Str(s) => {
            let subs = ps(&s)?;
            match subs.as_slice() {
                [Subst::Text(t)] => Typed::Lit(Val::Str(t.clone())),
                _ => Typed::Subs(subs),
            }
        }
        AttrValue::Val(Val::List(items)) => {
            let mut out = vec![];
            for i in items {
                out.push(typed(match i {
                    Val::Str(s) => AttrValue::Str(s),
                    v => AttrValue::Val(v),
                })?);
            }
            Typed::List(out)
        }
        AttrValue::Val(v) => Typed::Lit(v),
        AttrValue::Entities(_) => fail!("unexpected entities"),
    })
}

/// A typed literal that is still a string must come from a substitution (e.g.
/// `respawn="$(var r)"`); normalise `Lit(Str)` back into substitutions.
fn typed_subs(t: Typed) -> Typed {
    match t {
        Typed::Lit(Val::Str(s)) => Typed::Subs(text(s)),
        o => o,
    }
}

pub fn parse_action(e: &FEntity) -> Result<Rc<Action>> {
    let a = parse_action_inner(e)?;
    e.assert_parsed()?;
    Ok(a)
}

fn parse_action_inner(e: &FEntity) -> Result<Rc<Action>> {
    let t = e.type_name.as_str();
    let kind = match t {
        "arg" | "bool_arg" => {
            let cond = condition(e)?;
            let name = replace_escaped(&e.attr("name")?);
            let default = match e.attr_opt("default")? {
                Some(d) => Some(ps(&d)?),
                None => None,
            };
            let description = e.attr_opt("description")?.map(|d| replace_escaped(&d));
            let choices = match e.attr_entities("choice", true)? {
                Some(cs) => {
                    let mut v = vec![];
                    for c in cs {
                        v.push(replace_escaped(&c.attr("value")?));
                    }
                    Some(v)
                }
                None => None,
            };
            let boolean = t == "bool_arg";
            let choices = match (boolean, choices) {
                (true, Some(_)) => fail!("Cannot specify choices for bool_arg"),
                (true, None) => Some(BOOL_CHOICES.iter().map(|s| s.to_string()).collect()),
                (false, c) => c,
            };
            let mut arg = DeclareArg::new(name, default, description, choices)?;
            arg.boolean = boolean;
            return Ok(Action::with_condition(Kind::DeclareArg(arg), cond));
        }
        "let" => {
            let name = ps(&e.attr("name")?)?;
            let value = ps(&e.attr("value")?)?;
            return Ok(Action::with_condition(Kind::SetLaunchConfig { name, value }, condition(e)?));
        }
        "executable" => {
            let cond = condition(e)?;
            let mut x = Exec::new(vec![]);
            parse_exec_common(e, &mut x, &[])?;
            return Ok(Action::with_condition(Kind::Exec(x), cond));
        }
        "node" | "lifecycle_node" | "node_container" => {
            let cond = condition(e)?;
            let x = parse_node(e, t)?;
            return Ok(Action::with_condition(Kind::Exec(x), cond));
        }
        "group" => {
            let cond = condition(e)?;
            let scoped = e.attr_bool("scoped")?.unwrap_or(true);
            let forwarding = e.attr_bool("forwarding")?.unwrap_or(true);
            let keeps = keep_list(e)?;
            let mut actions = vec![];
            for c in e.children()? {
                if c.type_name != "keep" {
                    actions.push(Entity::Action(parse_action(&c)?));
                }
            }
            return Ok(Action::with_condition(
                Kind::Group(Group { actions, scoped, forwarding, launch_configurations: keeps.unwrap_or_default(), cached: Default::default() }),
                cond,
            ));
        }
        "include" => {
            let cond = condition(e)?;
            let file = ps(&e.attr("file")?)?;
            let mut args = vec![];
            for tag in ["arg", "let"] {
                if let Some(list) = e.attr_entities(tag, true)? {
                    for a in list {
                        args.push((ps(&a.attr("name")?)?, ps(&a.attr("value")?)?));
                        a.assert_parsed()?;
                    }
                }
            }
            return Ok(Action::with_condition(Kind::Include(Include { source: any_source(file), launch_arguments: args }), cond));
        }
        "log" => {
            let cond = condition(e)?;
            let msg = ps(&e.attr("message")?)?;
            let level = match e.attr_opt("level")? {
                Some(l) => ps(&l)?,
                None => {
                    warn_log_without_level();
                    text("INFO")
                }
            };
            Action::with_condition(Kind::Log { msg, level, class: "Log" }, cond)
        }
        "log_info" | "log_warning" | "log_debug" | "log_error" => {
            let cond = condition(e)?;
            let (class, level) = match t {
                "log_info" => ("LogInfo", "INFO"),
                "log_warning" => ("LogWarning", "WARNING"),
                "log_debug" => ("LogDebug", "DEBUG"),
                _ => ("LogError", "ERROR"),
            };
            Action::with_condition(Kind::Log { msg: ps(&e.attr("message")?)?, level: text(level), class }, cond)
        }
        "for_each" => {
            let cond = condition(e)?;
            let values = ps(&e.attr("values")?)?;
            Action::with_condition(Kind::ForEach { values, body: loop_body(e)?, index: None }, cond)
        }
        "for" => {
            let cond = condition(e)?;
            let len = ps(&e.attr("len")?)?;
            let name = e.attr("name")?;
            Action::with_condition(Kind::ForLoop { len, name, body: loop_body(e)? }, cond)
        }
        "rep_env" => {
            let cond = condition(e)?;
            let mut env = vec![];
            for v in e.attr_entities("env", true)?.unwrap_or_default() {
                env.push((ps(&v.attr("name")?)?, ps(&v.attr("value")?)?));
                v.assert_parsed()?;
            }
            Action::with_condition(Kind::ReplaceEnv(env), cond)
        }
        "push-ros-namespace" | "push_ros_namespace" => {
            let cond = condition(e)?;
            Action::with_condition(Kind::PushRosNamespace(ps(&e.attr("namespace")?)?), cond)
        }
        "reset_env" => Action::with_condition(Kind::ResetEnv, condition(e)?),
        "reset" => {
            let cond = condition(e)?;
            Action::with_condition(Kind::ResetLC(keep_list(e)?), cond)
        }
        "set_env" => {
            let cond = condition(e)?;
            Action::with_condition(Kind::SetEnv { name: ps(&e.attr("name")?)?, value: ps(&e.attr("value")?)? }, cond)
        }
        "unset_env" => {
            let cond = condition(e)?;
            Action::with_condition(Kind::UnsetEnv { name: ps(&e.attr("name")?)? }, cond)
        }
        "append_env" => {
            let cond = condition(e)?;
            let name = ps(&e.attr("name")?)?;
            let value = ps(&e.attr("value")?)?;
            let prepend = match e.attr_typed("prepend", "bool", true)? {
                Some(v) => typed_subs(typed(v)?),
                None => Typed::Lit(Val::Bool(false)),
            };
            let separator = match e.attr_opt("separator")? {
                Some(s) => ps(&s)?,
                None => text(":"),
            };
            Action::with_condition(Kind::AppendEnv { name, value, prepend, separator }, cond)
        }
        "set_parameter" => {
            let cond = condition(e)?;
            let name = ps(&e.attr("name")?)?;
            let value = ps(&e.attr("value")?)?;
            Action::with_condition(Kind::SetParameter { name, value: PValue::Subs(value) }, cond)
        }
        "set_parameters_from_file" => {
            let cond = condition(e)?;
            Action::with_condition(Kind::SetParametersFromFile(ps(&e.attr("filename")?)?), cond)
        }
        "set_remap" => {
            let cond = condition(e)?;
            Action::with_condition(Kind::SetRemap { src: ps(&e.attr("from")?)?, dst: ps(&e.attr("to")?)? }, cond)
        }
        "set_use_sim_time" => {
            let cond = condition(e)?;
            let v = match e.attr_typed("value", "bool", false)? {
                Some(v) => typed(v)?,
                None => fail!("Attribute 'value' of type '<class 'bool'>' not found in Entity 'set_use_sim_time'"),
            };
            Action::with_condition(Kind::SetUseSimTime(v), cond)
        }
        "set_ros_log_dir" => {
            let cond = condition(e)?;
            Action::with_condition(Kind::SetRosLogDir(ps(&e.attr("new_log_dir")?)?), cond)
        }
        "shutdown" => {
            let cond = condition(e)?;
            let reason = match e.attr_opt("reason")? {
                Some(r) if !r.is_empty() => ps(&r)?,
                _ => text("reason not given"),
            };
            Action::with_condition(Kind::Shutdown { reason }, cond)
        }
        "timer" | "ros_timer" => {
            let cond = condition(e)?;
            let period = match e.attr_typed("period", "float", true)? {
                Some(v) => typed_subs(typed(v)?),
                None => fail!("Attribute 'period' of type '<class 'float'>' not found in Entity '{}'", t),
            };
            let mut actions = vec![];
            for c in e.children()? {
                actions.push(Entity::Action(parse_action(&c)?));
            }
            let cancel_on_shutdown = match e.attr_typed("cancel_on_shutdown", "bool", true)? {
                Some(v) => typed_subs(typed(v)?),
                None => Typed::Lit(Val::Bool(true)),
            };
            Action::with_condition(Kind::Timer(Timer { period, actions, cancel_on_shutdown, state: Default::default() }), cond)
        }
        "load_composable_node" => {
            let cond = condition(e)?;
            let target = ps(&e.attr("target")?)?;
            let Some(nodes) = composable_nodes(e)?.filter(|n| !n.is_empty()) else {
                fail!("Must provide at least one composable_node or composable_lifecycle_node");
            };
            Action::with_condition(Kind::LoadComposableNodes { nodes, target: LoadTarget::Subs(target) }, cond)
        }
        _ => fail!("Unrecognized entity of the type: {}", t),
    };
    Ok(kind)
}

const BOOL_CHOICES: [&str; 6] = ["true", "false", "True", "False", "TRUE", "FALSE"];

/// The children of `<for>` / `<for_each>`: parsed once now (errors surface at
/// load time) and again for every iteration, which needs its own copies.
fn loop_body(e: &FEntity) -> Result<LoopBody> {
    let children = e.children()?;
    let parse = move || children.iter().map(|c| Ok(Entity::Action(parse_action(c)?))).collect::<Result<Vec<_>>>();
    parse()?;
    Ok(Rc::new(parse))
}

/// Python's `warnings.warn` of a `<log>` without a level, attributed to
/// launch's `expose.py` and shown once per process.
fn warn_log_without_level() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        eprintln!(
            "{}/launch/frontend/expose.py:108: UserWarning: The action log now expects a log level. Either provide one or switch to using the log_info action\n  ret = found_parse_method(entity, parser)",
            launch_site_packages()
        );
    });
}

/// Where the sourced distro's `launch` Python package is installed.
fn launch_site_packages() -> String {
    let pp = std::env::var_os("PYTHONPATH").unwrap_or_default();
    std::env::split_paths(&pp)
        .find(|d| d.join("launch/frontend/expose.py").is_file())
        .map(|d| d.display().to_string())
        .unwrap_or_else(|| format!("/opt/ros/{}/lib/python3.14/site-packages", std::env::var("ROS_DISTRO").unwrap_or_else(|_| "lyrical".into())))
}

fn keep_list(e: &FEntity) -> Result<Option<Vec<(Subs, Subs)>>> {
    match e.attr_entities("keep", true)? {
        Some(keeps) => {
            let mut v = vec![];
            for k in keeps {
                v.push((ps(&k.attr("name")?)?, ps(&k.attr("value")?)?));
                k.assert_parsed()?;
            }
            Ok(Some(v))
        }
        None => Ok(None),
    }
}

pub fn any_source(location: Subs) -> LaunchSource {
    LaunchSource { location, kind: "any", preloaded: None, expanded: Default::default(), loaded: Default::default() }
}

/// `ExecuteProcess._parse_cmdline`.
pub fn parse_cmdline(cmd: &str) -> Result<Vec<Subs>> {
    let mut result: Vec<Subs> = vec![];
    let mut arg: Subs = vec![];
    for sub in parse_substitution(cmd)? {
        if let Subst::Text(t) = &sub {
            let tokens = shlex_split(t).map_err(crate::LaunchError::msg)?;
            if tokens.is_empty() {
                result.push(std::mem::take(&mut arg));
                continue;
            }
            if t.starts_with(char::is_whitespace) && !arg.is_empty() {
                result.push(std::mem::take(&mut arg));
            }
            arg.push(Subst::Text(tokens[0].clone()));
            if tokens.len() > 1 {
                result.push(std::mem::take(&mut arg));
                arg.push(Subst::Text(tokens[tokens.len() - 1].clone()));
            }
            if tokens.len() > 2 {
                for x in &tokens[1..tokens.len() - 1] {
                    result.push(vec![Subst::Text(x.clone())]);
                }
            }
            if t.ends_with(char::is_whitespace) {
                result.push(std::mem::take(&mut arg));
            }
        } else {
            arg.push(sub);
        }
    }
    if !arg.is_empty() {
        result.push(arg);
    }
    Ok(result)
}

/// `ExecuteProcess.parse(entity, parser, ignore)`.
fn parse_exec_common(e: &FEntity, x: &mut Exec, ignore: &[&str]) -> Result<()> {
    if !ignore.contains(&"cmd") {
        *x.cmd.borrow_mut() = parse_cmdline(&e.attr("cmd")?)?;
    }
    if let Some(c) = e.attr_opt("cwd")? {
        x.cwd = Some(ps(&c)?);
    }
    if !ignore.contains(&"name")
        && let Some(n) = e.attr_opt("name")?
    {
        x.name = Some(ps(&n)?);
    }
    if let Some(oe) = e.attr_opt("on_exit")? {
        if oe == "shutdown" {
            x.on_exit = OnExit::Entities(vec![Entity::Action(Action::new(Kind::Shutdown { reason: text("reason not given") }))]);
        } else {
            fail!("Attribute on_exit of Entity node expected to be shutdown but got `{}`Other on_exit actions not yet supported", oe);
        }
    }
    if let Some(p) = e.attr_opt("launch-prefix")? {
        x.prefix = Some(ps(&p)?);
    }
    if let Some(o) = e.attr_opt("output")? {
        x.output = Output::Subs(ps(&o)?);
    }
    if let Some(r) = e.attr_opt("respawn")? {
        x.respawn = Typed::Subs(ps(&r)?);
    }
    if let Some(r) = e.attr_int("respawn_max_retries")? {
        x.respawn_max_retries = r;
    }
    if let Some(d) = e.attr_float("respawn_delay")? {
        if d < 0.0 {
            fail!("Attribute respawn_delay of Entity node expected to be a non-negative value but got `{}`", crate::val::Val::Float(d).py_repr());
        }
        x.respawn_delay = Some(d);
    }
    if let Some(d) = e.attr_float("sigkill_timeout")? {
        if d < 0.0 {
            fail!("Attribute sigkill_timeout of Entity node expected to be a non-negative value but got `{}`", crate::val::Val::Float(d).py_repr());
        }
        x.sigkill_timeout = text(crate::val::Val::Float(d).py_repr());
    }
    if let Some(d) = e.attr_float("sigterm_timeout")? {
        if d < 0.0 {
            fail!("Attribute sigterm_timeout of Entity node expected to be a non-negative value but got `{}`", crate::val::Val::Float(d).py_repr());
        }
        x.sigterm_timeout = text(crate::val::Val::Float(d).py_repr());
    }
    if let Some(s) = e.attr_bool("shell")? {
        x.shell = s;
    }
    if let Some(s) = e.attr_bool("emulate_tty")? {
        x.emulate_tty = s;
    }
    if let Some(envs) = e.attr_entities("env", true)? {
        let mut v = vec![];
        for en in &envs {
            v.push((ps(&en.attr("name")?)?, ps(&en.attr("value")?)?));
        }
        for en in &envs {
            en.assert_parsed()?;
        }
        x.additional_env = Some(dedup_env(v));
    }
    Ok(())
}

/// The frontend builds `additional_env` as a dict keyed by substitution tuples.
fn dedup_env(v: Vec<(Subs, Subs)>) -> Vec<(Subs, Subs)> {
    v
}

/// `Node.parse` / `LifecycleNode.parse` / `ComposableNodeContainer.parse`.
fn parse_node(e: &FEntity, tag: &str) -> Result<Exec> {
    let mut x = Exec::new(vec![]);
    parse_exec_common(e, &mut x, &["cmd"])?;
    // ExecuteProcess.parse read 'name' as the process name; Node uses it as node name.
    let node_name = x.name.take();
    let arguments = match e.attr_opt("args")? {
        Some(a) => Some(parse_cmdline(&a)?),
        None => None,
    };
    let ros_arguments = match e.attr_opt("ros_args")? {
        Some(a) => Some(parse_cmdline(&a)?),
        None => None,
    };
    if let Some(n) = e.attr_opt("exec_name")? {
        x.name = Some(ps(&n)?);
    }
    let package = match e.attr_opt("pkg")? {
        Some(p) => Some(ps(&p)?),
        None => None,
    };
    let executable = ps(&e.attr("exec")?)?;
    let namespace = match e.attr_opt("namespace")? {
        Some(n) => Some(ps(&n)?),
        None => None,
    };
    let mut remappings = vec![];
    if let Some(rs) = e.attr_entities("remap", true)? {
        for r in &rs {
            remappings.push((ps(&r.attr("from")?)?, ps(&r.attr("to")?)?));
        }
        for r in &rs {
            r.assert_parsed()?;
        }
    }
    let parameters = match e.attr_entities("param", true)? {
        Some(ps_) => parse_nested_parameters(&ps_)?,
        None => vec![],
    };
    let mut lifecycle_autostart = None;
    let mut composable = None;
    match tag {
        "lifecycle_node" => {
            lifecycle_autostart = Some(match e.attr_typed("autostart", "bool", true)? {
                Some(v) => typed_subs(typed(v)?),
                None => Typed::Lit(Val::Bool(false)),
            });
        }
        "node_container" => {
            composable = Some(composable_nodes(e)?.unwrap_or_default());
        }
        _ => {}
    }
    if tag != "node" && (node_name.is_none() || namespace.is_none()) {
        let missing = if node_name.is_none() { "name" } else { "namespace" };
        fail!("{}.__init__() missing 1 required keyword-only argument: '{}'", if tag == "lifecycle_node" { "LifecycleNode" } else { "ComposableNodeContainer" }, missing);
    }
    crate::ros::make_node(
        &mut x,
        crate::ros::NodeArgs { package, executable, name: node_name, namespace, parameters, remappings, ros_arguments, arguments, lifecycle_autostart, composable },
    );
    Ok(x)
}

/// `Node.parse_nested_parameters`.
pub fn parse_nested_parameters(params: &[FEntity]) -> Result<Vec<ParamEntry>> {
    fn nested(params: &[FEntity]) -> Result<Vec<(Subs, PValue)>> {
        let mut out: Vec<(Subs, PValue)> = vec![];
        for p in params {
            let name = ps(&p.attr("name")?)?;
            let type_id = p.attr_opt("type")?;
            let vtype = match &type_id {
                Some(t) => VType::from_identifier(t)?,
                None => None,
            };
            let tyname = match vtype {
                None => "yaml",
                Some(VType::Str) => "str",
                Some(VType::Bool) => "bool",
                Some(VType::Int) => "int",
                Some(VType::Float) => "float",
                Some(_) => "yaml",
            };
            let value = p.attr_typed("value", tyname, true)?;
            let nested_params = p.attr_entities("param", true)?;
            p.assert_parsed()?;
            match (value, nested_params) {
                (Some(_), Some(_)) => fail!("nested parameters and value attributes are mutually exclusive"),
                (None, Some(_)) if type_id.is_some() => fail!("nested parameters and type attributes are mutually exclusive"),
                (Some(v), None) => out.push((name, crate::params::frontend_value(v, vtype)?)),
                (None, Some(n)) => {
                    for (k, v) in nested(&n)? {
                        let mut full = name.clone();
                        full.push(Subst::Text(".".into()));
                        full.extend(k);
                        out.push((full, v));
                    }
                }
                (None, None) => fail!("either a value attribute or nested params are needed"),
            }
        }
        Ok(out)
    }
    let mut normalized = vec![];
    for p in params {
        let from = p.attr_opt("from")?;
        let name = p.attr_opt("name")?;
        match (from, name) {
            (Some(_), Some(_)) => fail!("name and from attributes are mutually exclusive"),
            (Some(f), None) => {
                let allow = match p.attr_typed("allow_substs", "bool", true)? {
                    None => Typed::Lit(Val::Bool(false)),
                    Some(AttrValue::Str(s)) => Typed::Subs(ps(&s)?),
                    Some(AttrValue::Val(v)) => Typed::Lit(Val::Bool(v.truthy())),
                    Some(_) => Typed::Lit(Val::Bool(false)),
                };
                p.assert_parsed()?;
                normalized.push(ParamEntry::File { path: ps(&f)?, allow_substs: allow, cache: None });
            }
            (None, Some(_)) => {
                if p.attr_typed("allow_substs", "bool", true)?.is_some() {
                    fail!("'allow_substs' can only be used together with 'from' attribute");
                }
                normalized.push(ParamEntry::Dict(nested(std::slice::from_ref(p))?));
            }
            (None, None) => fail!("param Entity should have name or from attribute"),
        }
    }
    Ok(normalized)
}

/// `composable_node` and `composable_lifecycle_node` children, in that order.
fn composable_nodes(e: &FEntity) -> Result<Option<Vec<ComposableNode>>> {
    let plain = e.attr_entities("composable_node", true)?;
    let lifecycle = e.attr_entities("composable_lifecycle_node", true)?;
    if plain.is_none() && lifecycle.is_none() {
        return Ok(None);
    }
    let mut v = vec![];
    for c in plain.unwrap_or_default() {
        v.push(parse_composable(&c, false)?);
    }
    for c in lifecycle.unwrap_or_default() {
        v.push(parse_composable(&c, true)?);
    }
    Ok(Some(v))
}

/// `ComposableNode.parse` / `ComposableLifecycleNode.parse`.
fn parse_composable(e: &FEntity, lifecycle: bool) -> Result<ComposableNode> {
    let package = ps(&e.attr("pkg")?)?;
    let plugin = ps(&e.attr("plugin")?)?;
    let name = Some(ps(&e.attr("name")?)?);
    let cond = condition(e)?;
    let namespace = match e.attr_opt("namespace")? {
        Some(n) => Some(ps(&n)?),
        None => None,
    };
    let parameters = match e.attr_entities("param", true)? {
        Some(p) => Some(parse_nested_parameters(&p)?),
        None => None,
    };
    let remappings = match e.attr_entities("remap", true)? {
        Some(rs) => {
            let mut v = vec![];
            for r in &rs {
                v.push((ps(&r.attr("from")?)?, ps(&r.attr("to")?)?));
            }
            for r in &rs {
                r.assert_parsed()?;
            }
            Some(v)
        }
        None => None,
    };
    let extra_arguments = match e.attr_entities("extra_arg", true)? {
        Some(xs) => {
            let mut v = vec![];
            for x in &xs {
                v.push(ParamEntry::Dict(vec![(ps(&x.attr("name")?)?, PValue::Subs(ps(&x.attr("value")?)?))]));
            }
            for x in &xs {
                x.assert_parsed()?;
            }
            Some(v)
        }
        None => None,
    };
    let lifecycle_autostart = if lifecycle {
        Some(match e.attr_typed("autostart", "bool", true)? {
            Some(v) => typed_subs(typed(v)?),
            None => Typed::Lit(Val::Bool(false)),
        })
    } else {
        None
    };
    e.assert_parsed()?;
    Ok(ComposableNode {
        package,
        plugin,
        name,
        namespace,
        parameters,
        remappings,
        extra_arguments,
        condition: cond,
        lifecycle_autostart,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cl(s: &str) -> Vec<String> {
        parse_cmdline(s).unwrap().iter().map(|a| crate::subst::describe_subs(a)).collect()
    }

    #[test]
    fn cmdline() {
        assert_eq!(cl("a b c"), vec!["'a'", "'b'", "'c'"]);
        assert_eq!(cl("ls $(var x)/y z"), vec!["'ls'", "LaunchConfig('x') + '/y'", "'z'"]);
        assert_eq!(cl("echo 'a b'"), vec!["'echo'", "'a b'"]);
    }
}
