//! `LaunchIntrospector` (`--print`) and launch argument discovery
//! (`--show-args`, required-argument checks of includes).

use crate::action::*;
use crate::context::LaunchContext;
use crate::subst::{describe_subs, perform};
use std::rc::Rc;

fn indent(lines: Vec<String>) -> Vec<String> {
    lines.into_iter().map(|l| format!("    {l}")).collect()
}

fn tree_like_indent(lines: Vec<String>) -> Vec<String> {
    let mut result: Vec<String> = vec![];
    let mut prev: Option<usize> = None;
    for old in lines {
        if !old.starts_with("    ") {
            continue;
        }
        let first_nws = old.chars().count() - old.trim_start().chars().count();
        let mut line: Vec<char> = old.chars().collect();
        line[0] = '│';
        if let Some(p) = prev
            && let Some(last) = result.last_mut()
            && last.contains('└')
            && p <= first_nws
        {
            *last = last.replacen('└', "├", 1);
        }
        prev = Some(first_nws);
        let head: String = line[..first_nws - 4].iter().collect();
        let tail: String = line[first_nws..].iter().collect();
        result.push(format!("{head}└── {tail}"));
    }
    if let Some(last) = result.last_mut()
        && last.starts_with('│')
    {
        let rest: String = last.chars().skip(1).collect();
        *last = format!(" {rest}");
    }
    result
}

fn format_entities(entities: &[Entity]) -> Vec<String> {
    let mut out = vec![];
    for e in entities {
        match e {
            Entity::Action(a) => out.extend(format_action(a)),
            Entity::Desc(d) => out.push(format!("Unknown entity('{}')", d.repr())),
            Entity::Py(p) => out.push(format!("Unknown entity('{}')", crate::python::str(p))),
        }
    }
    out
}

fn format_action(a: &Rc<Action>) -> Vec<String> {
    match &a.kind {
        Kind::Log { msg: m, class: "LogInfo", .. } => vec![format!("LogInfo({})", describe_subs(m))],
        Kind::EmitEvent(ev) => vec![format!("EmitEvent(event='{}')", ev.name())],
        Kind::Shutdown { .. } => vec!["EmitEvent(event='launch.events.Shutdown')".to_string()],
        Kind::Exec(_) => vec![a.describe_exec().unwrap()],
        Kind::RegisterEventHandler(h) => {
            let hrepr = match &h.py {
                Some(p) => crate::python::repr(p),
                None => h.repr(),
            };
            let mut r = vec![format!("RegisterEventHandler('{}'):", hrepr)];
            let (mut desc, mut ents) = h.describe();
            if let Some(p) = &h.py
                && let Some((d, e)) = crate::python::describe_handler(p)
            {
                desc = d;
                ents = e;
            }
            let mut inner = vec![desc];
            inner.extend(indent(format_entities(&ents)));
            r.extend(indent(inner));
            r
        }
        _ => vec![format!("Action('{}')", a.repr())],
    }
}

/// `LaunchIntrospector().format_launch_description(ld)`.
pub fn format_launch_description(ld: &LaunchDescription) -> String {
    let mut out = format!("{}\n", ld.repr());
    let lines = tree_like_indent(indent(format_entities(&ld.entities.borrow())));
    out.push_str(&lines.join("\n"));
    out
}

/// `LaunchDescriptionSource.try_get_launch_description_without_context()`.
pub fn try_load_without_context(src: &LaunchSource) -> Option<Rc<LaunchDescription>> {
    if let Some(d) = &src.preloaded {
        return Some(d.clone());
    }
    let mut ctx = LaunchContext::bare();
    let loc = perform(&mut ctx, &src.location).ok()?;
    if let Some(d) = src.loaded.borrow().as_ref()
        && src.expanded.borrow().as_deref() == Some(loc.as_str())
    {
        return Some(d.clone());
    }
    match crate::cli::load_launch_file(&loc, src.kind) {
        Ok(d) => Some(d),
        Err(e) => {
            crate::logging::logger("launch.launch_description_source").debug(&format!("Failed to load the launch file without a context: {}", e.msg));
            None
        }
    }
}

/// `IncludeLaunchDescription._try_get_arguments_names_without_context()`.
pub fn try_arg_names_without_context(inc: &Include) -> Vec<String> {
    let mut ctx = LaunchContext::bare();
    let mut out = vec![];
    for (n, _) in &inc.launch_arguments {
        match perform(&mut ctx, n) {
            Ok(v) => out.push(v),
            Err(_) => return vec![],
        }
    }
    out
}

fn sub_entities(a: &Rc<Action>) -> Vec<Entity> {
    a.get_sub_entities(&mut |src| try_load_without_context(src))
}

fn describe_sub_entities(e: &Entity) -> Vec<Entity> {
    match e {
        Entity::Desc(d) => d.entities.borrow().clone(),
        Entity::Action(a) => {
            if a.condition.is_none() {
                sub_entities(a)
            } else {
                vec![]
            }
        }
        Entity::Py(p) => crate::python::describe_sub_entities(p),
    }
}

fn describe_conditional_sub_entities(e: &Entity) -> Vec<Vec<Entity>> {
    match e {
        Entity::Desc(_) => vec![],
        Entity::Action(a) => match &a.kind {
            Kind::Timer(t) => vec![t.actions.clone()],
            Kind::RegisterEventHandler(h) => {
                let (_, ents) = h.describe();
                if ents.is_empty() { vec![] } else { vec![ents] }
            }
            _ if a.condition.is_some() => vec![sub_entities(a)],
            _ => vec![],
        },
        Entity::Py(p) => crate::python::describe_conditional_sub_entities(p),
    }
}

/// `LaunchDescription.get_launch_arguments_with_include_launch_description_actions()`.
pub fn launch_arguments_with_includes(ld: &LaunchDescription, conditional: bool) -> Vec<(Rc<Action>, Vec<Rc<Action>>)> {
    type Shared = Option<std::rc::Rc<std::cell::RefCell<Vec<Rc<Action>>>>>;
    let mut out: Vec<(Rc<Action>, Shared)> = vec![];
    // launch shares (and mutates) one list of nested include actions; mimic it
    fn process(entities: &[Entity], cond: bool, nested: Shared, out: &mut Vec<(Rc<Action>, Shared)>) {
        for e in entities {
            if let Entity::Action(a) = e {
                if let Kind::DeclareArg(d) = &a.kind {
                    if out.iter().any(|(x, _)| matches!(&x.kind, Kind::DeclareArg(y) if y.name == d.name)) {
                        continue;
                    }
                    d.conditionally_included.set(cond || a.condition.is_some());
                    out.push((a.clone(), nested.clone()));
                }
                if matches!(a.kind, Kind::ResetLC(_)) {
                    return;
                }
            }
            let mut next = nested.clone();
            if let Entity::Action(a) = e
                && matches!(a.kind, Kind::Include(_))
            {
                let n = next.get_or_insert_with(Default::default);
                n.borrow_mut().push(a.clone());
            }
            process(&describe_sub_entities(e), false, next.clone(), out);
            for c in describe_conditional_sub_entities(e) {
                process(&c, true, next.clone(), out);
            }
        }
    }
    process(&ld.entities.borrow(), conditional, None, &mut out);
    out.into_iter().map(|(a, n)| (a, n.map(|n| n.borrow().clone()).unwrap_or_default())).collect()
}

/// `print_arguments_of_launch_description`.
pub fn format_arguments(ld: &LaunchDescription) -> String {
    let args = launch_arguments_with_includes(ld, false);
    let mut out = String::from("Arguments (pass arguments as '<name>:=<value>'):\n");
    let mut any_cond = false;
    for (a, _) in &args {
        let Kind::DeclareArg(d) = &a.kind else { continue };
        let mut msg = format!("\n    '{}':", d.name);
        if d.conditionally_included.get() {
            any_cond = true;
            msg.push('*');
        }
        msg.push_str("\n        ");
        msg.push_str(&d.description);
        if let Some(def) = &d.default {
            msg.push_str(&format!("\n        (default: {})", describe_subs(def)));
        }
        out.push_str(&msg);
        out.push('\n');
    }
    if !args.is_empty() {
        if any_cond {
            out.push_str("\n* argument(s) which are only used if specific conditions occur\n");
        }
    } else {
        out.push_str("\n  No arguments.\n");
    }
    out
}
