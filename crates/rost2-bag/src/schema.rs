//! Message definitions stored with each topic, as rosbag2's
//! `LocalMessageDefinitionSource::get_full_text` builds them: the type's own
//! `.msg` text followed by every dependency (depth first, each type's
//! dependencies in sorted order), separated by a line of 80 `=` and
//! `MSG: pkg/Name`. Service event topics store the `.srv` text after an
//! `SRV: pkg/srv/Name` delimiter.

use crate::storage::MessageDefinition;
use regex::Regex;
use rost2_core::idl::{InterfaceKind, Registry};
use std::collections::{BTreeSet, HashSet};
use std::sync::OnceLock;

const SEPARATOR: &str = "================================================================================";
const PRIMITIVES: &[&str] = &["bool", "byte", "char", "float32", "float64", "int8", "uint8", "int16", "uint16", "int32", "uint32", "int64", "uint64", "string", "wstring"];

fn field_type_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"(?:^|\n)\s*([a-zA-Z0-9_/]+)(?:\[[^\]]*\])?\s+").unwrap())
}

fn type_name_re() -> &'static Regex {
    static RE: OnceLock<Regex> = OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^([a-zA-Z0-9_]+)(?:/[a-zA-Z0-9_]+)*/(?:msg/|srv/)?([a-zA-Z0-9_]+)$").unwrap())
}

fn dependencies(text: &str, pkg: &str) -> BTreeSet<String> {
    // std::sregex_iterator continues after each match; the trailing `\s+`
    // consumes the separator, so consecutive lines still match.
    let mut out = BTreeSet::new();
    let re = field_type_re();
    let mut pos = 0;
    while let Some(c) = re.captures_at(text, pos) {
        let m = c.get(0).unwrap();
        let ty = &c[1];
        if !PRIMITIVES.contains(&ty) {
            out.insert(if ty.contains('/') { ty.to_string() } else { format!("{pkg}/{ty}") });
        }
        pos = if m.end() > pos { m.end() } else { pos + 1 };
        if pos >= text.len() {
            break;
        }
    }
    out
}

fn load(reg: &Registry, type_name: &str, kind: InterfaceKind) -> Option<(String, String)> {
    let c = type_name_re().captures(type_name)?;
    let pkg = c[1].to_string();
    let text = reg.interface_text(&pkg, kind, &c[2]).ok()?;
    Some((pkg, text.to_string()))
}

fn append_recursive(reg: &Registry, name: &str, seen: &mut HashSet<String>, depth: u32) -> Option<String> {
    if depth == 0 {
        return None;
    }
    let (pkg, text) = load(reg, name, InterfaceKind::Msg)?;
    let mut out = text.clone();
    for dep in dependencies(&text, &pkg) {
        if seen.insert(dep.clone()) {
            out.push('\n');
            out.push_str(&format!("{SEPARATOR}\nMSG: {dep}\n"));
            out.push_str(&append_recursive(reg, &dep, seen, depth - 1)?);
        }
    }
    Some(out)
}

const MAX_DEPTH: u32 = 50;

/// `get_full_text(root_type)`; `encoding` is `unknown` when not found.
///
/// Topics of an action are described by the action's own type when the caller
/// knows it (`pkg/action/Name`); on their own, the status and cancel topics
/// fall back to their plain message and service definitions.
pub fn message_definition(reg: &Registry, root_type: &str) -> MessageDefinition {
    // service and action definitions start with a delimiter naming them
    let with_header = |label: &str, ty: &str, kind| {
        let (pkg, text) = load(reg, ty, kind)?;
        let mut seen = HashSet::from([ty.to_string()]);
        let mut out = format!("{SEPARATOR}\n{label}: {ty}\n{text}");
        for dep in dependencies(&text, &pkg) {
            if seen.insert(dep.clone()) {
                out.push('\n');
                out.push_str(&format!("{SEPARATOR}\nMSG: {dep}\n"));
                out.push_str(&append_recursive(reg, &dep, &mut seen, MAX_DEPTH)?);
            }
        }
        Some(out)
    };
    let action = crate::action::action_type(root_type);
    let text = if !action.is_empty() {
        with_header("ACTION", action, InterfaceKind::Action)
    } else if root_type.contains("/action/") {
        with_header("ACTION", root_type, InterfaceKind::Action)
    } else if root_type.contains("/srv/") {
        with_header("SRV", root_type.strip_suffix("_Event").unwrap_or(root_type), InterfaceKind::Srv)
    } else {
        append_recursive(reg, root_type, &mut HashSet::new(), MAX_DEPTH)
    };
    match text {
        Some(t) => MessageDefinition { topic_type: root_type.into(), encoding: "ros2msg".into(), text: t, type_hash: String::new() },
        None => MessageDefinition::empty_for(root_type),
    }
}

/// Backwards-compatible helper: the full `ros2msg` text (empty if unknown).
pub fn full_definition(reg: &Registry, type_name: &str) -> String {
    message_definition(reg, type_name).text
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deps_regex() {
        let d = dependencies("# comment\nHeader header\ngeometry_msgs/Point[] pts\nfloat64 x 0.0\nint32 Y=1\n", "std_msgs");
        assert_eq!(d.into_iter().collect::<Vec<_>>(), vec!["geometry_msgs/Point".to_string(), "std_msgs/Header".to_string()]);
    }
}
