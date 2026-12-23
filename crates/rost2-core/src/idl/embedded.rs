//! Interface definitions bundled into the binary (core ROS packages) so that
//! parameters, actions and graph introspection work without a sourced
//! environment. Installed definitions on `AMENT_PREFIX_PATH` take precedence.

use super::types::InterfaceKind;

include!(concat!(env!("OUT_DIR"), "/embedded.rs"));

pub fn lookup(pkg: &str, kind: InterfaceKind, name: &str) -> Option<&'static str> {
    EMBEDDED
        .iter()
        .find(|(p, k, n, _)| *p == pkg && *k == kind.as_str() && *n == name)
        .map(|(_, _, _, t)| *t)
}

/// All embedded interfaces as (pkg, kind, name).
pub fn all() -> impl Iterator<Item = (&'static str, &'static str, &'static str)> {
    EMBEDDED.iter().map(|(p, k, n, _)| (*p, *k, *n))
}
