//! Resolves interface names into fully linked [`Schema`] trees.

use super::embedded;
use super::index::AmentIndex;
use super::parser::{self, ParseError};
use super::types::*;
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum RegistryError {
    #[error("The passed message type is invalid: '{0}'")]
    InvalidName(String),
    #[error("Unknown interface '{0}' (is the package installed and AMENT_PREFIX_PATH sourced?)")]
    NotFound(String),
    #[error("Interface '{0}' contains itself")]
    Recursive(String),
    #[error("{0}")]
    Parse(#[from] ParseError),
    #[error("IDL file '{0}' is not supported yet; only .msg/.srv/.action sources are parsed")]
    IdlOnly(PathBuf),
    #[error("io error reading {0}: {1}")]
    Io(PathBuf, std::io::Error),
}

/// Parsed interface name.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct InterfaceName {
    pub pkg: String,
    pub kind: InterfaceKind,
    pub name: String,
}

impl InterfaceName {
    /// Accepts `pkg/msg/Name`, `pkg/Name` (msg), and DDS names
    /// `pkg::msg::dds_::Name_`.
    pub fn parse(s: &str) -> Option<Self> {
        if s.contains("::") {
            return Self::parse_dds(s);
        }
        let parts: Vec<&str> = s.trim_matches('/').split('/').collect();
        let (pkg, kind, name) = match parts.as_slice() {
            [pkg, name] => (*pkg, InterfaceKind::Msg, *name),
            [pkg, kind, name] => (*pkg, InterfaceKind::parse(kind)?, *name),
            _ => return None,
        };
        if pkg.is_empty() || name.is_empty() {
            return None;
        }
        Some(InterfaceName {
            pkg: pkg.into(),
            kind,
            name: name.into(),
        })
    }

    pub fn parse_dds(s: &str) -> Option<Self> {
        let parts: Vec<&str> = s.split("::").collect();
        let (pkg, kind, name) = match parts.as_slice() {
            [pkg, kind, "dds_", name] => (*pkg, InterfaceKind::parse(kind)?, *name),
            [pkg, kind, name] => (*pkg, InterfaceKind::parse(kind)?, *name),
            _ => return None,
        };
        Some(InterfaceName {
            pkg: pkg.into(),
            kind,
            name: name.strip_suffix('_').unwrap_or(name).into(),
        })
    }

    pub fn full(&self) -> String {
        format!("{}/{}/{}", self.pkg, self.kind.as_str(), self.name)
    }
}

/// Convert a DDS type name into the ROS form (`std_msgs/msg/String`).
pub fn dds_to_ros_type(dds: &str) -> String {
    InterfaceName::parse_dds(dds).map(|n| n.full()).unwrap_or_else(|| dds.to_string())
}

/// Convert a ROS type name into the DDS form.
pub fn ros_to_dds_type(ros: &str) -> Option<String> {
    let n = InterfaceName::parse(ros)?;
    Some(format!("{}::{}::dds_::{}_", n.pkg, n.kind.as_str(), n.name))
}

const ACTION_SUFFIXES: &[&str] = &[
    "_SendGoal_Request",
    "_SendGoal_Response",
    "_SendGoal_Event",
    "_GetResult_Event",
    "_GetResult_Request",
    "_GetResult_Response",
    "_FeedbackMessage",
    "_Goal",
    "_Result",
    "_Feedback",
];

pub struct Registry {
    pub index: AmentIndex,
    cache: Mutex<HashMap<String, Arc<Schema>>>,
    text_cache: Mutex<HashMap<(String, InterfaceKind, String), Arc<String>>>,
}

impl Default for Registry {
    fn default() -> Self {
        Self::new(AmentIndex::from_env())
    }
}

impl Registry {
    pub fn new(index: AmentIndex) -> Self {
        Registry {
            index,
            cache: Mutex::new(HashMap::new()),
            text_cache: Mutex::new(HashMap::new()),
        }
    }

    /// Raw definition text of an interface (`.msg`, `.srv` or `.action`).
    pub fn interface_text(&self, pkg: &str, kind: InterfaceKind, name: &str) -> Result<Arc<String>, RegistryError> {
        let key = (pkg.to_string(), kind, name.to_string());
        if let Some(t) = self.text_cache.lock().unwrap().get(&key) {
            return Ok(t.clone());
        }
        let text = match self.index.interface_file(pkg, kind, name) {
            Some(path) if path.extension().is_some_and(|e| e == "idl") => {
                match embedded::lookup(pkg, kind, name) {
                    Some(t) => t.to_string(),
                    None => return Err(RegistryError::IdlOnly(path)),
                }
            }
            Some(path) => std::fs::read_to_string(&path).map_err(|e| RegistryError::Io(path.clone(), e))?,
            None => match embedded::lookup(pkg, kind, name) {
                Some(t) => t.to_string(),
                None => return Err(RegistryError::NotFound(format!("{pkg}/{}/{name}", kind.as_str()))),
            },
        };
        let text = Arc::new(text);
        self.text_cache.lock().unwrap().insert(key, text.clone());
        Ok(text)
    }

    /// Resolve `name` with extra `definitions` for interfaces that are not
    /// known here. They are kept only if `accept` approves the resolved
    /// schema; otherwise the registry stays as it was and the result is `None`.
    pub fn resolve_with(
        &self,
        name: &str,
        definitions: Vec<(InterfaceName, String)>,
        accept: impl FnOnce(&Schema) -> bool,
    ) -> Result<Option<Arc<Schema>>, RegistryError> {
        let trial = Registry::new(self.index.clone());
        trial.text_cache.lock().unwrap().extend(self.text_cache.lock().unwrap().iter().map(|(k, v)| (k.clone(), v.clone())));
        for (n, text) in definitions {
            if trial.interface_text(&n.pkg, n.kind, &n.name).is_err() {
                trial.text_cache.lock().unwrap().insert((n.pkg, n.kind, n.name), Arc::new(text));
            }
        }
        let schema = trial.resolve(name)?;
        if !accept(&schema) {
            return Ok(None);
        }
        *self.text_cache.lock().unwrap() = trial.text_cache.into_inner().unwrap();
        self.cache.lock().unwrap().extend(trial.cache.into_inner().unwrap());
        Ok(Some(schema))
    }

    /// Unresolved definition of a message-like type (handles srv/action parts).
    pub fn message_def(&self, n: &InterfaceName) -> Result<MessageDef, RegistryError> {
        match n.kind {
            InterfaceKind::Msg => {
                let text = self.interface_text(&n.pkg, n.kind, &n.name)?;
                Ok(parser::parse_message(&n.pkg, &n.name, &text)?)
            }
            InterfaceKind::Srv => {
                let (base, part) = if let Some(b) = n.name.strip_suffix("_Request") {
                    (b, 0)
                } else if let Some(b) = n.name.strip_suffix("_Response") {
                    (b, 1)
                } else if let Some(b) = n.name.strip_suffix("_Event") {
                    (b, 2)
                } else {
                    return Err(RegistryError::NotFound(n.full()));
                };
                if part == 2 {
                    return Ok(synthetic(
                        &n.pkg,
                        &n.name,
                        &format!(
                            "service_msgs/ServiceEventInfo info\n{base}_Request[<=1] request\n{base}_Response[<=1] response\n"
                        ),
                    )?);
                }
                let text = self.interface_text(&n.pkg, n.kind, base)?;
                let s = parser::parse_service(&n.pkg, base, &text)?;
                Ok(if part == 0 { s.request } else { s.response })
            }
            InterfaceKind::Action => {
                let (base, suffix) = ACTION_SUFFIXES
                    .iter()
                    .find_map(|suf| n.name.strip_suffix(suf).map(|b| (b, *suf)))
                    .ok_or_else(|| RegistryError::NotFound(n.full()))?;
                let synth = |body: String| synthetic(&n.pkg, &n.name, &body).map_err(RegistryError::from);
                match suffix {
                    "_SendGoal_Request" => synth(format!("unique_identifier_msgs/UUID goal_id\n{base}_Goal goal\n")),
                    "_SendGoal_Response" => synth("bool accepted\nbuiltin_interfaces/Time stamp\n".into()),
                    "_GetResult_Request" => synth("unique_identifier_msgs/UUID goal_id\n".into()),
                    "_GetResult_Response" => synth(format!("int8 status\n{base}_Result result\n")),
                    // service introspection events (`ros2 action echo`)
                    "_SendGoal_Event" | "_GetResult_Event" => {
                        let part = format!("{base}{}", suffix.trim_end_matches("_Event"));
                        synth(format!("service_msgs/ServiceEventInfo info\n{part}_Request[<=1] request\n{part}_Response[<=1] response\n"))
                    }
                    "_FeedbackMessage" => synth(format!("unique_identifier_msgs/UUID goal_id\n{base}_Feedback feedback\n")),
                    _ => {
                        let text = self.interface_text(&n.pkg, n.kind, base)?;
                        let a = parser::parse_action(&n.pkg, base, &text)?;
                        Ok(match suffix {
                            "_Goal" => a.goal,
                            "_Result" => a.result,
                            _ => a.feedback,
                        })
                    }
                }
            }
        }
    }

    /// Resolve a type name (`pkg/msg/Name`, `pkg/Name`, DDS name) to a schema.
    pub fn resolve(&self, name: &str) -> Result<Arc<Schema>, RegistryError> {
        let n = InterfaceName::parse(name).ok_or_else(|| RegistryError::InvalidName(name.to_string()))?;
        self.resolve_name(&n)
    }

    pub fn resolve_name(&self, n: &InterfaceName) -> Result<Arc<Schema>, RegistryError> {
        self.resolve_inside(n, &mut Vec::new())
    }

    /// `parents`: the types this one is a field of (definitions can come from the network).
    fn resolve_inside(&self, n: &InterfaceName, parents: &mut Vec<String>) -> Result<Arc<Schema>, RegistryError> {
        let key = n.full();
        if parents.contains(&key) {
            return Err(RegistryError::Recursive(key));
        }
        if let Some(s) = self.cache.lock().unwrap().get(&key) {
            return Ok(s.clone());
        }
        let def = self.message_def(n)?;
        let mut fields = Vec::with_capacity(def.fields.len());
        parents.push(key.clone());
        for f in &def.fields {
            let ty = match &f.base {
                BaseType::Prim(p) => FieldType::Prim(*p),
                BaseType::Named { pkg, name } => {
                    // Within srv/action definitions, unqualified names that are
                    // parts of the same interface (e.g. `Fibonacci_Goal`) live
                    // in the same namespace; everything else is a msg.
                    let kind = if pkg == &n.pkg && n.kind != InterfaceKind::Msg && name.contains('_') {
                        n.kind
                    } else {
                        InterfaceKind::Msg
                    };
                    let sub = InterfaceName {
                        pkg: pkg.clone(),
                        kind,
                        name: name.clone(),
                    };
                    FieldType::Msg(self.resolve_inside(&sub, parents)?)
                }
            };
            fields.push(Field {
                name: f.name.clone(),
                ty,
                array: f.array,
                default: f.default.clone(),
            });
        }
        parents.pop();
        let empty = fields.is_empty();
        let schema = Arc::new(Schema {
            full_name: key.clone(),
            pkg: n.pkg.clone(),
            name: n.name.clone(),
            fields,
            constants: def.constants,
            empty,
        });
        self.cache.lock().unwrap().insert(key, schema.clone());
        Ok(schema)
    }
}

fn synthetic(pkg: &str, name: &str, body: &str) -> Result<MessageDef, ParseError> {
    parser::parse_message(pkg, name, body)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recursive_type_is_an_error() {
        let d = std::env::temp_dir().join(format!("rost2-recursive-{}", std::process::id()));
        std::fs::create_dir_all(d.join("share/x/msg")).unwrap();
        std::fs::create_dir_all(d.join("share/ament_index/resource_index/packages")).unwrap();
        std::fs::write(d.join("share/ament_index/resource_index/packages/x"), "").unwrap();
        std::fs::write(d.join("share/x/msg/A.msg"), "B b\n").unwrap();
        std::fs::write(d.join("share/x/msg/B.msg"), "A[] a\n").unwrap();
        let r = Registry::new(AmentIndex::with_prefixes(vec![d.clone()])).resolve("x/msg/A");
        std::fs::remove_dir_all(&d).unwrap();
        assert!(matches!(r, Err(RegistryError::Recursive(_))));
    }

    #[test]
    fn name_forms() {
        let a = InterfaceName::parse("std_msgs/msg/String").unwrap();
        let b = InterfaceName::parse("std_msgs/String").unwrap();
        let c = InterfaceName::parse("std_msgs::msg::dds_::String_").unwrap();
        assert_eq!(a, b);
        assert_eq!(a, c);
        assert_eq!(dds_to_ros_type("example_interfaces::srv::dds_::AddTwoInts_Request_"), "example_interfaces/srv/AddTwoInts_Request");
        assert_eq!(ros_to_dds_type("std_msgs/msg/String").unwrap(), "std_msgs::msg::dds_::String_");
    }

    #[test]
    fn definitions_from_elsewhere_are_kept_only_when_accepted() {
        let r = Registry::new(AmentIndex::with_prefixes(vec![]));
        let defs = || {
            vec![
                (InterfaceName::parse("a/msg/Outer").unwrap(), "Inner inner\nstd_msgs/Header header\n".to_string()),
                (InterfaceName::parse("a/msg/Inner").unwrap(), "int32 x 3\n".to_string()),
            ]
        };
        assert!(r.resolve_with("a/msg/Outer", defs(), |_| false).unwrap().is_none());
        assert!(r.resolve("a/msg/Inner").is_err());
        let s = r.resolve_with("a/msg/Outer", defs(), |s| s.fields.len() == 2).unwrap().unwrap();
        assert_eq!(s.fields[0].name, "inner");
        assert_eq!(r.resolve("a/msg/Inner").unwrap().fields[0].default.as_deref(), Some("3"));
    }

    #[test]
    fn embedded_fallback_resolves_parameter_types() {
        let r = Registry::new(AmentIndex::with_prefixes(vec![]));
        let s = r.resolve("rcl_interfaces/srv/GetParameters_Response").unwrap();
        assert_eq!(s.fields[0].name, "values");
        let t = r.resolve("builtin_interfaces/msg/Time").unwrap();
        assert_eq!(t.fields.len(), 2);
    }
}
