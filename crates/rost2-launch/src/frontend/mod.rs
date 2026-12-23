//! XML and YAML frontends (`launch_xml`, `launch_yaml`, `launch.frontend`).

pub mod parse;
pub mod subst_parser;

use crate::val::Val;
use crate::{Result, fail};
use std::cell::RefCell;
use std::collections::BTreeSet;

/// An attribute value as returned by `Entity.get_attr`.
pub enum AttrValue {
    Str(String),
    /// YAML typed value (or XML value coerced to a non-string type)
    Val(Val),
    Entities(Vec<FEntity>),
}

#[derive(Clone)]
enum Src {
    Xml { attrs: Vec<(String, String)>, children: Vec<FEntity> },
    /// YAML entity body: a dict or a list of entities
    Yaml(Val),
}

/// `launch.frontend.Entity` for both frontends.
#[derive(Clone)]
pub struct FEntity {
    pub type_name: String,
    src: Src,
    read_attrs: RefCell<BTreeSet<String>>,
    read_children: RefCell<BTreeSet<String>>,
    children_called: RefCell<bool>,
}

fn class_name(t: &str) -> &'static str {
    match t {
        "str" => "<class 'str'>",
        "bool" => "<class 'bool'>",
        "int" => "<class 'int'>",
        "float" => "<class 'float'>",
        _ => "None",
    }
}

impl FEntity {
    fn new(type_name: String, src: Src) -> FEntity {
        FEntity {
            type_name,
            src,
            read_attrs: RefCell::default(),
            read_children: RefCell::default(),
            children_called: RefCell::new(false),
        }
    }

    pub fn is_yaml(&self) -> bool {
        matches!(self.src, Src::Yaml(_))
    }

    /// `entity.children`
    pub fn children(&self) -> Result<Vec<FEntity>> {
        match &self.src {
            Src::Xml { children, .. } => {
                let mut rc = self.read_children.borrow_mut();
                for c in children {
                    rc.insert(c.type_name.clone());
                }
                Ok(children.clone())
            }
            Src::Yaml(v) => {
                *self.children_called.borrow_mut() = true;
                let list = match v {
                    Val::Dict(d) => match d.iter().find(|(k, _)| k.as_str() == Some("children")) {
                        Some((_, c)) => {
                            self.read_attrs.borrow_mut().insert("children".into());
                            c.clone()
                        }
                        None => fail!(
                            "Expected entity `{}` to have children entities.That can be a list of subentities or a dictionary with a `children` list element",
                            self.type_name
                        ),
                    },
                    Val::List(_) => v.clone(),
                    other => fail!("Expected a dict or list, got <class '{}'>:\n---\n{}\n---", other.type_name(), other.py_str()),
                };
                let Val::List(items) = list else { fail!("Expected a list of children in `{}`", self.type_name) };
                let mut out = vec![];
                for c in items {
                    let Val::Dict(d) = c else { fail!("Subentities must be a dictionary with only one key, which is the entity type") };
                    if d.len() != 1 {
                        fail!("Subentities must be a dictionary with only one key, which is the entity type");
                    }
                    let (k, v) = d.into_iter().next().unwrap();
                    out.push(FEntity::new(k.py_str(), Src::Yaml(v)));
                }
                Ok(out)
            }
        }
    }

    fn yaml_get(&self, name: &str) -> Option<Val> {
        match &self.src {
            Src::Yaml(Val::Dict(d)) => d.iter().find(|(k, _)| k.as_str() == Some(name)).map(|(_, v)| v.clone()),
            _ => None,
        }
    }

    /// `get_attr(name, data_type=List[Entity], optional=...)`
    pub fn attr_entities(&self, name: &str, optional: bool) -> Result<Option<Vec<FEntity>>> {
        match &self.src {
            Src::Xml { children, .. } => {
                let l: Vec<FEntity> = children.iter().filter(|c| c.type_name == name).cloned().collect();
                if l.is_empty() {
                    if optional {
                        return Ok(None);
                    }
                    fail!("Attribute '{}' of type 'typing.List[launch.frontend.entity.Entity]' not found in Entity '{}'", name, self.type_name);
                }
                self.read_children.borrow_mut().insert(name.to_string());
                Ok(Some(l))
            }
            Src::Yaml(_) => {
                let Some(v) = self.yaml_get(name) else {
                    if optional {
                        return Ok(None);
                    }
                    fail!("Can not find attribute '{}' in Entity '{}'", name, self.type_name);
                };
                self.read_attrs.borrow_mut().insert(name.to_string());
                match v {
                    Val::List(items) if matches!(items.first(), Some(Val::Dict(_))) => {
                        Ok(Some(items.into_iter().map(|c| FEntity::new(name.to_string(), Src::Yaml(c))).collect()))
                    }
                    _ => fail!("Attribute '{}' of Entity '{}' expected to be a list of dictionaries.", name, self.type_name),
                }
            }
        }
    }

    /// `get_attr(name)` with `data_type=str`.
    pub fn attr(&self, name: &str) -> Result<String> {
        match self.attr_opt(name)? {
            Some(s) => Ok(s),
            None => match &self.src {
                Src::Xml { .. } => fail!("Attribute '{}' of type '<class 'str'>' not found in Entity '{}'", name, self.type_name),
                Src::Yaml(_) => fail!("Can not find attribute '{}' in Entity '{}'", name, self.type_name),
            },
        }
    }

    /// `get_attr(name, optional=True)` with `data_type=str`.
    pub fn attr_opt(&self, name: &str) -> Result<Option<String>> {
        match self.attr_typed(name, "str", true)? {
            None => Ok(None),
            Some(AttrValue::Str(s)) => Ok(Some(s)),
            Some(AttrValue::Val(v)) => Ok(Some(v.py_str())),
            Some(AttrValue::Entities(_)) => unreachable!(),
        }
    }

    /// `get_attr(name, data_type=<type>, optional=True, can_be_str=...)`.
    /// `ty` is one of "str", "bool", "int", "float", "yaml" (None).
    pub fn attr_typed(&self, name: &str, ty: &str, can_be_str: bool) -> Result<Option<AttrValue>> {
        match &self.src {
            Src::Xml { attrs, .. } => {
                let Some((_, raw)) = attrs.iter().find(|(k, _)| k == name) else { return Ok(None) };
                self.read_attrs.borrow_mut().insert(name.to_string());
                let sep_name = format!("{name}-sep");
                if let Some((_, sep)) = attrs.iter().find(|(k, _)| *k == sep_name) {
                    self.read_attrs.borrow_mut().insert(sep_name);
                    let parts: Vec<String> = raw.split(sep.as_str()).map(String::from).collect();
                    let mut out = vec![];
                    for p in parts {
                        out.push(self.coerce_xml(name, &p, ty, can_be_str)?);
                    }
                    return Ok(Some(AttrValue::Val(Val::List(out))));
                }
                if ty == "str" {
                    return Ok(Some(AttrValue::Str(raw.clone())));
                }
                let v = self.coerce_xml(name, raw, ty, can_be_str)?;
                Ok(Some(match v {
                    Val::Str(s) => AttrValue::Str(s),
                    v => AttrValue::Val(v),
                }))
            }
            Src::Yaml(_) => {
                let Some(v) = self.yaml_get(name) else { return Ok(None) };
                self.read_attrs.borrow_mut().insert(name.to_string());
                let ok = match (&v, ty) {
                    (Val::Str(_), _) if can_be_str => true,
                    (Val::Str(_), "str") => true,
                    (Val::Bool(_), "bool") => true,
                    (Val::Int(_) | Val::Bool(_), "int") => true,
                    (Val::Float(_), "float") => true,
                    (v, "yaml") => is_valid_yaml_attr(v, can_be_str),
                    _ => false,
                };
                if !ok {
                    fail!(
                        "Attribute '{}' of Entity '{}' expected to be of type '{}', got '<class '{}'>'",
                        name,
                        self.type_name,
                        class_name(ty),
                        v.type_name()
                    );
                }
                Ok(Some(match v {
                    Val::Str(s) => AttrValue::Str(s),
                    v => AttrValue::Val(v),
                }))
            }
        }
    }

    fn coerce_xml(&self, name: &str, raw: &str, ty: &str, can_be_str: bool) -> Result<Val> {
        let vt = match ty {
            "str" => return Ok(Val::Str(raw.to_string())),
            "yaml" => None,
            t => crate::params::VType::from_identifier(t)?,
        };
        crate::params::coerce(raw, vt, can_be_str).map_err(|_| {
            crate::LaunchError::msg(format!(
                "Attribute '{}' of Entity '{}' expected to be of type '{}'.'{}' can not be converted to one of those types",
                name,
                self.type_name,
                class_name(ty),
                raw
            ))
        })
    }

    /// `get_attr(name, data_type=bool, optional=True)` as a plain bool.
    pub fn attr_bool(&self, name: &str) -> Result<Option<bool>> {
        match self.attr_typed(name, "bool", false)? {
            None => Ok(None),
            Some(AttrValue::Val(Val::Bool(b))) => Ok(Some(b)),
            Some(_) => fail!("Attribute '{}' of Entity '{}' expected to be of type '<class 'bool'>'", name, self.type_name),
        }
    }

    pub fn attr_float(&self, name: &str) -> Result<Option<f64>> {
        match self.attr_typed(name, "float", false)? {
            None => Ok(None),
            Some(AttrValue::Val(Val::Float(f))) => Ok(Some(f)),
            Some(AttrValue::Val(Val::Int(i))) => Ok(Some(i as f64)),
            Some(_) => fail!("Attribute '{}' of Entity '{}' expected to be of type '<class 'float'>'", name, self.type_name),
        }
    }

    pub fn attr_int(&self, name: &str) -> Result<Option<i64>> {
        match self.attr_typed(name, "int", false)? {
            None => Ok(None),
            Some(AttrValue::Val(Val::Int(i))) => Ok(Some(i)),
            Some(_) => fail!("Attribute '{}' of Entity '{}' expected to be of type '<class 'int'>'", name, self.type_name),
        }
    }

    /// `assert_entity_completely_parsed()`
    pub fn assert_parsed(&self) -> Result<()> {
        match &self.src {
            Src::Xml { attrs, children } => {
                let rc = self.read_children.borrow();
                let mut unparsed: Vec<String> = children.iter().map(|c| c.type_name.clone()).filter(|t| !rc.contains(t)).collect();
                unparsed.sort();
                unparsed.dedup();
                if !unparsed.is_empty() {
                    fail!("Unexpected nested tag(s) found in `{}`: {}", self.type_name, py_set(&unparsed));
                }
                let ra = self.read_attrs.borrow();
                let un: Vec<String> = attrs.iter().map(|(k, _)| k.clone()).filter(|k| !ra.contains(k)).collect();
                if !un.is_empty() {
                    fail!("Unexpected attribute(s) found in `{}`: {}", self.type_name, py_set(&un));
                }
                Ok(())
            }
            Src::Yaml(v) => {
                match v {
                    Val::List(_) => {
                        if !*self.children_called.borrow() {
                            fail!("Unexpected nested entity(ies) found in `{}`: {}", self.type_name, v.py_repr());
                        }
                    }
                    Val::Dict(d) => {
                        let ra = self.read_attrs.borrow();
                        let un: Vec<String> = d.iter().map(|(k, _)| k.py_str()).filter(|k| !ra.contains(k)).collect();
                        if !un.is_empty() {
                            fail!("Unexpected key(s) found in `{}`: {}", self.type_name, py_set(&un));
                        }
                    }
                    _ => {}
                }
                Ok(())
            }
        }
    }
}

fn is_valid_yaml_attr(v: &Val, can_be_str: bool) -> bool {
    match v {
        Val::List(items) => {
            if items.is_empty() {
                return true;
            }
            let member = items.iter().find(|x| !matches!(x, Val::Str(_))).unwrap_or(&items[0]);
            member.is_scalar()
                && items.iter().all(|x| std::mem::discriminant(x) == std::mem::discriminant(member) || (can_be_str && matches!(x, Val::Str(_))))
        }
        v => v.is_scalar(),
    }
}

fn py_set(items: &[String]) -> String {
    format!("{{{}}}", items.iter().map(|s| Val::Str(s.clone()).py_repr()).collect::<Vec<_>>().join(", "))
}

// ---- loading -----------------------------------------------------------------

fn xml_entity(node: roxmltree::Node) -> FEntity {
    let attrs = node.attributes().map(|a| (a.name().to_string(), a.value().to_string())).collect();
    let children = node.children().filter(|c| c.is_element()).map(xml_entity).collect();
    FEntity::new(node.tag_name().name().to_string(), Src::Xml { attrs, children })
}

pub fn load_xml(text: &str) -> Result<FEntity> {
    let doc = roxmltree::Document::parse_with_options(text, roxmltree::ParsingOptions { allow_dtd: true, ..Default::default() })
        .map_err(|e| crate::LaunchError::msg(e.to_string()))?;
    Ok(xml_entity(doc.root_element()))
}

pub fn load_yaml(text: &str) -> Result<FEntity> {
    let tree = crate::val::yaml_load(text).map_err(crate::LaunchError::msg)?;
    let Val::Dict(d) = tree else { fail!("Expected only one root") };
    if d.len() != 1 {
        fail!("Expected only one root");
    }
    let (k, v) = d.into_iter().next().unwrap();
    Ok(FEntity::new(k.py_str(), Src::Yaml(v)))
}

/// Which frontend parsers claim a file name (`Parser.get_parsers_from_filename`).
fn parsers_for(name: &str) -> Vec<&'static str> {
    let mut v = vec![];
    // entry points sorted by name: xml, yaml
    if ["launch.xml", "xml", "launch"].iter().any(|e| name.ends_with(&format!(".{e}"))) {
        v.push("xml");
    }
    if ["launch.yaml", "launch.yml", "yaml", "yml", "launch"].iter().any(|e| name.ends_with(&format!(".{e}"))) {
        v.push("yaml");
    }
    v
}

pub fn is_frontend_file(name: &str) -> bool {
    !parsers_for(name).is_empty()
}

/// `Parser.load(file)`: try the parsers claiming the extension first, then the others.
pub fn load_file(path: &str) -> Result<FEntity> {
    let text = std::fs::read_to_string(path).map_err(|e| crate::LaunchError::msg(format!("[Errno 2] No such file or directory: '{path}' ({e})")))?;
    let mut order = parsers_for(path);
    for p in ["xml", "yaml"] {
        if !order.contains(&p) {
            order.push(p);
        }
    }
    let mut errors = vec![];
    for p in order {
        let r = if p == "xml" { load_xml(&text) } else { load_yaml(&text) };
        match r {
            Ok(e) => return Ok(e),
            Err(e) => errors.push(e.to_string()),
        }
    }
    let ext = if is_frontend_file(path) { path.rsplit_once('.').map(|(_, e)| e).unwrap_or("") } else { "" };
    Err(crate::launch_file_error(ext, &errors))
}
