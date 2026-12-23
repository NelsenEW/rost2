//! YAML 1.1 loading with PyYAML's `safe_load` scalar semantics.
//!
//! ros2cli parses every YAML argument (`topic pub` values, `service call`
//! requests, `param set` values, parameter files) with PyYAML, which follows
//! YAML 1.1: `yes`/`on`/`off` are booleans, `017` is octal, `1:30` is 90 and
//! `1e3` is a string. yaml-rust2 implements YAML 1.2, so we drive its event
//! parser and resolve plain scalars ourselves.

use crate::format::yaml::{resolves_float, resolves_int};
use yaml_rust2::parser::{Event, MarkedEventReceiver, Parser, Tag};
use yaml_rust2::scanner::{Marker, ScanError, TScalarStyle};
use yaml_rust2::yaml::Hash;
use yaml_rust2::Yaml;

/// PyYAML `bool` resolver values.
const TRUE_WORDS: &[&str] = &["yes", "Yes", "YES", "true", "True", "TRUE", "on", "On", "ON"];
const FALSE_WORDS: &[&str] = &["no", "No", "NO", "false", "False", "FALSE", "off", "Off", "OFF"];
/// PyYAML `null` resolver values (plus the empty plain scalar).
const NULL_WORDS: &[&str] = &["", "~", "null", "Null", "NULL"];

/// Python `int()` of a YAML 1.1 integer literal (PyYAML `construct_yaml_int`).
fn construct_int(s: &str) -> Option<i64> {
    let t = s.replace('_', "");
    let (neg, body) = match t.strip_prefix('-') {
        Some(b) => (true, b.to_string()),
        None => (false, t.strip_prefix('+').unwrap_or(&t).to_string()),
    };
    let v: i128 = if body == "0" {
        0
    } else if let Some(b) = body.strip_prefix("0b") {
        i128::from_str_radix(b, 2).ok()?
    } else if let Some(h) = body.strip_prefix("0x") {
        i128::from_str_radix(h, 16).ok()?
    } else if body.starts_with('0') {
        i128::from_str_radix(&body[1..], 8).ok()?
    } else if body.contains(':') {
        // base 60: 1:30 == 90
        body.split(':').try_fold(0i128, |acc, d| Some(acc * 60 + d.parse::<i128>().ok()?))?
    } else {
        body.parse().ok()?
    };
    i64::try_from(if neg { -v } else { v }).ok()
}

/// PyYAML `construct_yaml_float`.
fn construct_float(s: &str) -> Option<f64> {
    let t = s.replace('_', "").to_lowercase();
    let (sign, body) = match t.strip_prefix('-') {
        Some(b) => (-1.0, b.to_string()),
        None => (1.0, t.strip_prefix('+').unwrap_or(&t).to_string()),
    };
    if body == ".inf" {
        return Some(sign * f64::INFINITY);
    }
    if body == ".nan" {
        return Some(f64::NAN);
    }
    if body.contains(':') {
        let mut v = 0.0;
        for d in body.split(':') {
            v = v * 60.0 + d.parse::<f64>().ok()?;
        }
        return Some(sign * v);
    }
    body.parse::<f64>().ok().map(|v| sign * v)
}

/// Resolve a plain scalar like PyYAML's implicit resolvers.
pub fn resolve_plain(s: &str) -> Yaml {
    if NULL_WORDS.contains(&s) {
        return Yaml::Null;
    }
    if TRUE_WORDS.contains(&s) {
        return Yaml::Boolean(true);
    }
    if FALSE_WORDS.contains(&s) {
        return Yaml::Boolean(false);
    }
    if resolves_int(s)
        && let Some(i) = construct_int(s)
    {
        return Yaml::Integer(i);
    }
    if resolves_float(s)
        && let Some(f) = construct_float(s)
    {
        // Keep a representation that round-trips through `Yaml::as_f64`.
        return Yaml::Real(if f.is_nan() {
            ".nan".into()
        } else if f.is_infinite() {
            if f > 0.0 { ".inf".into() } else { "-.inf".into() }
        } else {
            format!("{f:?}")
        });
    }
    // timestamps, '<<', '=' and everything else stay strings
    Yaml::String(s.to_string())
}

fn resolve_tagged(s: String, tag: &Tag) -> Yaml {
    match tag.suffix.as_str() {
        "str" => Yaml::String(s),
        "int" => construct_int(&s).map(Yaml::Integer).unwrap_or(Yaml::BadValue),
        "float" => construct_float(&s).map(|f| Yaml::Real(format!("{f:?}"))).unwrap_or(Yaml::BadValue),
        "bool" => match s.as_str() {
            w if TRUE_WORDS.contains(&w) => Yaml::Boolean(true),
            w if FALSE_WORDS.contains(&w) => Yaml::Boolean(false),
            _ => Yaml::BadValue,
        },
        "null" => Yaml::Null,
        _ => Yaml::String(s),
    }
}

#[derive(Default)]
struct Loader {
    docs: Vec<Yaml>,
    stack: Vec<(Yaml, usize)>,
    keys: Vec<Option<Yaml>>,
    anchors: std::collections::HashMap<usize, Yaml>,
}

impl Loader {
    fn insert(&mut self, node: Yaml, anchor: usize) {
        if anchor > 0 {
            self.anchors.insert(anchor, node.clone());
        }
        match self.stack.last_mut() {
            None => self.docs.push(node),
            Some((Yaml::Array(a), _)) => a.push(node),
            Some((Yaml::Hash(h), _)) => {
                let slot = self.keys.last_mut().unwrap();
                match slot.take() {
                    None => *slot = Some(node),
                    Some(k) => {
                        h.insert(k, node);
                    }
                }
            }
            Some(_) => unreachable!(),
        }
    }
}

impl MarkedEventReceiver for Loader {
    fn on_event(&mut self, ev: Event, _mark: Marker) {
        match ev {
            Event::SequenceStart(anchor, _) => self.stack.push((Yaml::Array(vec![]), anchor)),
            Event::MappingStart(anchor, _) => {
                self.stack.push((Yaml::Hash(Hash::new()), anchor));
                self.keys.push(None);
            }
            Event::SequenceEnd => {
                let (node, anchor) = self.stack.pop().unwrap();
                self.insert(node, anchor);
            }
            Event::MappingEnd => {
                self.keys.pop();
                let (node, anchor) = self.stack.pop().unwrap();
                self.insert(node, anchor);
            }
            Event::Scalar(v, style, anchor, tag) => {
                let node = match (&tag, style) {
                    (Some(t), _) => resolve_tagged(v, t),
                    (None, TScalarStyle::Plain) => resolve_plain(&v),
                    (None, _) => Yaml::String(v),
                };
                self.insert(node, anchor);
            }
            Event::Alias(id) => {
                let node = self.anchors.get(&id).cloned().unwrap_or(Yaml::BadValue);
                self.insert(node, 0);
            }
            _ => {}
        }
    }
}

/// Load all documents from a YAML string with YAML 1.1 / PyYAML semantics.
pub fn load(text: &str) -> Result<Vec<Yaml>, ScanError> {
    let mut loader = Loader::default();
    Parser::new_from_str(text).load(&mut loader, true)?;
    Ok(loader.docs)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pyyaml_scalar_semantics() {
        let d = load("{a: yes, b: 'yes', c: 017, d: 1:30, e: 1e3, f: 1.5e+3, f2: 1.5e3, g: 0x1F, h: ~, i: .inf, j: 2026-12-04, k: 1_000, l: [on, off]}").unwrap();
        let h = &d[0];
        assert_eq!(h["a"], Yaml::Boolean(true));
        assert_eq!(h["b"], Yaml::String("yes".into()));
        assert_eq!(h["c"], Yaml::Integer(15));
        assert_eq!(h["d"], Yaml::Integer(90));
        assert_eq!(h["e"], Yaml::String("1e3".into()));
        assert_eq!(h["f"].as_f64(), Some(1500.0));
        // PyYAML quirk: the exponent needs a sign, so this is a string.
        assert_eq!(h["f2"], Yaml::String("1.5e3".into()));
        assert_eq!(h["g"], Yaml::Integer(31));
        assert_eq!(h["h"], Yaml::Null);
        assert_eq!(h["i"].as_f64(), Some(f64::INFINITY));
        assert_eq!(h["j"], Yaml::String("2026-12-04".into()));
        assert_eq!(h["k"], Yaml::Integer(1000));
        assert_eq!(h["l"], Yaml::Array(vec![Yaml::Boolean(true), Yaml::Boolean(false)]));
    }
}
