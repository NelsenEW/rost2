//! Build message values from YAML, mirroring
//! `rosidl_runtime_py.set_message_fields` (used by `topic pub`,
//! `service call`, `action send_goal`).

use crate::idl::{ArrayKind, Field, FieldType, Primitive, Schema};
use crate::value::{Array, Struct, Value};
use anyhow::{Result, anyhow, bail};
use std::sync::Arc;
use yaml_rust2::Yaml;

/// Options for keyword expansion.
#[derive(Clone, Copy)]
pub struct InputOptions {
    /// Expand `header: auto` to a Header stamped with the current time.
    pub expand_header_auto: bool,
    /// Expand `stamp: now` for builtin_interfaces/Time fields.
    pub expand_time_now: bool,
    /// Current time (sec, nanosec) used for expansions.
    pub now: (i32, u32),
}

impl Default for InputOptions {
    fn default() -> Self {
        let d = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default();
        InputOptions {
            expand_header_auto: true,
            expand_time_now: true,
            now: (d.as_secs() as i32, d.subsec_nanos()),
        }
    }
}

/// Parse a YAML document (an empty string means `{}`).
pub fn parse_yaml(text: &str) -> Result<Yaml> {
    let text = text.trim();
    if text.is_empty() {
        return Ok(Yaml::Hash(Default::default()));
    }
    // PyYAML (YAML 1.1) semantics, like ros2cli.
    let mut docs = crate::yaml11::load(text).map_err(|e| anyhow!("the passed value needs to be a dictionary in YAML format: {e}"))?;
    Ok(if docs.is_empty() {
        Yaml::Hash(Default::default())
    } else {
        docs.swap_remove(0)
    })
}

/// Create a message of `schema` from YAML text, starting from defaults.
pub fn message_from_yaml_str(schema: &Arc<Schema>, text: &str, opts: &InputOptions) -> Result<Struct> {
    let y = parse_yaml(text)?;
    let mut msg = Struct::default_for(schema);
    match &y {
        Yaml::Hash(_) => set_fields(&mut msg, &y, opts)?,
        Yaml::Null => {}
        _ => bail!("The passed value needs to be a dictionary in YAML format"),
    }
    Ok(msg)
}

/// Apply a YAML mapping onto an existing message.
pub fn set_fields(msg: &mut Struct, y: &Yaml, opts: &InputOptions) -> Result<()> {
    let Yaml::Hash(h) = y else {
        bail!("expected a dictionary for message '{}'", msg.schema.full_name);
    };
    for (k, v) in h {
        let key = match k {
            Yaml::String(s) => s.clone(),
            Yaml::Integer(i) => i.to_string(),
            other => bail!("invalid field key {other:?}"),
        };
        let idx = msg
            .schema
            .fields
            .iter()
            .position(|f| f.name == key)
            .ok_or_else(|| anyhow!("{} object has no attribute '{key}'", msg.schema.py_name().rsplit('.').next().unwrap_or("")))?;
        let field = msg.schema.fields[idx].clone();
        let new = value_for_field(&field, v, Some(&msg.fields[idx]), opts)
            .map_err(|e| anyhow!("Failed to populate field '{key}': {e}"))?;
        msg.fields[idx] = new;
    }
    Ok(())
}

/// Convert YAML to the value of a whole field (array-aware).
pub fn value_for_field(field: &Field, y: &Yaml, current: Option<&Value>, opts: &InputOptions) -> Result<Value> {
    if !field.array.is_array() {
        return single(&field.ty, y, current, opts);
    }
    let items: Vec<Yaml> = match y {
        Yaml::Array(a) => a.clone(),
        // rclpy accepts bytes/str for uint8[]/byte[] fields.
        Yaml::String(s) if matches!(field.ty, FieldType::Prim(Primitive::Uint8 | Primitive::Byte | Primitive::Char)) => {
            s.bytes().map(|b| Yaml::Integer(b as i64)).collect()
        }
        Yaml::Null => vec![],
        other => bail!("expected a list, got {}", yaml_kind(other)),
    };
    match field.array {
        ArrayKind::Fixed(n) if items.len() != n => {
            bail!("expected exactly {n} elements, got {}", items.len())
        }
        ArrayKind::Bounded(n) if items.len() > n => {
            bail!("expected at most {n} elements, got {}", items.len())
        }
        _ => {}
    }
    let mut arr = Array::empty_for(&field.ty);
    for item in &items {
        let v = single(&field.ty, item, None, opts)?;
        if !arr.push(v) {
            bail!("type mismatch in array element");
        }
    }
    Ok(Value::Array(arr))
}

fn yaml_kind(y: &Yaml) -> &'static str {
    match y {
        Yaml::Real(_) => "float",
        Yaml::Integer(_) => "int",
        Yaml::String(_) => "str",
        Yaml::Boolean(_) => "bool",
        Yaml::Array(_) => "list",
        Yaml::Hash(_) => "dict",
        Yaml::Null => "None",
        _ => "value",
    }
}

fn single(ty: &FieldType, y: &Yaml, current: Option<&Value>, opts: &InputOptions) -> Result<Value> {
    match ty {
        FieldType::Prim(p) => prim(*p, y),
        FieldType::Msg(schema) => {
            let mut s = match current {
                Some(Value::Struct(s)) => s.clone(),
                _ => Struct::default_for(schema),
            };
            if let Yaml::String(kw) = y {
                if kw == "auto" && opts.expand_header_auto && schema.full_name == "std_msgs/msg/Header" {
                    let mut h = Struct::default_for(schema);
                    if let Some(Value::Struct(st)) = h.get_mut("stamp") {
                        set_time(st, opts.now);
                    }
                    return Ok(Value::Struct(h));
                }
                if kw == "now" && opts.expand_time_now && schema.full_name == "builtin_interfaces/msg/Time" {
                    set_time(&mut s, opts.now);
                    return Ok(Value::Struct(s));
                }
            }
            match y {
                Yaml::Hash(_) => set_fields(&mut s, y, opts)?,
                Yaml::Null => {}
                other => bail!("expected a dictionary for '{}', got {}", schema.full_name, yaml_kind(other)),
            }
            Ok(Value::Struct(s))
        }
    }
}

fn set_time(st: &mut Struct, now: (i32, u32)) {
    if let Some(v) = st.get_mut("sec") {
        *v = Value::I32(now.0);
    }
    if let Some(v) = st.get_mut("nanosec") {
        *v = Value::U32(now.1);
    }
}

fn as_int(y: &Yaml) -> Result<i128> {
    Ok(match y {
        Yaml::Integer(i) => *i as i128,
        Yaml::Boolean(b) => *b as i128,
        Yaml::Real(r) => {
            let f: f64 = r.parse().map_err(|_| anyhow!("invalid number '{r}'"))?;
            if f.fract() != 0.0 {
                bail!("expected an integer, got {r}");
            }
            f as i128
        }
        Yaml::String(s) => parse_int_text(s)?,
        other => bail!("expected an integer, got {}", yaml_kind(other)),
    })
}

fn parse_int_text(s: &str) -> Result<i128> {
    let t = s.trim();
    let (neg, body) = match t.strip_prefix('-') {
        Some(b) => (true, b),
        None => (false, t.strip_prefix('+').unwrap_or(t)),
    };
    let v = if let Some(h) = body.strip_prefix("0x").or_else(|| body.strip_prefix("0X")) {
        i128::from_str_radix(h, 16)?
    } else if let Some(o) = body.strip_prefix("0o") {
        i128::from_str_radix(o, 8)?
    } else if let Some(b) = body.strip_prefix("0b") {
        i128::from_str_radix(b, 2)?
    } else {
        body.parse::<i128>().map_err(|_| anyhow!("invalid literal for int(): '{s}'"))?
    };
    Ok(if neg { -v } else { v })
}

fn as_float(y: &Yaml) -> Result<f64> {
    Ok(match y {
        Yaml::Real(r) => parse_float_text(r)?,
        Yaml::Integer(i) => *i as f64,
        Yaml::Boolean(b) => *b as u8 as f64,
        Yaml::String(s) => parse_float_text(s)?,
        other => bail!("expected a float, got {}", yaml_kind(other)),
    })
}

fn parse_float_text(s: &str) -> Result<f64> {
    let t = s.trim();
    let lower = t.to_ascii_lowercase();
    Ok(match lower.as_str() {
        ".inf" | "+.inf" | "inf" | "+inf" | "infinity" => f64::INFINITY,
        "-.inf" | "-inf" | "-infinity" => f64::NEG_INFINITY,
        ".nan" | "nan" => f64::NAN,
        _ => t.parse::<f64>().map_err(|_| anyhow!("could not convert string to float: '{s}'"))?,
    })
}

fn ranged<T: TryFrom<i128>>(v: i128, name: &str) -> Result<T> {
    T::try_from(v).map_err(|_| anyhow!("value {v} out of range for {name}"))
}

/// Convert a YAML scalar to a primitive value.
pub fn prim(p: Primitive, y: &Yaml) -> Result<Value> {
    Ok(match p {
        Primitive::Bool => Value::Bool(match y {
            Yaml::Boolean(b) => *b,
            Yaml::Integer(i) => *i != 0,
            Yaml::String(s) => match s.to_ascii_lowercase().as_str() {
                "true" | "yes" | "on" | "1" => true,
                "false" | "no" | "off" | "0" | "" => false,
                _ => bail!("invalid boolean '{s}'"),
            },
            other => bail!("expected a bool, got {}", yaml_kind(other)),
        }),
        Primitive::Byte | Primitive::Char => {
            let v = match y {
                Yaml::String(s) if s.chars().count() == 1 => s.chars().next().unwrap() as i128,
                _ => as_int(y)?,
            };
            let b = ranged::<u8>(v, p.msg_name().as_str())?;
            if p == Primitive::Byte { Value::Byte(b) } else { Value::Char(b) }
        }
        Primitive::Int8 => Value::I8(ranged(as_int(y)?, "int8")?),
        Primitive::Uint8 => Value::U8(ranged(as_int(y)?, "uint8")?),
        Primitive::Int16 => Value::I16(ranged(as_int(y)?, "int16")?),
        Primitive::Uint16 => Value::U16(ranged(as_int(y)?, "uint16")?),
        Primitive::Int32 => Value::I32(ranged(as_int(y)?, "int32")?),
        Primitive::Uint32 => Value::U32(ranged(as_int(y)?, "uint32")?),
        Primitive::Int64 => Value::I64(ranged(as_int(y)?, "int64")?),
        Primitive::Uint64 => Value::U64(ranged(as_int(y)?, "uint64")?),
        Primitive::Float32 => Value::F32(as_float(y)? as f32),
        Primitive::Float64 => Value::F64(as_float(y)?),
        Primitive::String(bound) | Primitive::WString(bound) => {
            let s = match y {
                Yaml::String(s) => s.clone(),
                Yaml::Integer(i) => i.to_string(),
                Yaml::Real(r) => r.clone(),
                Yaml::Boolean(b) => if *b { "True".into() } else { "False".into() },
                Yaml::Null => "None".into(),
                other => bail!("expected a string, got {}", yaml_kind(other)),
            };
            if let Some(n) = bound
                && s.chars().count() > n as usize
            {
                bail!("string exceeds the maximum length of {n}");
            }
            if matches!(p, Primitive::String(_)) { Value::String(s) } else { Value::WString(s) }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::idl::{AmentIndex, Registry};

    #[test]
    fn builds_time_from_yaml() {
        let r = Registry::new(AmentIndex::with_prefixes(vec![]));
        let s = r.resolve("builtin_interfaces/msg/Time").unwrap();
        let m = message_from_yaml_str(&s, "{sec: 5, nanosec: 7}", &InputOptions::default()).unwrap();
        assert_eq!(m.get("sec"), Some(&Value::I32(5)));
        assert!(message_from_yaml_str(&s, "{bogus: 1}", &InputOptions::default()).is_err());
        assert!(message_from_yaml_str(&s, "{sec: 99999999999}", &InputOptions::default()).is_err());
    }
}
