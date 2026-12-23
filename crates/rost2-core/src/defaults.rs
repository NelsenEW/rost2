//! Default values written in message definitions (`int32 x 5`,
//! `float64[3] v [1.0, 2.0, 3.0]`, `string s "hello"`).

use crate::idl::{Field, FieldType, Primitive};
use crate::input::{InputOptions, prim, value_for_field};
use crate::value::Value;
use anyhow::Result;
use yaml_rust2::Yaml;

/// Parse a default value for `field`.
pub fn parse_default(field: &Field, text: &str) -> Result<Value> {
    let opts = InputOptions {
        expand_header_auto: false,
        expand_time_now: false,
        now: (0, 0),
    };
    // Unquoted string defaults are taken literally.
    if !field.array.is_array()
        && let FieldType::Prim(p @ (Primitive::String(_) | Primitive::WString(_))) = field.ty
    {
        return prim(p, &Yaml::String(unquote(text)));
    }
    let y = crate::yaml11::load(text)?
        .into_iter()
        .next()
        .unwrap_or(Yaml::Null);
    value_for_field(field, &y, None, &opts)
}

/// Remove matching single/double quotes and resolve simple escapes.
pub fn unquote(text: &str) -> String {
    let t = text.trim();
    let b = t.as_bytes();
    if b.len() >= 2 && (b[0] == b'"' || b[0] == b'\'') && b[b.len() - 1] == b[0] {
        let inner = &t[1..t.len() - 1];
        let q = b[0] as char;
        let mut out = String::with_capacity(inner.len());
        let mut chars = inner.chars();
        while let Some(c) = chars.next() {
            if c == '\\' {
                match chars.next() {
                    Some(n) if n == q || n == '\\' => out.push(n),
                    Some(n) => {
                        out.push('\\');
                        out.push(n);
                    }
                    None => out.push('\\'),
                }
            } else {
                out.push(c);
            }
        }
        out
    } else {
        t.to_string()
    }
}
