//! ros2cli-compatible renderings of message values: YAML (`topic echo`),
//! CSV (`topic echo --csv`) and Python repr (`service call`).

pub mod numpy;
pub mod py;
pub mod yaml;

use crate::idl::{ArrayKind, Field, FieldType, Primitive};
use crate::value::{Array, Struct, Value};
use yaml::Node;

#[derive(Debug, Clone, Copy, Default)]
pub struct Options {
    pub truncate_length: Option<usize>,
    pub no_arr: bool,
    pub no_str: bool,
}

impl Options {
    /// ros2cli `topic echo` defaults (`--truncate-length 128`).
    pub fn echo_default() -> Self {
        Options { truncate_length: Some(128), no_arr: false, no_str: false }
    }
}

/// IDL spelling of a field's element type (as rosidl_parser names it).
pub fn idl_type_name(ty: &FieldType) -> String {
    match ty {
        FieldType::Msg(s) => format!("{}/{}/{}", s.pkg, s.namespace(), s.name),
        FieldType::Prim(p) => match p {
            Primitive::Bool => "boolean".into(),
            Primitive::Byte => "octet".into(),
            Primitive::Char => "uint8".into(),
            Primitive::Float32 => "float".into(),
            Primitive::Float64 => "double".into(),
            Primitive::String(_) => "string".into(),
            Primitive::WString(_) => "wstring".into(),
            other => other.msg_name(),
        },
    }
}

/// `__abbreviate_array_info` for `--no-arr`.
pub fn abbreviate_array(field: &Field, len: usize) -> String {
    let t = idl_type_name(&field.ty);
    match field.array {
        ArrayKind::Fixed(n) => format!("<array type: {t}[{n}]>"),
        ArrayKind::Bounded(n) => format!("<sequence type: {t}[{n}], length: {len}>"),
        _ => format!("<sequence type: {t}, length: {len}>"),
    }
}

fn truncate_str(s: &str, opts: &Options) -> String {
    if opts.no_str {
        return format!("<string length: <{}>>", s.chars().count());
    }
    match opts.truncate_length {
        Some(t) if s.chars().count() > t => {
            let mut out: String = s.chars().take(t).collect();
            out.push_str("...");
            out
        }
        _ => s.to_string(),
    }
}

fn byte_str(b: u8) -> String {
    char::from_u32(b as u32).unwrap().to_string()
}

/// Scalar value to node (Python `_convert_value` for primitives).
fn scalar_node(v: &Value, opts: &Options) -> Node {
    match v {
        Value::Bool(b) => Node::Bool(*b),
        Value::Byte(b) => Node::Str(byte_str(*b)),
        Value::Char(x) | Value::U8(x) => Node::Int(*x as i128),
        Value::I8(x) => Node::Int(*x as i128),
        Value::I16(x) => Node::Int(*x as i128),
        Value::U16(x) => Node::Int(*x as i128),
        Value::I32(x) => Node::Int(*x as i128),
        Value::U32(x) => Node::Int(*x as i128),
        Value::I64(x) => Node::Int(*x as i128),
        Value::U64(x) => Node::Int(*x as i128),
        Value::F32(x) => Node::Float(*x as f64),
        Value::F64(x) => Node::Float(*x),
        Value::String(s) | Value::WString(s) => Node::Str(truncate_str(s, opts)),
        Value::Struct(s) => struct_node(s, opts),
        Value::Array(a) => array_node(a, None, opts),
    }
}

fn array_node(a: &Array, field: Option<&Field>, opts: &Options) -> Node {
    if opts.no_arr
        && let Some(f) = field
    {
        return Node::Str(abbreviate_array(f, a.len()));
    }
    let n = a.len();
    let take = match opts.truncate_length {
        Some(t) if n > t => t,
        _ => n,
    };
    let mut items: Vec<Node> = Vec::with_capacity(take + 1);
    macro_rules! ints {
        ($v:expr) => {
            items.extend($v[..take].iter().map(|x| Node::Int(*x as i128)))
        };
    }
    match a {
        Array::Bool(v) => items.extend(v[..take].iter().map(|b| Node::Bool(*b))),
        Array::Byte(v) => items.extend(v[..take].iter().map(|b| Node::Str(byte_str(*b)))),
        Array::Char(v) | Array::U8(v) => ints!(v),
        Array::I8(v) => ints!(v),
        Array::I16(v) => ints!(v),
        Array::U16(v) => ints!(v),
        Array::I32(v) => ints!(v),
        Array::U32(v) => ints!(v),
        Array::I64(v) => ints!(v),
        Array::U64(v) => ints!(v),
        Array::F32(v) => items.extend(v[..take].iter().map(|x| Node::Float(*x as f64))),
        Array::F64(v) => items.extend(v[..take].iter().map(|x| Node::Float(*x))),
        Array::String(v) | Array::WString(v) => items.extend(v[..take].iter().map(|s| Node::Str(truncate_str(s, opts)))),
        Array::Struct(v) => items.extend(v[..take].iter().map(|s| struct_node(s, opts))),
    }
    if take < n {
        items.push(Node::Str("...".into()));
    }
    Node::Seq(items)
}

/// `message_to_ordereddict`.
pub fn struct_node(s: &Struct, opts: &Options) -> Node {
    Node::Map(
        s.iter()
            .map(|(f, v)| {
                let n = match v {
                    Value::Array(a) => array_node(a, Some(f), opts),
                    other => scalar_node(other, opts),
                };
                (f.name.clone(), n)
            })
            .collect(),
    )
}

/// `message_to_yaml` (what `ros2 topic echo` prints before `---`).
pub fn to_yaml(s: &Struct, opts: &Options, flow_style: bool) -> String {
    yaml::dump_message(&struct_node(s, opts), flow_style)
}

/// Any value (e.g. a `--field` selection) as YAML or Python `str()`.
pub fn value_to_node(v: &Value, opts: &Options) -> Node {
    scalar_node(v, opts)
}

// ---------------------------------------------------------------- CSV -----

fn csv_scalar(v: &Value, numpy_elem: bool, opts: &Options) -> String {
    match v {
        Value::Bool(b) => if *b { "True".into() } else { "False".into() },
        Value::Byte(b) => py::bytes_repr(&[*b]),
        Value::F32(x) if numpy_elem => py::numpy_f32_str(*x),
        Value::F32(x) => py::float_repr(*x as f64),
        Value::F64(x) => py::float_repr(*x),
        Value::String(s) | Value::WString(s) => truncate_str(s, opts),
        Value::Struct(s) => to_csv(s, opts),
        Value::Array(a) => csv_array(a, None, false, opts),
        other => other.as_i128().map(|i| i.to_string()).unwrap_or_default(),
    }
}

fn csv_array(a: &Array, field: Option<&Field>, numpy: bool, opts: &Options) -> String {
    if opts.no_arr
        && let Some(f) = field
    {
        return abbreviate_array(f, a.len());
    }
    let mut r = String::new();
    for (i, v) in a.iter().enumerate() {
        if !r.is_empty() {
            r.push(',');
        }
        if let Some(t) = opts.truncate_length
            && i >= t
        {
            r.push_str("...");
            break;
        }
        r.push_str(&csv_scalar(&v, numpy, opts));
    }
    r
}

/// Fixed-size numeric arrays are numpy arrays in rclpy.
fn is_numpy_field(f: &Field) -> bool {
    matches!(f.array, ArrayKind::Fixed(_))
        && matches!(&f.ty, FieldType::Prim(p) if p.py_typecode().is_some() || *p == Primitive::Char)
}

/// `message_to_csv`.
pub fn to_csv(s: &Struct, opts: &Options) -> String {
    let mut result = String::new();
    for (f, v) in s.iter() {
        if !result.is_empty() {
            result.push(',');
        }
        match v {
            Value::Array(a) => result.push_str(&csv_array(a, Some(f), is_numpy_field(f), opts)),
            other => result.push_str(&csv_scalar(other, false, opts)),
        }
    }
    result
}

// ---------------------------------------------------------------- repr ----

fn repr_scalar(v: &Value) -> String {
    match v {
        Value::Bool(b) => if *b { "True".into() } else { "False".into() },
        Value::Byte(b) => py::bytes_repr(&[*b]),
        Value::F32(x) => py::float_repr(*x as f64),
        Value::F64(x) => py::float_repr(*x),
        Value::String(s) | Value::WString(s) => py::str_repr(s),
        Value::Struct(s) => to_repr(s),
        Value::Array(a) => repr_list(a),
        other => other.as_i128().map(|i| i.to_string()).unwrap_or_default(),
    }
}

fn repr_list(a: &Array) -> String {
    let items: Vec<String> = a.iter().map(|v| repr_scalar(&v)).collect();
    format!("[{}]", items.join(", "))
}

/// rclpy message `__repr__`.
pub fn to_repr(s: &Struct) -> String {
    let args: Vec<String> = s
        .iter()
        .map(|(f, v)| {
            let val = match v {
                Value::Array(a) if is_numpy_field(f) => numpy::array_repr(a),
                Value::Array(a) => repr_list(a),
                other => repr_scalar(other),
            };
            format!("{}={}", f.name, val)
        })
        .collect();
    format!("{}({})", s.schema.py_name(), args.join(", "))
}

/// Python `str()` of a value, as `print(submsg)` shows for `--field` on a
/// non-message field.
pub fn py_str(v: &Value, field: Option<&Field>) -> String {
    match v {
        Value::String(s) | Value::WString(s) => s.clone(),
        Value::Array(a) => match field {
            Some(f) if is_numpy_field(f) => numpy::array_str(a),
            _ => match a {
                Array::U8(_) | Array::Char(_) | Array::I8(_) | Array::I16(_) | Array::U16(_) | Array::I32(_) | Array::U32(_) | Array::I64(_) | Array::U64(_) | Array::F32(_) | Array::F64(_) => {
                    let code = match a {
                        Array::U8(_) | Array::Char(_) => 'B',
                        Array::I8(_) => 'b',
                        Array::I16(_) => 'h',
                        Array::U16(_) => 'H',
                        Array::I32(_) => 'i',
                        Array::U32(_) => 'I',
                        Array::I64(_) => 'q',
                        Array::U64(_) => 'Q',
                        Array::F32(_) => 'f',
                        _ => 'd',
                    };
                    if a.is_empty() { format!("array('{code}')") } else { format!("array('{code}', {})", repr_list(a)) }
                }
                _ => repr_list(a),
            },
        },
        other => repr_scalar(other),
    }
}
