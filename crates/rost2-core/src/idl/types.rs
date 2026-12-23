//! Interface type model shared by the parser, the registry and the codec.

use std::fmt;
use std::sync::Arc;

/// Builtin ROS 2 primitive types.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Primitive {
    Bool,
    Byte,
    Char,
    Float32,
    Float64,
    Int8,
    Uint8,
    Int16,
    Uint16,
    Int32,
    Uint32,
    Int64,
    Uint64,
    /// `string` / `string<=N`
    String(Option<u32>),
    /// `wstring` / `wstring<=N`
    WString(Option<u32>),
}

impl Primitive {
    pub fn parse(s: &str) -> Option<Primitive> {
        use Primitive::*;
        Some(match s {
            "bool" => Bool,
            "byte" => Byte,
            "char" => Char,
            "float32" => Float32,
            "float64" => Float64,
            "int8" => Int8,
            "uint8" => Uint8,
            "int16" => Int16,
            "uint16" => Uint16,
            "int32" => Int32,
            "uint32" => Uint32,
            "int64" => Int64,
            "uint64" => Uint64,
            "string" => String(None),
            "wstring" => WString(None),
            _ => {
                if let Some(n) = s.strip_prefix("string<=") {
                    String(Some(n.parse().ok()?))
                } else if let Some(n) = s.strip_prefix("wstring<=") {
                    WString(Some(n.parse().ok()?))
                } else {
                    return None;
                }
            }
        })
    }

    /// Size and alignment in CDR for fixed-size primitives (None for strings).
    pub fn cdr_size(&self) -> Option<usize> {
        use Primitive::*;
        Some(match self {
            Bool | Byte | Char | Int8 | Uint8 => 1,
            Int16 | Uint16 => 2,
            Int32 | Uint32 | Float32 => 4,
            Int64 | Uint64 | Float64 => 8,
            String(_) | WString(_) => return None,
        })
    }

    pub fn is_string(&self) -> bool {
        matches!(self, Primitive::String(_) | Primitive::WString(_))
    }

    /// Name as written in .msg files.
    pub fn msg_name(&self) -> String {
        use Primitive::*;
        match self {
            Bool => "bool".into(),
            Byte => "byte".into(),
            Char => "char".into(),
            Float32 => "float32".into(),
            Float64 => "float64".into(),
            Int8 => "int8".into(),
            Uint8 => "uint8".into(),
            Int16 => "int16".into(),
            Uint16 => "uint16".into(),
            Int32 => "int32".into(),
            Uint32 => "uint32".into(),
            Int64 => "int64".into(),
            Uint64 => "uint64".into(),
            String(None) => "string".into(),
            String(Some(n)) => format!("string<={n}"),
            WString(None) => "wstring".into(),
            WString(Some(n)) => format!("wstring<={n}"),
        }
    }

    /// Python `array.array` typecode used by rclpy for numeric sequences.
    pub fn py_typecode(&self) -> Option<char> {
        use Primitive::*;
        Some(match self {
            Float32 => 'f',
            Float64 => 'd',
            Int8 => 'b',
            Uint8 => 'B',
            Int16 => 'h',
            Uint16 => 'H',
            Int32 => 'i',
            Uint32 => 'I',
            Int64 => 'q',
            Uint64 => 'Q',
            _ => return None,
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ArrayKind {
    Single,
    Fixed(usize),
    Unbounded,
    Bounded(usize),
}

impl ArrayKind {
    pub fn is_array(&self) -> bool {
        !matches!(self, ArrayKind::Single)
    }
    pub fn suffix(&self) -> String {
        match self {
            ArrayKind::Single => String::new(),
            ArrayKind::Fixed(n) => format!("[{n}]"),
            ArrayKind::Unbounded => "[]".into(),
            ArrayKind::Bounded(n) => format!("[<={n}]"),
        }
    }
}

/// Base type as written in a definition before resolution.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub enum BaseType {
    Prim(Primitive),
    /// `pkg/Name` (package may be inferred from the containing package).
    Named { pkg: String, name: String },
}

impl fmt::Display for BaseType {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            BaseType::Prim(p) => write!(f, "{}", p.msg_name()),
            BaseType::Named { pkg, name } => write!(f, "{pkg}/{name}"),
        }
    }
}

/// A field as parsed from text.
#[derive(Debug, Clone, PartialEq)]
pub struct FieldDef {
    pub name: String,
    pub base: BaseType,
    pub array: ArrayKind,
    /// Raw default value text, if any.
    pub default: Option<String>,
    /// Type exactly as written in the source (for `interface show`).
    pub written_type: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ConstantDef {
    pub name: String,
    pub ty: Primitive,
    /// Raw value text.
    pub value: String,
}

/// One message definition (a .msg file, or one section of .srv/.action).
#[derive(Debug, Clone, PartialEq)]
pub struct MessageDef {
    pub pkg: String,
    pub name: String,
    pub fields: Vec<FieldDef>,
    pub constants: Vec<ConstantDef>,
    /// Original text of this section (comments preserved), for `interface show`.
    pub text: String,
}

/// Kind of interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum InterfaceKind {
    Msg,
    Srv,
    Action,
}

impl InterfaceKind {
    pub fn as_str(&self) -> &'static str {
        match self {
            InterfaceKind::Msg => "msg",
            InterfaceKind::Srv => "srv",
            InterfaceKind::Action => "action",
        }
    }
    pub fn parse(s: &str) -> Option<Self> {
        match s {
            "msg" => Some(Self::Msg),
            "srv" => Some(Self::Srv),
            "action" => Some(Self::Action),
            _ => None,
        }
    }
}

/// Resolved, ready-to-use type tree.
#[derive(Debug)]
pub struct Schema {
    /// `pkg/msg/Name` (or `pkg/srv/Name_Request`, `pkg/action/Name_Goal`, ...)
    pub full_name: String,
    pub pkg: String,
    pub name: String,
    pub fields: Vec<Field>,
    pub constants: Vec<ConstantDef>,
    /// True when the definition had no fields and the ROS IDL dummy member
    /// `uint8 structure_needs_at_least_one_member` is used on the wire.
    pub empty: bool,
}

impl Schema {
    /// Interface namespace (`msg`, `srv`, `action`).
    pub fn namespace(&self) -> &str {
        self.full_name.split('/').nth(1).unwrap_or("msg")
    }
    /// Whether it has an unbounded `uint8[]`, also in nested messages
    /// (rosidl's `has_buffer_fields`).
    pub fn has_byte_sequence(&self) -> bool {
        self.fields.iter().any(|f| match &f.ty {
            FieldType::Prim(p) => matches!(p, Primitive::Uint8 | Primitive::Char) && f.array == ArrayKind::Unbounded,
            FieldType::Msg(s) => s.has_byte_sequence(),
        })
    }
    /// DDS type name: `pkg::msg::dds_::Name_`.
    pub fn dds_type_name(&self) -> String {
        format!("{}::{}::dds_::{}_", self.pkg, self.namespace(), self.name)
    }
    /// Python class path used by rclpy repr: `pkg.msg.Name`.
    pub fn py_name(&self) -> String {
        format!("{}.{}.{}", self.pkg, self.namespace(), self.name)
    }
    pub fn field(&self, name: &str) -> Option<&Field> {
        self.fields.iter().find(|f| f.name == name)
    }

    /// Name of the integer constant (with `prefix` stripped) whose value is
    /// `value`, e.g. `constant_name("STATUS_", 4)` → `SUCCEEDED` for
    /// `action_msgs/msg/GoalStatus`.
    pub fn constant_name(&self, prefix: &str, value: i128) -> Option<&str> {
        self.constants
            .iter()
            .find(|c| c.name.starts_with(prefix) && c.value.trim().parse::<i128>().ok() == Some(value))
            .map(|c| &c.name[prefix.len()..])
    }

    /// Integer value of a named constant.
    pub fn constant_value(&self, name: &str) -> Option<i128> {
        self.constants.iter().find(|c| c.name == name)?.value.trim().parse().ok()
    }
}

#[derive(Debug, Clone)]
pub enum FieldType {
    Prim(Primitive),
    Msg(Arc<Schema>),
}

impl FieldType {
    pub fn type_name(&self) -> String {
        match self {
            FieldType::Prim(p) => p.msg_name(),
            FieldType::Msg(s) => format!("{}/{}", s.pkg, s.name),
        }
    }
}

#[derive(Debug, Clone)]
pub struct Field {
    pub name: String,
    pub ty: FieldType,
    pub array: ArrayKind,
    pub default: Option<String>,
}
