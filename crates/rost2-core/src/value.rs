//! Dynamically typed ROS message values.
//!
//! Sequences of primitives are stored in typed vectors (`Array::F32` etc.) so
//! that large payloads such as images and point clouds decode with bulk copies
//! instead of one heap object per element.

use crate::idl::{ArrayKind, Field, FieldType, Primitive, Schema};
use std::sync::Arc;

#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Bool(bool),
    Byte(u8),
    Char(u8),
    I8(i8),
    U8(u8),
    I16(i16),
    U16(u16),
    I32(i32),
    U32(u32),
    I64(i64),
    U64(u64),
    F32(f32),
    F64(f64),
    String(String),
    WString(String),
    Struct(Struct),
    Array(Array),
}

#[derive(Debug, Clone)]
pub struct Struct {
    pub schema: Arc<Schema>,
    /// One value per `schema.fields` entry, in order.
    pub fields: Vec<Value>,
}

impl PartialEq for Struct {
    fn eq(&self, other: &Self) -> bool {
        self.schema.full_name == other.schema.full_name && self.fields == other.fields
    }
}

impl Struct {
    pub fn get(&self, name: &str) -> Option<&Value> {
        let i = self.schema.fields.iter().position(|f| f.name == name)?;
        self.fields.get(i)
    }
    pub fn get_mut(&mut self, name: &str) -> Option<&mut Value> {
        let i = self.schema.fields.iter().position(|f| f.name == name)?;
        self.fields.get_mut(i)
    }
    pub fn iter(&self) -> impl Iterator<Item = (&Field, &Value)> {
        self.schema.fields.iter().zip(self.fields.iter())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum Array {
    Bool(Vec<bool>),
    Byte(Vec<u8>),
    Char(Vec<u8>),
    I8(Vec<i8>),
    U8(Vec<u8>),
    I16(Vec<i16>),
    U16(Vec<u16>),
    I32(Vec<i32>),
    U32(Vec<u32>),
    I64(Vec<i64>),
    U64(Vec<u64>),
    F32(Vec<f32>),
    F64(Vec<f64>),
    String(Vec<String>),
    WString(Vec<String>),
    Struct(Vec<Struct>),
}

macro_rules! arr_dispatch {
    ($self:expr, $v:ident => $e:expr) => {
        match $self {
            Array::Bool($v) => $e,
            Array::Byte($v) => $e,
            Array::Char($v) => $e,
            Array::I8($v) => $e,
            Array::U8($v) => $e,
            Array::I16($v) => $e,
            Array::U16($v) => $e,
            Array::I32($v) => $e,
            Array::U32($v) => $e,
            Array::I64($v) => $e,
            Array::U64($v) => $e,
            Array::F32($v) => $e,
            Array::F64($v) => $e,
            Array::String($v) => $e,
            Array::WString($v) => $e,
            Array::Struct($v) => $e,
        }
    };
}

impl Array {
    pub fn len(&self) -> usize {
        arr_dispatch!(self, v => v.len())
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Element `i` as a standalone value.
    pub fn get(&self, i: usize) -> Option<Value> {
        Some(match self {
            Array::Bool(v) => Value::Bool(*v.get(i)?),
            Array::Byte(v) => Value::Byte(*v.get(i)?),
            Array::Char(v) => Value::Char(*v.get(i)?),
            Array::I8(v) => Value::I8(*v.get(i)?),
            Array::U8(v) => Value::U8(*v.get(i)?),
            Array::I16(v) => Value::I16(*v.get(i)?),
            Array::U16(v) => Value::U16(*v.get(i)?),
            Array::I32(v) => Value::I32(*v.get(i)?),
            Array::U32(v) => Value::U32(*v.get(i)?),
            Array::I64(v) => Value::I64(*v.get(i)?),
            Array::U64(v) => Value::U64(*v.get(i)?),
            Array::F32(v) => Value::F32(*v.get(i)?),
            Array::F64(v) => Value::F64(*v.get(i)?),
            Array::String(v) => Value::String(v.get(i)?.clone()),
            Array::WString(v) => Value::WString(v.get(i)?.clone()),
            Array::Struct(v) => Value::Struct(v.get(i)?.clone()),
        })
    }

    pub fn iter(&self) -> impl Iterator<Item = Value> + '_ {
        (0..self.len()).map(move |i| self.get(i).unwrap())
    }

    /// Empty array for an element type.
    pub fn empty_for(ty: &FieldType) -> Array {
        match ty {
            FieldType::Msg(_) => Array::Struct(vec![]),
            FieldType::Prim(p) => match p {
                Primitive::Bool => Array::Bool(vec![]),
                Primitive::Byte => Array::Byte(vec![]),
                Primitive::Char => Array::Char(vec![]),
                Primitive::Int8 => Array::I8(vec![]),
                Primitive::Uint8 => Array::U8(vec![]),
                Primitive::Int16 => Array::I16(vec![]),
                Primitive::Uint16 => Array::U16(vec![]),
                Primitive::Int32 => Array::I32(vec![]),
                Primitive::Uint32 => Array::U32(vec![]),
                Primitive::Int64 => Array::I64(vec![]),
                Primitive::Uint64 => Array::U64(vec![]),
                Primitive::Float32 => Array::F32(vec![]),
                Primitive::Float64 => Array::F64(vec![]),
                Primitive::String(_) => Array::String(vec![]),
                Primitive::WString(_) => Array::WString(vec![]),
            },
        }
    }

    /// Push a value; returns false on type mismatch.
    pub fn push(&mut self, v: Value) -> bool {
        match (self, v) {
            (Array::Bool(a), Value::Bool(x)) => a.push(x),
            (Array::Byte(a), Value::Byte(x)) => a.push(x),
            (Array::Char(a), Value::Char(x)) => a.push(x),
            (Array::I8(a), Value::I8(x)) => a.push(x),
            (Array::U8(a), Value::U8(x)) => a.push(x),
            (Array::I16(a), Value::I16(x)) => a.push(x),
            (Array::U16(a), Value::U16(x)) => a.push(x),
            (Array::I32(a), Value::I32(x)) => a.push(x),
            (Array::U32(a), Value::U32(x)) => a.push(x),
            (Array::I64(a), Value::I64(x)) => a.push(x),
            (Array::U64(a), Value::U64(x)) => a.push(x),
            (Array::F32(a), Value::F32(x)) => a.push(x),
            (Array::F64(a), Value::F64(x)) => a.push(x),
            (Array::String(a), Value::String(x)) => a.push(x),
            (Array::WString(a), Value::WString(x)) => a.push(x),
            (Array::Struct(a), Value::Struct(x)) => a.push(x),
            _ => return false,
        }
        true
    }
}

impl Value {
    /// Zero value of a primitive.
    pub fn zero(p: Primitive) -> Value {
        match p {
            Primitive::Bool => Value::Bool(false),
            Primitive::Byte => Value::Byte(0),
            Primitive::Char => Value::Char(0),
            Primitive::Int8 => Value::I8(0),
            Primitive::Uint8 => Value::U8(0),
            Primitive::Int16 => Value::I16(0),
            Primitive::Uint16 => Value::U16(0),
            Primitive::Int32 => Value::I32(0),
            Primitive::Uint32 => Value::U32(0),
            Primitive::Int64 => Value::I64(0),
            Primitive::Uint64 => Value::U64(0),
            Primitive::Float32 => Value::F32(0.0),
            Primitive::Float64 => Value::F64(0.0),
            Primitive::String(_) => Value::String(String::new()),
            Primitive::WString(_) => Value::WString(String::new()),
        }
    }

    /// Value of a single (non-array) element with no default.
    pub fn zero_of(ty: &FieldType) -> Value {
        match ty {
            FieldType::Prim(p) => Value::zero(*p),
            FieldType::Msg(s) => Value::Struct(Struct::default_for(s)),
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        Some(match self {
            Value::Bool(b) => *b as u8 as f64,
            Value::Byte(x) | Value::Char(x) | Value::U8(x) => *x as f64,
            Value::I8(x) => *x as f64,
            Value::I16(x) => *x as f64,
            Value::U16(x) => *x as f64,
            Value::I32(x) => *x as f64,
            Value::U32(x) => *x as f64,
            Value::I64(x) => *x as f64,
            Value::U64(x) => *x as f64,
            Value::F32(x) => *x as f64,
            Value::F64(x) => *x,
            _ => return None,
        })
    }

    pub fn as_i128(&self) -> Option<i128> {
        Some(match self {
            Value::Bool(b) => *b as i128,
            Value::Byte(x) | Value::Char(x) | Value::U8(x) => *x as i128,
            Value::I8(x) => *x as i128,
            Value::I16(x) => *x as i128,
            Value::U16(x) => *x as i128,
            Value::I32(x) => *x as i128,
            Value::U32(x) => *x as i128,
            Value::I64(x) => *x as i128,
            Value::U64(x) => *x as i128,
            _ => return None,
        })
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::String(s) | Value::WString(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_struct(&self) -> Option<&Struct> {
        match self {
            Value::Struct(s) => Some(s),
            _ => None,
        }
    }

    /// Follow a dotted field path (`pose.position.x`, `data[3]` not supported).
    pub fn path(&self, path: &str) -> Option<Value> {
        let mut cur = self.clone();
        for part in path.split('.').filter(|p| !p.is_empty()) {
            cur = match &cur {
                Value::Struct(s) => s.get(part)?.clone(),
                Value::Array(a) => a.get(part.parse().ok()?)?,
                _ => return None,
            };
        }
        Some(cur)
    }
}

impl Struct {
    /// A message populated with the defaults from its definition.
    pub fn default_for(schema: &Arc<Schema>) -> Struct {
        let fields = schema
            .fields
            .iter()
            .map(|f| match &f.default {
                Some(d) => crate::defaults::parse_default(f, d).unwrap_or_else(|_| default_field(f)),
                None => default_field(f),
            })
            .collect();
        Struct {
            schema: schema.clone(),
            fields,
        }
    }
}

/// Zero/default value for a field ignoring textual defaults.
pub fn default_field(f: &Field) -> Value {
    match f.array {
        ArrayKind::Single => Value::zero_of(&f.ty),
        ArrayKind::Fixed(n) => {
            let mut a = Array::empty_for(&f.ty);
            for _ in 0..n {
                a.push(Value::zero_of(&f.ty));
            }
            Value::Array(a)
        }
        ArrayKind::Unbounded | ArrayKind::Bounded(_) => Value::Array(Array::empty_for(&f.ty)),
    }
}
