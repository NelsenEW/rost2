//! Schema-driven CDR codec for ROS 2 payloads.
//!
//! Payloads start with the 4-byte RTPS encapsulation header. Supported
//! representations: CDR (XCDR1) big/little endian and PLAIN_CDR2 (XCDR2)
//! big/little endian; the latter caps primitive alignment at 4 bytes. ROS 2
//! types are `@final`, so no DHEADERs are involved.

use crate::idl::{ArrayKind, FieldType, Primitive, Schema};
use crate::value::{Array, Struct, Value};
use std::sync::Arc;
use thiserror::Error;

#[derive(Debug, Error, PartialEq)]
pub enum CdrError {
    #[error("payload too short: need {need} bytes at offset {at}, have {have}")]
    Eof { need: usize, at: usize, have: usize },
    #[error("unsupported encapsulation {0:#06x}")]
    Encapsulation(u16),
    #[error("sequence length {0} exceeds payload size")]
    BadLength(usize),
    #[error("value for field '{0}' does not match its type")]
    Mismatch(String),
    #[error("fixed array '{0}' expects {1} elements, got {2}")]
    FixedLen(String, usize, usize),
}

/// Length of the RTPS serialized-payload encapsulation header (RTPS 2.5 §10).
pub const ENCAPSULATION_LEN: usize = 4;
/// Header written by rost2: CDR little endian, no options.
pub const ENCAPSULATION_CDR_LE: [u8; ENCAPSULATION_LEN] = [0x00, 0x01, 0x00, 0x00];

pub const CDR_BE: u16 = 0x0000;
pub const CDR_LE: u16 = 0x0001;
pub const CDR2_BE: u16 = 0x0006;
pub const CDR2_LE: u16 = 0x0007;

/// Parsed encapsulation: endianness and maximum alignment.
#[derive(Debug, Clone, Copy)]
pub struct Encoding {
    pub little_endian: bool,
    pub max_align: usize,
}

impl Encoding {
    pub fn from_header(h: [u8; 2]) -> Result<Self, CdrError> {
        match u16::from_be_bytes(h) {
            CDR_BE => Ok(Encoding { little_endian: false, max_align: 8 }),
            CDR_LE => Ok(Encoding { little_endian: true, max_align: 8 }),
            CDR2_BE => Ok(Encoding { little_endian: false, max_align: 4 }),
            CDR2_LE => Ok(Encoding { little_endian: true, max_align: 4 }),
            other => Err(CdrError::Encapsulation(other)),
        }
    }
}

pub struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
    enc: Encoding,
}

macro_rules! read_num {
    ($name:ident, $t:ty, $n:expr) => {
        #[inline]
        fn $name(&mut self) -> Result<$t, CdrError> {
            self.align($n);
            let b = self.take($n)?;
            let arr: [u8; $n] = b.try_into().unwrap();
            Ok(if self.enc.little_endian { <$t>::from_le_bytes(arr) } else { <$t>::from_be_bytes(arr) })
        }
    };
}

macro_rules! read_vec {
    ($name:ident, $t:ty, $n:expr) => {
        fn $name(&mut self, count: usize) -> Result<Vec<$t>, CdrError> {
            if count == 0 {
                return Ok(Vec::new());
            }
            self.align($n);
            let bytes = self.take(count.checked_mul($n).ok_or(CdrError::BadLength(count))?)?;
            let le = self.enc.little_endian;
            Ok(bytes
                .chunks_exact($n)
                .map(|c| {
                    let arr: [u8; $n] = c.try_into().unwrap();
                    if le { <$t>::from_le_bytes(arr) } else { <$t>::from_be_bytes(arr) }
                })
                .collect())
        }
    };
}

impl<'a> Reader<'a> {
    /// Reader over a payload *including* the encapsulation header.
    pub fn new(payload: &'a [u8]) -> Result<Self, CdrError> {
        if payload.len() < 4 {
            return Err(CdrError::Eof { need: 4, at: 0, have: payload.len() });
        }
        let enc = Encoding::from_header([payload[0], payload[1]])?;
        Ok(Reader { buf: &payload[4..], pos: 0, enc })
    }

    /// Reader over a body without header (offset 0 is the alignment origin).
    pub fn body(buf: &'a [u8], enc: Encoding) -> Self {
        Reader { buf, pos: 0, enc }
    }

    pub fn position(&self) -> usize {
        self.pos
    }

    #[inline]
    fn align(&mut self, n: usize) {
        let n = n.min(self.enc.max_align);
        self.pos = (self.pos + n - 1) & !(n - 1);
    }

    #[inline]
    fn take(&mut self, n: usize) -> Result<&'a [u8], CdrError> {
        if self.pos + n > self.buf.len() {
            return Err(CdrError::Eof { need: n, at: self.pos, have: self.buf.len() });
        }
        let s = &self.buf[self.pos..self.pos + n];
        self.pos += n;
        Ok(s)
    }

    read_num!(u16, u16, 2);
    read_num!(i16, i16, 2);
    read_num!(u32, u32, 4);
    read_num!(i32, i32, 4);
    read_num!(u64, u64, 8);
    read_num!(i64, i64, 8);
    read_num!(f32, f32, 4);
    read_num!(f64, f64, 8);
    read_vec!(vec_u16, u16, 2);
    read_vec!(vec_i16, i16, 2);
    read_vec!(vec_u32, u32, 4);
    read_vec!(vec_i32, i32, 4);
    read_vec!(vec_u64, u64, 8);
    read_vec!(vec_i64, i64, 8);
    read_vec!(vec_f32, f32, 4);
    read_vec!(vec_f64, f64, 8);

    fn u8(&mut self) -> Result<u8, CdrError> {
        Ok(self.take(1)?[0])
    }

    pub fn string(&mut self) -> Result<String, CdrError> {
        let len = self.u32()? as usize;
        if len > self.buf.len() {
            return Err(CdrError::BadLength(len));
        }
        let b = self.take(len)?;
        // Length includes the NUL terminator; tolerate senders that omit it.
        let b = match b.last() {
            Some(0) => &b[..b.len() - 1],
            _ => b,
        };
        Ok(match std::str::from_utf8(b) {
            Ok(s) => s.to_owned(),
            Err(_) => String::from_utf8_lossy(b).into_owned(),
        })
    }

    pub fn wstring(&mut self) -> Result<String, CdrError> {
        let len = self.u32()? as usize;
        if len.saturating_mul(2) > self.buf.len() {
            return Err(CdrError::BadLength(len));
        }
        let units = self.vec_u16(len)?;
        let units = match units.last() {
            Some(0) => &units[..units.len() - 1],
            _ => &units[..],
        };
        Ok(String::from_utf16_lossy(units))
    }

    fn prim(&mut self, p: Primitive) -> Result<Value, CdrError> {
        Ok(match p {
            Primitive::Bool => Value::Bool(self.u8()? != 0),
            Primitive::Byte => Value::Byte(self.u8()?),
            Primitive::Char => Value::Char(self.u8()?),
            Primitive::Int8 => Value::I8(self.u8()? as i8),
            Primitive::Uint8 => Value::U8(self.u8()?),
            Primitive::Int16 => Value::I16(self.i16()?),
            Primitive::Uint16 => Value::U16(self.u16()?),
            Primitive::Int32 => Value::I32(self.i32()?),
            Primitive::Uint32 => Value::U32(self.u32()?),
            Primitive::Int64 => Value::I64(self.i64()?),
            Primitive::Uint64 => Value::U64(self.u64()?),
            Primitive::Float32 => Value::F32(self.f32()?),
            Primitive::Float64 => Value::F64(self.f64()?),
            Primitive::String(_) => Value::String(self.string()?),
            Primitive::WString(_) => Value::WString(self.wstring()?),
        })
    }

    fn prim_array(&mut self, p: Primitive, n: usize) -> Result<Array, CdrError> {
        // Guard against absurd lengths before allocating.
        let min = p.cdr_size().unwrap_or(4);
        if n.saturating_mul(min) > self.buf.len().saturating_sub(self.pos) + 8 {
            return Err(CdrError::BadLength(n));
        }
        Ok(match p {
            Primitive::Bool => Array::Bool(self.take(n)?.iter().map(|b| *b != 0).collect()),
            Primitive::Byte => Array::Byte(self.take(n)?.to_vec()),
            Primitive::Char => Array::Char(self.take(n)?.to_vec()),
            Primitive::Int8 => Array::I8(self.take(n)?.iter().map(|b| *b as i8).collect()),
            Primitive::Uint8 => Array::U8(self.take(n)?.to_vec()),
            Primitive::Int16 => Array::I16(self.vec_i16(n)?),
            Primitive::Uint16 => Array::U16(self.vec_u16(n)?),
            Primitive::Int32 => Array::I32(self.vec_i32(n)?),
            Primitive::Uint32 => Array::U32(self.vec_u32(n)?),
            Primitive::Int64 => Array::I64(self.vec_i64(n)?),
            Primitive::Uint64 => Array::U64(self.vec_u64(n)?),
            Primitive::Float32 => Array::F32(self.vec_f32(n)?),
            Primitive::Float64 => Array::F64(self.vec_f64(n)?),
            Primitive::String(_) => Array::String((0..n).map(|_| self.string()).collect::<Result<_, _>>()?),
            Primitive::WString(_) => Array::WString((0..n).map(|_| self.wstring()).collect::<Result<_, _>>()?),
        })
    }

    pub fn read_struct(&mut self, schema: &Arc<Schema>) -> Result<Struct, CdrError> {
        if schema.empty {
            self.u8()?; // structure_needs_at_least_one_member
            return Ok(Struct { schema: schema.clone(), fields: vec![] });
        }
        let mut fields = Vec::with_capacity(schema.fields.len());
        for f in &schema.fields {
            let v = match f.array {
                ArrayKind::Single => match &f.ty {
                    FieldType::Prim(p) => self.prim(*p)?,
                    FieldType::Msg(s) => Value::Struct(self.read_struct(s)?),
                },
                ArrayKind::Fixed(n) => Value::Array(self.array(&f.ty, n)?),
                ArrayKind::Unbounded | ArrayKind::Bounded(_) => {
                    let n = self.u32()? as usize;
                    Value::Array(self.array(&f.ty, n)?)
                }
            };
            fields.push(v);
        }
        Ok(Struct { schema: schema.clone(), fields })
    }

    fn array(&mut self, ty: &FieldType, n: usize) -> Result<Array, CdrError> {
        match ty {
            FieldType::Prim(p) => self.prim_array(*p, n),
            FieldType::Msg(s) => {
                if n > self.buf.len().saturating_sub(self.pos) + 1 {
                    return Err(CdrError::BadLength(n));
                }
                let mut v = Vec::with_capacity(n);
                for _ in 0..n {
                    v.push(self.read_struct(s)?);
                }
                Ok(Array::Struct(v))
            }
        }
    }
}

/// Decode a full payload (with encapsulation header).
pub fn decode(schema: &Arc<Schema>, payload: &[u8]) -> Result<Struct, CdrError> {
    Reader::new(payload)?.read_struct(schema)
}

pub struct Writer {
    buf: Vec<u8>,
    origin: usize,
    enc: Encoding,
}

impl Default for Writer {
    fn default() -> Self {
        Self::new()
    }
}

impl Writer {
    /// Little-endian XCDR1 writer emitting the encapsulation header.
    pub fn new() -> Self {
        let mut buf = Vec::with_capacity(256);
        buf.extend_from_slice(&ENCAPSULATION_CDR_LE);
        Writer { buf, origin: ENCAPSULATION_LEN, enc: Encoding { little_endian: true, max_align: 8 } }
    }

    /// Writer without encapsulation header (body only).
    pub fn body() -> Self {
        Writer { buf: Vec::with_capacity(256), origin: 0, enc: Encoding { little_endian: true, max_align: 8 } }
    }

    /// Finish the payload. Like Fast-CDR (rmw_fastrtps / rclpy), the body is
    /// zero-padded to a multiple of 4 bytes.
    pub fn finish(mut self) -> Vec<u8> {
        if self.origin == ENCAPSULATION_LEN {
            let body = self.buf.len() - self.origin;
            let pad = (4 - body % 4) % 4;
            self.buf.resize(self.buf.len() + pad, 0);
        }
        self.buf
    }

    #[inline]
    fn align(&mut self, n: usize) {
        let n = n.min(self.enc.max_align);
        let pos = self.buf.len() - self.origin;
        let pad = (n - (pos % n)) % n;
        self.buf.resize(self.buf.len() + pad, 0);
    }

    fn u32(&mut self, v: u32) {
        self.align(4);
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn string(&mut self, s: &str) {
        self.u32(s.len() as u32 + 1);
        self.buf.extend_from_slice(s.as_bytes());
        self.buf.push(0);
    }

    fn wstring(&mut self, s: &str) {
        let units: Vec<u16> = s.encode_utf16().collect();
        self.u32(units.len() as u32);
        self.align(2);
        for u in units {
            self.buf.extend_from_slice(&u.to_le_bytes());
        }
    }

    fn prim(&mut self, v: &Value, field: &str) -> Result<(), CdrError> {
        macro_rules! num {
            ($x:expr, $n:expr) => {{
                self.align($n);
                self.buf.extend_from_slice(&$x.to_le_bytes());
            }};
        }
        match v {
            Value::Bool(b) => self.buf.push(*b as u8),
            Value::Byte(x) | Value::Char(x) | Value::U8(x) => self.buf.push(*x),
            Value::I8(x) => self.buf.push(*x as u8),
            Value::I16(x) => num!(x, 2),
            Value::U16(x) => num!(x, 2),
            Value::I32(x) => num!(x, 4),
            Value::U32(x) => num!(x, 4),
            Value::I64(x) => num!(x, 8),
            Value::U64(x) => num!(x, 8),
            Value::F32(x) => num!(x, 4),
            Value::F64(x) => num!(x, 8),
            Value::String(s) => self.string(s),
            Value::WString(s) => self.wstring(s),
            _ => return Err(CdrError::Mismatch(field.to_string())),
        }
        Ok(())
    }

    fn array(&mut self, a: &Array, field: &str) -> Result<(), CdrError> {
        macro_rules! nums {
            ($v:expr, $n:expr) => {{
                if !$v.is_empty() {
                    self.align($n);
                }
                self.buf.reserve($v.len() * $n);
                for x in $v {
                    self.buf.extend_from_slice(&x.to_le_bytes());
                }
            }};
        }
        match a {
            Array::Bool(v) => self.buf.extend(v.iter().map(|b| *b as u8)),
            Array::Byte(v) | Array::Char(v) | Array::U8(v) => self.buf.extend_from_slice(v),
            Array::I8(v) => self.buf.extend(v.iter().map(|b| *b as u8)),
            Array::I16(v) => nums!(v, 2),
            Array::U16(v) => nums!(v, 2),
            Array::I32(v) => nums!(v, 4),
            Array::U32(v) => nums!(v, 4),
            Array::I64(v) => nums!(v, 8),
            Array::U64(v) => nums!(v, 8),
            Array::F32(v) => nums!(v, 4),
            Array::F64(v) => nums!(v, 8),
            Array::String(v) => v.iter().for_each(|s| self.string(s)),
            Array::WString(v) => v.iter().for_each(|s| self.wstring(s)),
            Array::Struct(v) => {
                for s in v {
                    self.write_struct(s)?;
                }
            }
        }
        let _ = field;
        Ok(())
    }

    pub fn write_struct(&mut self, s: &Struct) -> Result<(), CdrError> {
        if s.schema.empty {
            self.buf.push(0);
            return Ok(());
        }
        for (f, v) in s.schema.fields.iter().zip(&s.fields) {
            match (f.array, v) {
                (ArrayKind::Single, Value::Struct(inner)) => self.write_struct(inner)?,
                (ArrayKind::Single, v) => self.prim(v, &f.name)?,
                (ArrayKind::Fixed(n), Value::Array(a)) => {
                    if a.len() != n {
                        return Err(CdrError::FixedLen(f.name.clone(), n, a.len()));
                    }
                    self.array(a, &f.name)?
                }
                (_, Value::Array(a)) => {
                    self.u32(a.len() as u32);
                    self.array(a, &f.name)?
                }
                _ => return Err(CdrError::Mismatch(f.name.clone())),
            }
        }
        Ok(())
    }
}

/// Encode a message with an XCDR1 little-endian encapsulation header.
pub fn encode(msg: &Struct) -> Result<Vec<u8>, CdrError> {
    let mut w = Writer::new();
    w.write_struct(msg)?;
    Ok(w.finish())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::idl::{AmentIndex, Registry};
    use crate::input::{InputOptions, message_from_yaml_str};

    fn reg() -> Registry {
        Registry::new(AmentIndex::with_prefixes(vec![]))
    }

    #[test]
    fn std_string_wire_format() {
        let s = reg().resolve("std_msgs/msg/String").unwrap();
        let m = message_from_yaml_str(&s, "{data: hi}", &InputOptions::default()).unwrap();
        let bytes = encode(&m).unwrap();
        assert_eq!(bytes, vec![0, 1, 0, 0, 3, 0, 0, 0, b'h', b'i', 0, 0]);
        assert_eq!(decode(&s, &bytes).unwrap(), m);
    }

    #[test]
    fn alignment_and_roundtrip() {
        // Log: Time(stamp: i32,u32) uint8 level, string name, ..., uint32 line
        let s = reg().resolve("rcl_interfaces/msg/Log").unwrap();
        let m = message_from_yaml_str(
            &s,
            "{stamp: {sec: 1, nanosec: 2}, level: 20, name: n, msg: hello, file: f.cpp, function: fn, line: 42}",
            &InputOptions::default(),
        )
        .unwrap();
        let bytes = encode(&m).unwrap();
        // level is at body offset 8, name length aligned to 12
        assert_eq!(bytes[4 + 8], 20);
        assert_eq!(&bytes[4 + 12..4 + 16], &2u32.to_le_bytes());
        assert_eq!(decode(&s, &bytes).unwrap(), m);
    }

    #[test]
    fn empty_message_has_dummy_byte() {
        let s = reg().resolve("std_msgs/msg/Empty").unwrap();
        let m = Struct::default_for(&s);
        assert_eq!(encode(&m).unwrap(), vec![0, 1, 0, 0, 0, 0, 0, 0]);
        assert_eq!(decode(&s, &[0, 1, 0, 0, 0]).unwrap(), m);
    }

    #[test]
    fn big_endian_and_truncated() {
        let s = reg().resolve("builtin_interfaces/msg/Time").unwrap();
        let be = [0, 0, 0, 0, 0, 0, 0, 5, 0, 0, 0, 9];
        let m = decode(&s, &be).unwrap();
        assert_eq!(m.get("sec"), Some(&Value::I32(5)));
        assert_eq!(m.get("nanosec"), Some(&Value::U32(9)));
        assert!(decode(&s, &be[..10]).is_err());
    }

    #[test]
    fn hostile_lengths_do_not_allocate() {
        let s = reg().resolve("std_msgs/msg/Int32MultiArray").unwrap();
        // layout.dim length = 0xffffffff
        let payload = [0, 1, 0, 0, 0xff, 0xff, 0xff, 0xff];
        assert!(decode(&s, &payload).is_err());
    }
}
