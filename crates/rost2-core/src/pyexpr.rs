//! A Python expression evaluator for `ros2 topic echo --filter` and
//! `ros2 topic hz --filter`.
//!
//! ros2cli runs `eval(expr)` with `m` bound to the (sub)message. This module
//! implements the subset of Python that such filters use, with the value model
//! rclpy exposes: messages are objects with attributes (and class constants),
//! numeric fixed-size arrays are `numpy.ndarray`, numeric sequences are
//! `array.array`, other arrays are lists, `byte` is `bytes` and `char` is `int`.
//!
//! Supported: literals (int/float/str/bytes with escapes, True/False/None,
//! lists, tuples, sets), attribute access, indexing and slicing, calls with
//! positional/keyword arguments, `+ - * / // % ** ~ & | ^ << >>`, unary
//! `- + ~ not`, chained comparisons, `in`/`not in`/`is`/`is not`, `and`/`or`
//! with Python's value-returning semantics, `x if c else y`, list/set
//! comprehensions and generator expressions, common builtins and str/bytes/
//! list/array/ndarray methods. Like Python, a syntax error surfaces when the
//! expression is first evaluated (i.e. on the first message).

use crate::format::{numpy, py as pyfmt};
use crate::idl::{ArrayKind, Field, FieldType, Primitive};
use crate::value::{Array, Struct, Value};
use std::cmp::Ordering;
use std::fmt;
use std::rc::Rc;

// ---------------------------------------------------------------- values ---

/// A Python value.
#[derive(Clone, Debug)]
pub enum Py {
    None,
    Bool(bool),
    Int(i128),
    Float(f64),
    Str(Rc<str>),
    Bytes(Rc<[u8]>),
    List(Rc<Vec<Py>>),
    Tuple(Rc<Vec<Py>>),
    /// `array.array(typecode, ...)`
    PyArray(char, Rc<Vec<Py>>),
    /// 1-D `numpy.ndarray` (dtype name, elements, original array for `str`).
    Nd(&'static str, Rc<Vec<Py>>, Option<Rc<Array>>),
    Msg(Rc<Struct>),
    Builtin(&'static str),
    Method(Rc<Py>, Rc<str>),
}

/// A Python exception (`kind: msg`).
#[derive(Debug, Clone, PartialEq)]
pub struct PyErr {
    pub kind: &'static str,
    pub msg: String,
}

impl fmt::Display for PyErr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.msg.is_empty() { write!(f, "{}", self.kind) } else { write!(f, "{}: {}", self.kind, self.msg) }
    }
}

impl std::error::Error for PyErr {}

impl PyErr {
    fn new(kind: &'static str, msg: impl Into<String>) -> Self {
        PyErr { kind, msg: msg.into() }
    }
    /// What Python prints for an uncaught exception raised inside `eval`.
    pub fn traceback(&self) -> String {
        format!("Traceback (most recent call last):\n  File \"<string>\", line 1, in <module>\n{self}")
    }
}

type R<T> = Result<T, PyErr>;

fn type_err(msg: impl Into<String>) -> PyErr {
    PyErr::new("TypeError", msg)
}
fn value_err(msg: impl Into<String>) -> PyErr {
    PyErr::new("ValueError", msg)
}
fn syntax_err(msg: impl Into<String>) -> PyErr {
    PyErr::new("SyntaxError", msg)
}

fn s(x: &str) -> Py {
    Py::Str(Rc::from(x))
}
fn list(v: Vec<Py>) -> Py {
    Py::List(Rc::new(v))
}
fn tuple(v: Vec<Py>) -> Py {
    Py::Tuple(Rc::new(v))
}

/// Python type name, as used in error messages.
pub fn type_name(v: &Py) -> String {
    match v {
        Py::None => "NoneType".into(),
        Py::Bool(_) => "bool".into(),
        Py::Int(_) => "int".into(),
        Py::Float(_) => "float".into(),
        Py::Str(_) => "str".into(),
        Py::Bytes(_) => "bytes".into(),
        Py::List(_) => "list".into(),
        Py::Tuple(_) => "tuple".into(),
        Py::PyArray(..) => "array.array".into(),
        Py::Nd(..) => "numpy.ndarray".into(),
        Py::Msg(m) => m.schema.name.clone(),
        Py::Builtin(n) if is_type(n) => "type".into(),
        Py::Builtin(_) | Py::Method(..) => "builtin_function_or_method".into(),
    }
}

fn is_type(n: &str) -> bool {
    matches!(n, "int" | "float" | "str" | "bool" | "list" | "tuple" | "bytes" | "set" | "range" | "type")
}

// ------------------------------------------------- message -> Py values ---

fn dtype_of(p: &Primitive) -> Option<&'static str> {
    use Primitive::*;
    Some(match p {
        Float32 => "float32",
        Float64 => "float64",
        Int8 => "int8",
        Uint8 | Char => "uint8",
        Int16 => "int16",
        Uint16 => "uint16",
        Int32 => "int32",
        Uint32 => "uint32",
        Int64 => "int64",
        Uint64 => "uint64",
        _ => return None,
    })
}

fn scalar(v: &Value) -> Py {
    match v {
        Value::Bool(b) => Py::Bool(*b),
        Value::Byte(b) => Py::Bytes(Rc::from(vec![*b])),
        Value::F32(x) => Py::Float(*x as f64),
        Value::F64(x) => Py::Float(*x),
        Value::String(x) | Value::WString(x) => s(x),
        Value::Struct(st) => Py::Msg(Rc::new(st.clone())),
        Value::Array(a) => list(a.iter().map(|e| scalar(&e)).collect()),
        other => Py::Int(other.as_i128().unwrap_or(0)),
    }
}

/// Convert a decoded message value into the Python object rclpy would hand to
/// the filter. `field` decides the container type of arrays.
pub fn from_value(v: &Value, field: Option<&Field>) -> Py {
    let Value::Array(a) = v else { return scalar(v) };
    let Some(f) = field else { return scalar(v) };
    let prim = match &f.ty {
        FieldType::Prim(p) => Some(p),
        FieldType::Msg(_) => None,
    };
    let elems = || Rc::new(a.iter().map(|e| scalar(&e)).collect::<Vec<_>>());
    match (prim.and_then(dtype_of), f.array) {
        (Some(dt), ArrayKind::Fixed(_)) => Py::Nd(dt, elems(), Some(Rc::new(a.clone()))),
        (Some(_), _) => {
            let code = prim.and_then(|p| p.py_typecode()).unwrap_or('B');
            Py::PyArray(code, elems())
        }
        (None, _) => Py::List(elems()),
    }
}

fn constant(c: &crate::idl::ConstantDef) -> Py {
    let t = c.value.trim();
    match &c.ty {
        Primitive::Bool => Py::Bool(matches!(t.to_ascii_lowercase().as_str(), "true" | "1")),
        Primitive::String(_) | Primitive::WString(_) => {
            let u = if t.len() >= 2 && (t.starts_with('"') && t.ends_with('"') || t.starts_with('\'') && t.ends_with('\'')) { &t[1..t.len() - 1] } else { t };
            s(u)
        }
        Primitive::Float32 | Primitive::Float64 => Py::Float(t.parse().unwrap_or(0.0)),
        Primitive::Byte => Py::Bytes(Rc::from(vec![parse_int_literal(t).unwrap_or(0) as u8])),
        _ => Py::Int(parse_int_literal(t).unwrap_or(0)),
    }
}

fn parse_int_literal(t: &str) -> Option<i128> {
    let (neg, b) = match t.strip_prefix('-') {
        Some(r) => (true, r),
        None => (false, t.strip_prefix('+').unwrap_or(t)),
    };
    let v = if let Some(h) = b.strip_prefix("0x").or_else(|| b.strip_prefix("0X")) {
        i128::from_str_radix(h, 16).ok()?
    } else {
        b.parse().ok()?
    };
    Some(if neg { -v } else { v })
}

// ------------------------------------------------------------- lexer -------

#[derive(Debug, Clone, PartialEq)]
enum Tok {
    Name(String),
    Int(i128),
    Float(f64),
    Str(String),
    Bytes(Vec<u8>),
    Op(&'static str),
    End,
}

const OPS: &[&str] = &[
    "**", "//", "==", "!=", "<=", ">=", "<<", ">>", "+", "-", "*", "/", "%", "<", ">", "(", ")", "[", "]", "{", "}", ",", ".",
    ":", "~", "&", "|", "^", "@", "=",
];

fn lex(src: &str) -> R<Vec<Tok>> {
    let c: Vec<char> = src.chars().collect();
    let mut i = 0;
    let mut out = Vec::new();
    while i < c.len() {
        let ch = c[i];
        if ch.is_whitespace() {
            i += 1;
            continue;
        }
        if ch == '\\' && c.get(i + 1) == Some(&'\n') {
            i += 2;
            continue;
        }
        if ch == '#' {
            break;
        }
        // string literal (with optional prefix)
        let mut j = i;
        while j < c.len() && c[j].is_ascii_alphabetic() && j - i < 2 {
            j += 1;
        }
        let prefix: String = c[i..j].iter().collect::<String>().to_ascii_lowercase();
        if j < c.len() && (c[j] == '\'' || c[j] == '"') && matches!(prefix.as_str(), "" | "r" | "u" | "b" | "br" | "rb" | "f" | "fr" | "rf") {
            if prefix.contains('f') {
                return Err(syntax_err("f-strings are not supported in filter expressions"));
            }
            let raw = prefix.contains('r');
            let is_bytes = prefix.contains('b');
            let q = c[j];
            let triple = c.get(j + 1) == Some(&q) && c.get(j + 2) == Some(&q);
            let mut k = if triple { j + 3 } else { j + 1 };
            let mut body = String::new();
            loop {
                if k >= c.len() {
                    return Err(syntax_err("unterminated string literal (detected at line 1)"));
                }
                if c[k] == '\\' && k + 1 < c.len() {
                    body.push('\\');
                    body.push(c[k + 1]);
                    k += 2;
                    continue;
                }
                if c[k] == q && (!triple || (c.get(k + 1) == Some(&q) && c.get(k + 2) == Some(&q))) {
                    k += if triple { 3 } else { 1 };
                    break;
                }
                if c[k] == '\n' && !triple {
                    return Err(syntax_err("unterminated string literal (detected at line 1)"));
                }
                body.push(c[k]);
                k += 1;
            }
            let text = if raw { body } else { unescape(&body, is_bytes)? };
            i = k;
            if is_bytes {
                let mut b = Vec::new();
                for ch in text.chars() {
                    if (ch as u32) > 0xff {
                        return Err(syntax_err("bytes can only contain ASCII literal characters"));
                    }
                    b.push(ch as u32 as u8);
                }
                // adjacent bytes literals concatenate
                if let Some(Tok::Bytes(prev)) = out.last_mut() {
                    prev.extend(b);
                } else {
                    out.push(Tok::Bytes(b));
                }
            } else if let Some(Tok::Str(prev)) = out.last_mut() {
                prev.push_str(&text);
            } else {
                out.push(Tok::Str(text));
            }
            continue;
        }
        if ch.is_alphabetic() || ch == '_' {
            let mut k = i;
            while k < c.len() && (c[k].is_alphanumeric() || c[k] == '_') {
                k += 1;
            }
            out.push(Tok::Name(c[i..k].iter().collect()));
            i = k;
            continue;
        }
        if ch.is_ascii_digit() || (ch == '.' && c.get(i + 1).is_some_and(|d| d.is_ascii_digit())) {
            let (tok, k) = lex_number(&c, i)?;
            out.push(tok);
            i = k;
            continue;
        }
        let rest: String = c[i..(i + 2).min(c.len())].iter().collect();
        let Some(op) = OPS.iter().find(|o| rest.starts_with(**o)) else {
            return Err(syntax_err("invalid syntax"));
        };
        out.push(Tok::Op(op));
        i += op.chars().count();
    }
    out.push(Tok::End);
    Ok(out)
}

fn lex_number(c: &[char], start: usize) -> R<(Tok, usize)> {
    let mut k = start;
    let bad = || syntax_err("invalid decimal literal");
    if c[k] == '0' && c.get(k + 1).is_some_and(|x| matches!(x, 'x' | 'X' | 'o' | 'O' | 'b' | 'B')) {
        let radix = match c[k + 1].to_ascii_lowercase() {
            'x' => 16,
            'o' => 8,
            _ => 2,
        };
        k += 2;
        let mut digits = String::new();
        while k < c.len() && (c[k].is_ascii_alphanumeric() || c[k] == '_') {
            if c[k] != '_' {
                digits.push(c[k]);
            }
            k += 1;
        }
        let v = i128::from_str_radix(&digits, radix).map_err(|_| bad())?;
        return Ok((Tok::Int(v), k));
    }
    let mut text = String::new();
    let mut is_float = false;
    while k < c.len() && (c[k].is_ascii_digit() || c[k] == '_') {
        if c[k] != '_' {
            text.push(c[k]);
        }
        k += 1;
    }
    if k < c.len() && c[k] == '.' {
        is_float = true;
        text.push('.');
        k += 1;
        while k < c.len() && (c[k].is_ascii_digit() || c[k] == '_') {
            if c[k] != '_' {
                text.push(c[k]);
            }
            k += 1;
        }
    }
    if k < c.len() && (c[k] == 'e' || c[k] == 'E') {
        let mut e = String::from("e");
        let mut m = k + 1;
        if m < c.len() && (c[m] == '+' || c[m] == '-') {
            e.push(c[m]);
            m += 1;
        }
        if m < c.len() && c[m].is_ascii_digit() {
            while m < c.len() && c[m].is_ascii_digit() {
                e.push(c[m]);
                m += 1;
            }
            text.push_str(&e);
            is_float = true;
            k = m;
        }
    }
    if k < c.len() && (c[k].is_alphabetic() || c[k] == '_') {
        return Err(bad());
    }
    if is_float {
        let t = if text.starts_with('.') { format!("0{text}") } else { text };
        let t = if t.ends_with('.') { format!("{t}0") } else { t };
        Ok((Tok::Float(t.replace(".e", ".0e").parse().map_err(|_| bad())?), k))
    } else {
        if text.len() > 1 && text.starts_with('0') && text.chars().any(|d| d != '0') {
            return Err(syntax_err(
                "leading zeros in decimal integer literals are not permitted; use an 0o prefix for octal integers",
            ));
        }
        Ok((Tok::Int(text.parse().map_err(|_| bad())?), k))
    }
}

fn unescape(body: &str, is_bytes: bool) -> R<String> {
    let c: Vec<char> = body.chars().collect();
    let mut out = String::new();
    let mut i = 0;
    while i < c.len() {
        if c[i] != '\\' || i + 1 >= c.len() {
            out.push(c[i]);
            i += 1;
            continue;
        }
        let e = c[i + 1];
        i += 2;
        match e {
            '\n' => {}
            '\\' => out.push('\\'),
            '\'' => out.push('\''),
            '"' => out.push('"'),
            'a' => out.push('\x07'),
            'b' => out.push('\x08'),
            'f' => out.push('\x0c'),
            'n' => out.push('\n'),
            'r' => out.push('\r'),
            't' => out.push('\t'),
            'v' => out.push('\x0b'),
            '0'..='7' => {
                let mut v = e.to_digit(8).unwrap();
                let mut n = 1;
                while n < 3 && i < c.len() && c[i].is_digit(8) {
                    v = v * 8 + c[i].to_digit(8).unwrap();
                    i += 1;
                    n += 1;
                }
                out.push(char::from_u32(v).unwrap_or('\u{fffd}'));
            }
            'x' | 'u' | 'U' if !(is_bytes && e != 'x') => {
                let n = match e {
                    'x' => 2,
                    'u' => 4,
                    _ => 8,
                };
                let hex: String = c.get(i..i + n).map(|h| h.iter().collect()).unwrap_or_default();
                let v = u32::from_str_radix(&hex, 16)
                    .ok()
                    .filter(|_| hex.len() == n)
                    .ok_or_else(|| syntax_err(format!("(unicode error) truncated \\{e}XX escape")))?;
                out.push(char::from_u32(v).ok_or_else(|| syntax_err("(unicode error) illegal Unicode character"))?);
                i += n;
            }
            other => {
                out.push('\\');
                out.push(other);
            }
        }
    }
    Ok(out)
}

// ------------------------------------------------------------- parser ------

#[derive(Debug, Clone)]
enum Node {
    Const(Py),
    Name(String),
    Attr(Box<Node>, String),
    Index(Box<Node>, Box<Sub>),
    Call(Box<Node>, Vec<Node>, Vec<(String, Node)>),
    Neg(Box<Node>),
    Pos(Box<Node>),
    Invert(Box<Node>),
    Not(Box<Node>),
    Bin(&'static str, Box<Node>, Box<Node>),
    Compare(Box<Node>, Vec<(Cmp, Node)>),
    And(Vec<Node>),
    Or(Vec<Node>),
    IfElse(Box<Node>, Box<Node>, Box<Node>),
    List(Vec<Node>),
    Tuple(Vec<Node>),
    Set(Vec<Node>),
    Comp(CompKind, Box<Node>, Vec<CompFor>),
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum CompKind {
    List,
    Set,
    Gen,
}

#[derive(Debug, Clone)]
struct CompFor {
    target: Target,
    iter: Node,
    conds: Vec<Node>,
}

#[derive(Debug, Clone)]
enum Target {
    Name(String),
    Tuple(Vec<Target>),
}

#[derive(Debug, Clone)]
enum Sub {
    Index(Node),
    Slice(Option<Node>, Option<Node>, Option<Node>),
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Cmp {
    Lt,
    Le,
    Gt,
    Ge,
    Eq,
    Ne,
    In,
    NotIn,
    Is,
    IsNot,
}

const KEYWORDS: &[&str] = &[
    "and", "or", "not", "in", "is", "if", "else", "for", "lambda", "None", "True", "False", "def", "class", "return", "import",
    "from", "as", "while", "with", "yield", "await", "async", "del", "pass", "break", "continue", "global", "nonlocal",
    "raise", "try", "except", "finally", "assert", "elif",
];

struct Parser {
    toks: Vec<Tok>,
    pos: usize,
}

impl Parser {
    fn peek(&self) -> &Tok {
        &self.toks[self.pos]
    }
    fn next(&mut self) -> Tok {
        let t = self.toks[self.pos].clone();
        if self.pos + 1 < self.toks.len() {
            self.pos += 1;
        }
        t
    }
    fn is_op(&self, op: &str) -> bool {
        matches!(self.peek(), Tok::Op(o) if *o == op)
    }
    fn is_kw(&self, kw: &str) -> bool {
        matches!(self.peek(), Tok::Name(n) if n == kw)
    }
    fn eat_op(&mut self, op: &str) -> bool {
        if self.is_op(op) {
            self.next();
            true
        } else {
            false
        }
    }
    fn eat_kw(&mut self, kw: &str) -> bool {
        if self.is_kw(kw) {
            self.next();
            true
        } else {
            false
        }
    }
    fn expect_op(&mut self, op: &str) -> R<()> {
        if self.eat_op(op) {
            Ok(())
        } else if matches!(self.peek(), Tok::End) && matches!(op, ")" | "]" | "}") {
            Err(syntax_err("unexpected EOF while parsing"))
        } else {
            Err(syntax_err("invalid syntax"))
        }
    }

    /// `testlist`: a bare tuple at the top level (`eval("1, 2")`).
    fn parse_top(&mut self) -> R<Node> {
        let first = self.parse_test()?;
        if !self.is_op(",") {
            return Ok(first);
        }
        let mut items = vec![first];
        while self.eat_op(",") {
            if matches!(self.peek(), Tok::End) {
                break;
            }
            items.push(self.parse_test()?);
        }
        Ok(Node::Tuple(items))
    }

    fn parse_test(&mut self) -> R<Node> {
        if self.is_kw("lambda") {
            return Err(syntax_err("lambda is not supported in filter expressions"));
        }
        let body = self.parse_or()?;
        if self.eat_kw("if") {
            let cond = self.parse_or()?;
            if !self.eat_kw("else") {
                return Err(syntax_err("expected 'else' after 'if' expression"));
            }
            let orelse = self.parse_test()?;
            return Ok(Node::IfElse(Box::new(cond), Box::new(body), Box::new(orelse)));
        }
        Ok(body)
    }

    fn parse_or(&mut self) -> R<Node> {
        let first = self.parse_and()?;
        if !self.is_kw("or") {
            return Ok(first);
        }
        let mut v = vec![first];
        while self.eat_kw("or") {
            v.push(self.parse_and()?);
        }
        Ok(Node::Or(v))
    }

    fn parse_and(&mut self) -> R<Node> {
        let first = self.parse_not()?;
        if !self.is_kw("and") {
            return Ok(first);
        }
        let mut v = vec![first];
        while self.eat_kw("and") {
            v.push(self.parse_not()?);
        }
        Ok(Node::And(v))
    }

    fn parse_not(&mut self) -> R<Node> {
        if self.eat_kw("not") {
            return Ok(Node::Not(Box::new(self.parse_not()?)));
        }
        self.parse_comparison()
    }

    fn comp_op(&mut self) -> Option<Cmp> {
        let op = match self.peek() {
            Tok::Op("<") => Cmp::Lt,
            Tok::Op("<=") => Cmp::Le,
            Tok::Op(">") => Cmp::Gt,
            Tok::Op(">=") => Cmp::Ge,
            Tok::Op("==") => Cmp::Eq,
            Tok::Op("!=") => Cmp::Ne,
            Tok::Name(n) if n == "in" => Cmp::In,
            Tok::Name(n) if n == "is" => {
                self.next();
                return Some(if self.eat_kw("not") { Cmp::IsNot } else { Cmp::Is });
            }
            Tok::Name(n) if n == "not" => {
                if matches!(self.toks.get(self.pos + 1), Some(Tok::Name(x)) if x == "in") {
                    self.next();
                    self.next();
                    return Some(Cmp::NotIn);
                }
                return None;
            }
            _ => return None,
        };
        self.next();
        Some(op)
    }

    fn parse_comparison(&mut self) -> R<Node> {
        let first = self.parse_bin(0)?;
        let mut rest = Vec::new();
        while let Some(op) = self.comp_op() {
            rest.push((op, self.parse_bin(0)?));
        }
        if rest.is_empty() { Ok(first) } else { Ok(Node::Compare(Box::new(first), rest)) }
    }

    /// Binary operators by precedence level (lowest first).
    fn parse_bin(&mut self, level: usize) -> R<Node> {
        const LEVELS: &[&[&str]] = &[&["|"], &["^"], &["&"], &["<<", ">>"], &["+", "-"], &["*", "/", "//", "%", "@"]];
        if level == LEVELS.len() {
            return self.parse_factor();
        }
        let mut lhs = self.parse_bin(level + 1)?;
        loop {
            let op = match self.peek() {
                Tok::Op(o) if LEVELS[level].contains(o) => *o,
                _ => break,
            };
            self.next();
            let rhs = self.parse_bin(level + 1)?;
            lhs = Node::Bin(op, Box::new(lhs), Box::new(rhs));
        }
        Ok(lhs)
    }

    fn parse_factor(&mut self) -> R<Node> {
        if self.eat_op("-") {
            return Ok(Node::Neg(Box::new(self.parse_factor()?)));
        }
        if self.eat_op("+") {
            return Ok(Node::Pos(Box::new(self.parse_factor()?)));
        }
        if self.eat_op("~") {
            return Ok(Node::Invert(Box::new(self.parse_factor()?)));
        }
        self.parse_power()
    }

    fn parse_power(&mut self) -> R<Node> {
        let base = self.parse_primary()?;
        if self.eat_op("**") {
            let exp = self.parse_factor()?;
            return Ok(Node::Bin("**", Box::new(base), Box::new(exp)));
        }
        Ok(base)
    }

    fn parse_primary(&mut self) -> R<Node> {
        let mut node = self.parse_atom()?;
        loop {
            if self.eat_op(".") {
                match self.next() {
                    Tok::Name(n) if !KEYWORDS.contains(&n.as_str()) => node = Node::Attr(Box::new(node), n),
                    _ => return Err(syntax_err("invalid syntax")),
                }
            } else if self.eat_op("(") {
                let (args, kwargs) = self.parse_call_args()?;
                node = Node::Call(Box::new(node), args, kwargs);
            } else if self.eat_op("[") {
                let sub = self.parse_subscript()?;
                self.expect_op("]")?;
                node = Node::Index(Box::new(node), Box::new(sub));
            } else {
                return Ok(node);
            }
        }
    }

    fn parse_call_args(&mut self) -> R<(Vec<Node>, Vec<(String, Node)>)> {
        let mut args = Vec::new();
        let mut kwargs: Vec<(String, Node)> = Vec::new();
        while !self.is_op(")") {
            if let (Tok::Name(n), Some(Tok::Op("="))) = (self.peek().clone(), self.toks.get(self.pos + 1)) {
                self.next();
                self.next();
                kwargs.push((n, self.parse_test()?));
            } else {
                if !kwargs.is_empty() {
                    return Err(syntax_err("positional argument follows keyword argument"));
                }
                let a = self.parse_test()?;
                if self.is_kw("for") {
                    let gens = self.parse_comp_for()?;
                    args.push(Node::Comp(CompKind::Gen, Box::new(a), gens));
                } else {
                    args.push(a);
                }
            }
            if !self.eat_op(",") {
                break;
            }
        }
        self.expect_op(")")?;
        Ok((args, kwargs))
    }

    fn parse_subscript(&mut self) -> R<Sub> {
        let opt = |p: &mut Parser| -> R<Option<Node>> {
            if p.is_op(":") || p.is_op("]") || p.is_op(",") { Ok(None) } else { Ok(Some(p.parse_test()?)) }
        };
        let lower = opt(self)?;
        if !self.eat_op(":") {
            let Some(idx) = lower else { return Err(syntax_err("invalid syntax")) };
            if self.is_op(",") {
                let mut items = vec![idx];
                while self.eat_op(",") {
                    if self.is_op("]") {
                        break;
                    }
                    items.push(self.parse_test()?);
                }
                return Ok(Sub::Index(Node::Tuple(items)));
            }
            return Ok(Sub::Index(idx));
        }
        let upper = opt(self)?;
        let step = if self.eat_op(":") { opt(self)? } else { None };
        Ok(Sub::Slice(lower, upper, step))
    }

    fn parse_target(&mut self) -> R<Target> {
        let one = |p: &mut Parser| -> R<Target> {
            if p.eat_op("(") {
                let t = p.parse_target()?;
                p.expect_op(")")?;
                return Ok(t);
            }
            match p.next() {
                Tok::Name(n) if !KEYWORDS.contains(&n.as_str()) => Ok(Target::Name(n)),
                _ => Err(syntax_err("invalid syntax")),
            }
        };
        let first = one(self)?;
        if !self.is_op(",") {
            return Ok(first);
        }
        let mut v = vec![first];
        while self.eat_op(",") {
            if self.is_kw("in") || self.is_op(")") {
                break;
            }
            v.push(one(self)?);
        }
        Ok(Target::Tuple(v))
    }

    fn parse_comp_for(&mut self) -> R<Vec<CompFor>> {
        let mut gens = Vec::new();
        while self.eat_kw("for") {
            let target = self.parse_target()?;
            if !self.eat_kw("in") {
                return Err(syntax_err("invalid syntax"));
            }
            let iter = self.parse_or()?;
            let mut conds = Vec::new();
            while self.eat_kw("if") {
                conds.push(self.parse_or()?);
            }
            gens.push(CompFor { target, iter, conds });
        }
        Ok(gens)
    }

    /// Comma separated items up to `close`, or a comprehension.
    fn parse_items(&mut self, close: &str) -> R<(Vec<Node>, Option<Vec<CompFor>>, bool)> {
        let mut items = Vec::new();
        let mut trailing_comma = false;
        if self.eat_op(close) {
            return Ok((items, None, false));
        }
        let first = self.parse_test()?;
        if self.is_kw("for") {
            let gens = self.parse_comp_for()?;
            self.expect_op(close)?;
            return Ok((vec![first], Some(gens), false));
        }
        if self.is_op(":") && close == "}" {
            return Err(syntax_err("dict literals are not supported in filter expressions"));
        }
        items.push(first);
        while self.eat_op(",") {
            trailing_comma = true;
            if self.is_op(close) {
                break;
            }
            trailing_comma = false;
            items.push(self.parse_test()?);
        }
        self.expect_op(close)?;
        Ok((items, None, trailing_comma))
    }

    fn parse_atom(&mut self) -> R<Node> {
        match self.next() {
            Tok::Int(i) => Ok(Node::Const(Py::Int(i))),
            Tok::Float(f) => Ok(Node::Const(Py::Float(f))),
            Tok::Str(x) => Ok(Node::Const(s(&x))),
            Tok::Bytes(b) => Ok(Node::Const(Py::Bytes(Rc::from(b)))),
            Tok::Name(n) => match n.as_str() {
                "None" => Ok(Node::Const(Py::None)),
                "True" => Ok(Node::Const(Py::Bool(true))),
                "False" => Ok(Node::Const(Py::Bool(false))),
                k if KEYWORDS.contains(&k) => Err(syntax_err("invalid syntax")),
                _ => Ok(Node::Name(n)),
            },
            Tok::Op("(") => {
                let (items, comp, trailing) = self.parse_items(")")?;
                if let Some(gens) = comp {
                    return Ok(Node::Comp(CompKind::Gen, Box::new(items.into_iter().next().unwrap()), gens));
                }
                if items.len() == 1 && !trailing { Ok(items.into_iter().next().unwrap()) } else { Ok(Node::Tuple(items)) }
            }
            Tok::Op("[") => {
                let (items, comp, _) = self.parse_items("]")?;
                if let Some(gens) = comp {
                    return Ok(Node::Comp(CompKind::List, Box::new(items.into_iter().next().unwrap()), gens));
                }
                Ok(Node::List(items))
            }
            Tok::Op("{") => {
                if self.is_op("}") {
                    return Err(syntax_err("dict literals are not supported in filter expressions"));
                }
                let (items, comp, _) = self.parse_items("}")?;
                if let Some(gens) = comp {
                    return Ok(Node::Comp(CompKind::Set, Box::new(items.into_iter().next().unwrap()), gens));
                }
                Ok(Node::Set(items))
            }
            Tok::End => Err(syntax_err("invalid syntax")),
            _ => Err(syntax_err("invalid syntax")),
        }
    }
}

fn parse(src: &str) -> R<Node> {
    let toks = lex(src)?;
    let mut p = Parser { toks, pos: 0 };
    if matches!(p.peek(), Tok::End) {
        return Err(syntax_err("invalid syntax"));
    }
    let n = p.parse_top()?;
    if !matches!(p.peek(), Tok::End) {
        return Err(syntax_err("invalid syntax"));
    }
    Ok(n)
}

// ------------------------------------------------------------ public API ---

/// A compiled `--filter` expression. Compilation errors are kept and raised
/// on first evaluation, like Python's lazy `eval(expr)`.
pub struct Filter {
    ast: R<Node>,
}

impl Filter {
    pub fn new(src: &str) -> Filter {
        Filter { ast: parse(src) }
    }

    /// Evaluate the expression with `m` bound to `value` (a message, or a
    /// `--field` selection described by `field`) and apply Python truthiness.
    pub fn matches(&self, value: &Value, field: Option<&Field>) -> Result<bool, PyErr> {
        self.matches_py(from_value(value, field))
    }

    /// `m` bound to raw serialized bytes (`echo --raw`).
    pub fn matches_bytes(&self, raw: &[u8]) -> Result<bool, PyErr> {
        self.matches_py(Py::Bytes(Rc::from(raw)))
    }

    pub fn matches_py(&self, m: Py) -> Result<bool, PyErr> {
        truthy(&self.eval_py(m)?)
    }

    pub fn eval_py(&self, m: Py) -> Result<Py, PyErr> {
        let ast = self.ast.as_ref().map_err(|e| e.clone())?;
        let mut env = Env { vars: vec![("m".into(), m)] };
        env.eval(ast)
    }
}

/// Evaluate `src` with `m` bound to `m` (for tests and tools).
pub fn eval(src: &str, m: Py) -> Result<Py, PyErr> {
    Filter::new(src).eval_py(m)
}

// ----------------------------------------------------------- evaluation ----

struct Env {
    vars: Vec<(String, Py)>,
}

const BUILTINS: &[&str] = &[
    "len", "abs", "min", "max", "sum", "int", "float", "str", "bool", "round", "any", "all", "list", "tuple", "sorted",
    "reversed", "range", "repr", "ord", "chr", "hex", "oct", "bin", "isinstance", "divmod", "pow", "enumerate", "zip",
    "set", "bytes", "getattr", "hasattr", "type",
];

impl Env {
    fn lookup(&self, name: &str) -> R<Py> {
        if let Some((_, v)) = self.vars.iter().rev().find(|(n, _)| n == name) {
            return Ok(v.clone());
        }
        if let Some(b) = BUILTINS.iter().find(|b| **b == name) {
            return Ok(Py::Builtin(b));
        }
        Err(PyErr::new("NameError", format!("name '{name}' is not defined")))
    }

    fn eval(&mut self, n: &Node) -> R<Py> {
        Ok(match n {
            Node::Const(v) => v.clone(),
            Node::Name(x) => self.lookup(x)?,
            Node::Attr(o, a) => getattr(&self.eval(o)?, a)?,
            Node::Index(o, sub) => {
                let obj = self.eval(o)?;
                match &**sub {
                    Sub::Index(i) => {
                        let i = self.eval(i)?;
                        index(&obj, &i)?
                    }
                    Sub::Slice(a, b, c) => {
                        let mut opt = |x: &Option<Node>| -> R<Option<Py>> { x.as_ref().map(|n| self.eval(n)).transpose() };
                        let (a, b, c) = (opt(a)?, opt(b)?, opt(c)?);
                        slice(&obj, a, b, c)?
                    }
                }
            }
            Node::Call(f, args, kwargs) => {
                let f = self.eval(f)?;
                let args = args.iter().map(|a| self.eval(a)).collect::<R<Vec<_>>>()?;
                let kwargs = kwargs.iter().map(|(k, v)| Ok((k.clone(), self.eval(v)?))).collect::<R<Vec<_>>>()?;
                call(&f, args, kwargs)?
            }
            Node::Neg(x) => unary("-", &self.eval(x)?)?,
            Node::Pos(x) => unary("+", &self.eval(x)?)?,
            Node::Invert(x) => unary("~", &self.eval(x)?)?,
            Node::Not(x) => Py::Bool(!truthy(&self.eval(x)?)?),
            Node::Bin(op, a, b) => {
                let a = self.eval(a)?;
                let b = self.eval(b)?;
                binop(op, &a, &b)?
            }
            Node::Compare(first, rest) => {
                let mut lhs = self.eval(first)?;
                let mut result = Py::Bool(true);
                for (i, (op, rn)) in rest.iter().enumerate() {
                    let rhs = self.eval(rn)?;
                    result = compare(*op, &lhs, &rhs)?;
                    if i + 1 < rest.len() && !truthy(&result)? {
                        return Ok(result);
                    }
                    lhs = rhs;
                }
                result
            }
            Node::And(v) => {
                let mut last = Py::Bool(true);
                for x in v {
                    last = self.eval(x)?;
                    if !truthy(&last)? {
                        return Ok(last);
                    }
                }
                last
            }
            Node::Or(v) => {
                let mut last = Py::Bool(false);
                for x in v {
                    last = self.eval(x)?;
                    if truthy(&last)? {
                        return Ok(last);
                    }
                }
                last
            }
            Node::IfElse(c, a, b) => {
                if truthy(&self.eval(c)?)? {
                    self.eval(a)?
                } else {
                    self.eval(b)?
                }
            }
            Node::List(v) => list(v.iter().map(|x| self.eval(x)).collect::<R<_>>()?),
            Node::Tuple(v) => tuple(v.iter().map(|x| self.eval(x)).collect::<R<_>>()?),
            Node::Set(v) => {
                let items = v.iter().map(|x| self.eval(x)).collect::<R<Vec<_>>>()?;
                dedup(items)?
            }
            Node::Comp(kind, elt, gens) => {
                let mut out = Vec::new();
                let base = self.vars.len();
                let r = self.comp(elt, gens, 0, &mut out);
                self.vars.truncate(base);
                r?;
                match kind {
                    CompKind::Set => dedup(out)?,
                    _ => list(out),
                }
            }
        })
    }

    fn comp(&mut self, elt: &Node, gens: &[CompFor], i: usize, out: &mut Vec<Py>) -> R<()> {
        if i == gens.len() {
            out.push(self.eval(elt)?);
            return Ok(());
        }
        let g = &gens[i];
        let items = iterate(&self.eval(&g.iter)?)?;
        'outer: for item in items {
            let mark = self.vars.len();
            self.bind(&g.target, item)?;
            for c in &g.conds {
                if !truthy(&self.eval(c)?)? {
                    self.vars.truncate(mark);
                    continue 'outer;
                }
            }
            self.comp(elt, gens, i + 1, out)?;
            self.vars.truncate(mark);
        }
        Ok(())
    }

    fn bind(&mut self, t: &Target, v: Py) -> R<()> {
        match t {
            Target::Name(n) => self.vars.push((n.clone(), v)),
            Target::Tuple(ts) => {
                let items = iterate(&v)?;
                if items.len() != ts.len() {
                    return Err(if items.len() > ts.len() {
                        value_err(format!("too many values to unpack (expected {})", ts.len()))
                    } else {
                        value_err(format!("not enough values to unpack (expected {}, got {})", ts.len(), items.len()))
                    });
                }
                for (t, v) in ts.iter().zip(items) {
                    self.bind(t, v)?;
                }
            }
        }
        Ok(())
    }
}

fn dedup(items: Vec<Py>) -> R<Py> {
    let mut out: Vec<Py> = Vec::new();
    for i in items {
        if matches!(i, Py::List(_) | Py::Nd(..) | Py::PyArray(..) | Py::Msg(_)) {
            return Err(type_err(format!("unhashable type: '{}'", type_name(&i))));
        }
        if !out.iter().any(|o| eq(o, &i)) {
            out.push(i);
        }
    }
    Ok(list(out))
}

// ------------------------------------------------------------ semantics ----

pub fn truthy(v: &Py) -> R<bool> {
    Ok(match v {
        Py::None => false,
        Py::Bool(b) => *b,
        Py::Int(i) => *i != 0,
        Py::Float(f) => *f != 0.0,
        Py::Str(x) => !x.is_empty(),
        Py::Bytes(b) => !b.is_empty(),
        Py::List(v) | Py::Tuple(v) | Py::PyArray(_, v) => !v.is_empty(),
        Py::Nd(_, v, _) => match v.len() {
            0 => false,
            1 => truthy(&v[0])?,
            _ => {
                return Err(value_err(
                    "The truth value of an array with more than one element is ambiguous. Use a.any() or a.all()",
                ));
            }
        },
        Py::Msg(_) | Py::Builtin(_) | Py::Method(..) => true,
    })
}

#[derive(Clone, Copy)]
enum Num {
    I(i128),
    F(f64),
}

fn num(v: &Py) -> Option<Num> {
    match v {
        Py::Bool(b) => Some(Num::I(*b as i128)),
        Py::Int(i) => Some(Num::I(*i)),
        Py::Float(f) => Some(Num::F(*f)),
        _ => None,
    }
}

fn as_f(n: Num) -> f64 {
    match n {
        Num::I(i) => i as f64,
        Num::F(f) => f,
    }
}

/// Python `==` for non-array operands.
pub fn eq(a: &Py, b: &Py) -> bool {
    match (a, b) {
        (Py::None, Py::None) => true,
        (Py::Str(x), Py::Str(y)) => x == y,
        (Py::Bytes(x), Py::Bytes(y)) => x == y,
        (Py::List(x), Py::List(y)) | (Py::Tuple(x), Py::Tuple(y)) => seq_eq(x, y),
        (Py::PyArray(_, x), Py::PyArray(_, y)) => seq_eq(x, y),
        (Py::Nd(_, x, _), Py::Nd(_, y, _)) => seq_eq(x, y),
        (Py::Msg(x), Py::Msg(y)) => x == y,
        (Py::Builtin(x), Py::Builtin(y)) => x == y,
        _ => match (num(a), num(b)) {
            (Some(Num::I(x)), Some(Num::I(y))) => x == y,
            (Some(x), Some(y)) => as_f(x) == as_f(y),
            _ => false,
        },
    }
}

fn seq_eq(x: &[Py], y: &[Py]) -> bool {
    x.len() == y.len() && x.iter().zip(y).all(|(a, b)| eq(a, b))
}

fn op_symbol(op: Cmp) -> &'static str {
    match op {
        Cmp::Lt => "<",
        Cmp::Le => "<=",
        Cmp::Gt => ">",
        Cmp::Ge => ">=",
        Cmp::Eq => "==",
        Cmp::Ne => "!=",
        Cmp::In => "in",
        Cmp::NotIn => "not in",
        Cmp::Is => "is",
        Cmp::IsNot => "is not",
    }
}

/// Python ordering; `None` when unordered (NaN).
fn order(op: Cmp, a: &Py, b: &Py) -> R<Option<Ordering>> {
    let unsupported =
        || type_err(format!("'{}' not supported between instances of '{}' and '{}'", op_symbol(op), type_name(a), type_name(b)));
    Ok(match (a, b) {
        (Py::Str(x), Py::Str(y)) => Some(x.cmp(y)),
        (Py::Bytes(x), Py::Bytes(y)) => Some(x.cmp(y)),
        (Py::List(x), Py::List(y)) | (Py::Tuple(x), Py::Tuple(y)) | (Py::PyArray(_, x), Py::PyArray(_, y)) => {
            for (p, q) in x.iter().zip(y.iter()) {
                if !eq(p, q) {
                    return order(op, p, q);
                }
            }
            Some(x.len().cmp(&y.len()))
        }
        _ => match (num(a), num(b)) {
            (Some(Num::I(x)), Some(Num::I(y))) => Some(x.cmp(&y)),
            (Some(x), Some(y)) => as_f(x).partial_cmp(&as_f(y)),
            _ => return Err(unsupported()),
        },
    })
}

fn is_arrayish(v: &Py) -> bool {
    matches!(v, Py::Nd(..))
}

/// Operand of a numpy elementwise operation: elements, or a scalar.
fn nd_operand(v: &Py) -> Result<Vec<Py>, Py> {
    match v {
        Py::Nd(_, x, _) | Py::List(x) | Py::Tuple(x) | Py::PyArray(_, x) => Ok((**x).clone()),
        other => Err(other.clone()),
    }
}

fn nd_dtype(items: &[Py], hint: &'static str) -> &'static str {
    if items.iter().all(|x| matches!(x, Py::Bool(_))) && !items.is_empty() {
        "bool"
    } else if items.iter().any(|x| matches!(x, Py::Float(_))) {
        if hint.starts_with("float") { hint } else { "float64" }
    } else if hint == "bool" || hint.starts_with("float") {
        "int64"
    } else {
        hint
    }
}

/// numpy broadcasting of a binary function over 1-D operands.
fn elementwise(a: &Py, b: &Py, is_cmp: bool, f: &dyn Fn(&Py, &Py) -> R<Py>) -> R<Py> {
    let hint = match (a, b) {
        (Py::Nd(d, ..), _) | (_, Py::Nd(d, ..)) => *d,
        _ => "float64",
    };
    let out: Vec<Py> = match (nd_operand(a), nd_operand(b)) {
        (Ok(x), Ok(y)) => {
            if x.len() != y.len() && x.len() != 1 && y.len() != 1 {
                if is_cmp {
                    // numpy 1.x: "elementwise comparison failed" -> scalar result
                    return Ok(Py::Bool(false));
                }
                return Err(value_err(format!("operands could not be broadcast together with shapes ({},) ({},) ", x.len(), y.len())));
            }
            let n = x.len().max(y.len());
            (0..n)
                .map(|i| f(&x[if x.len() == 1 { 0 } else { i }], &y[if y.len() == 1 { 0 } else { i }]))
                .collect::<R<_>>()?
        }
        (Ok(x), Err(sc)) => x.iter().map(|e| f(e, &sc)).collect::<R<_>>()?,
        (Err(sc), Ok(y)) => y.iter().map(|e| f(&sc, e)).collect::<R<_>>()?,
        (Err(_), Err(_)) => unreachable!(),
    };
    let dt = if is_cmp { "bool" } else { nd_dtype(&out, hint) };
    Ok(Py::Nd(dt, Rc::new(out), None))
}

fn compare(op: Cmp, a: &Py, b: &Py) -> R<Py> {
    match op {
        Cmp::In | Cmp::NotIn => {
            let r = contains(b, a)?;
            return Ok(Py::Bool(if op == Cmp::In { r } else { !r }));
        }
        Cmp::Is | Cmp::IsNot => {
            let same = match (a, b) {
                (Py::None, Py::None) => true,
                (Py::Bool(x), Py::Bool(y)) => x == y,
                (Py::Builtin(x), Py::Builtin(y)) => x == y,
                (Py::Msg(x), Py::Msg(y)) => Rc::ptr_eq(x, y),
                (Py::Str(x), Py::Str(y)) => Rc::ptr_eq(x, y),
                (Py::Int(x), Py::Int(y)) => x == y && (-5..=256).contains(x),
                _ => false,
            };
            return Ok(Py::Bool(if op == Cmp::Is { same } else { !same }));
        }
        _ => {}
    }
    if is_arrayish(a) || is_arrayish(b) {
        return elementwise(a, b, true, &|x, y| compare(op, x, y));
    }
    Ok(Py::Bool(match op {
        Cmp::Eq => eq(a, b),
        Cmp::Ne => !eq(a, b),
        _ => {
            let o = order(op, a, b)?;
            match (op, o) {
                (_, None) => false,
                (Cmp::Lt, Some(o)) => o == Ordering::Less,
                (Cmp::Le, Some(o)) => o != Ordering::Greater,
                (Cmp::Gt, Some(o)) => o == Ordering::Greater,
                (Cmp::Ge, Some(o)) => o != Ordering::Less,
                _ => unreachable!(),
            }
        }
    }))
}

fn contains(container: &Py, item: &Py) -> R<bool> {
    Ok(match container {
        Py::Str(h) => match item {
            Py::Str(n) => h.contains(&**n),
            _ => return Err(type_err(format!("'in <string>' requires string as left operand, not {}", type_name(item)))),
        },
        Py::Bytes(h) => match item {
            Py::Bytes(n) => n.is_empty() || h.windows(n.len()).any(|w| w == &**n),
            Py::Int(i) => {
                if !(0..=255).contains(i) {
                    return Err(value_err("byte must be in range(0, 256)"));
                }
                h.contains(&(*i as u8))
            }
            _ => return Err(type_err(format!("a bytes-like object is required, not '{}'", type_name(item)))),
        },
        Py::List(v) | Py::Tuple(v) | Py::PyArray(_, v) => v.iter().any(|x| eq(x, item)),
        Py::Nd(..) => {
            let r = compare(Cmp::Eq, container, item)?;
            match r {
                Py::Nd(_, v, _) => v.iter().any(|x| matches!(x, Py::Bool(true))),
                other => truthy(&other)?,
            }
        }
        other => return Err(type_err(format!("argument of type '{}' is not iterable", type_name(other)))),
    })
}

fn unary(op: &str, v: &Py) -> R<Py> {
    if let Py::Nd(d, items, _) = v {
        let out = items.iter().map(|x| unary(op, x)).collect::<R<Vec<_>>>()?;
        return Ok(Py::Nd(nd_dtype(&out, d), Rc::new(out), None));
    }
    let bad = || type_err(format!("bad operand type for unary {op}: '{}'", type_name(v)));
    match (op, num(v)) {
        ("-", Some(Num::I(i))) => Ok(Py::Int(i.checked_neg().ok_or_else(overflow)?)),
        ("-", Some(Num::F(f))) => Ok(Py::Float(-f)),
        ("+", Some(Num::I(i))) => Ok(Py::Int(i)),
        ("+", Some(Num::F(f))) => Ok(Py::Float(f)),
        ("~", Some(Num::I(i))) => Ok(Py::Int(!i)),
        _ => Err(bad()),
    }
}

fn overflow() -> PyErr {
    PyErr::new("OverflowError", "integer result too large")
}

fn floor_div_i(a: i128, b: i128) -> i128 {
    let q = a / b;
    if (a % b != 0) && ((a < 0) != (b < 0)) { q - 1 } else { q }
}

fn py_mod_f(a: f64, b: f64) -> f64 {
    let m = a % b;
    if m != 0.0 && ((m < 0.0) != (b < 0.0)) { m + b } else if m == 0.0 { 0.0_f64.copysign(b) } else { m }
}

fn repeat(items: &[Py], n: i128) -> Vec<Py> {
    let n = n.max(0) as usize;
    let mut out = Vec::with_capacity(items.len() * n);
    for _ in 0..n {
        out.extend(items.iter().cloned());
    }
    out
}

fn binop(op: &str, a: &Py, b: &Py) -> R<Py> {
    if is_arrayish(a) || is_arrayish(b) {
        return elementwise(a, b, false, &|x, y| binop(op, x, y));
    }
    let unsupported = || type_err(format!("unsupported operand type(s) for {op}: '{}' and '{}'", type_name(a), type_name(b)));
    // sequences
    match (op, a, b) {
        ("+", Py::Str(x), Py::Str(y)) => return Ok(s(&format!("{x}{y}"))),
        ("+", Py::Str(_), _) => return Err(type_err(format!("can only concatenate str (not \"{}\") to str", type_name(b)))),
        ("+", Py::Bytes(x), Py::Bytes(y)) => return Ok(Py::Bytes(Rc::from([&x[..], &y[..]].concat()))),
        ("+", Py::List(x), Py::List(y)) => return Ok(list([&x[..], &y[..]].concat())),
        ("+", Py::List(_), _) => return Err(type_err(format!("can only concatenate list (not \"{}\") to list", type_name(b)))),
        ("+", Py::Tuple(x), Py::Tuple(y)) => return Ok(tuple([&x[..], &y[..]].concat())),
        ("+", Py::PyArray(c, x), Py::PyArray(_, y)) => return Ok(Py::PyArray(*c, Rc::new([&x[..], &y[..]].concat()))),
        ("*", Py::Str(x), _) | ("*", _, Py::Str(x)) => {
            if let Some(Num::I(n)) = num(if matches!(a, Py::Str(_)) { b } else { a }) {
                return Ok(s(&x.repeat(n.max(0) as usize)));
            }
            return Err(type_err(format!("can't multiply sequence by non-int of type '{}'", type_name(if matches!(a, Py::Str(_)) { b } else { a }))));
        }
        ("*", Py::List(x), _) | ("*", _, Py::List(x)) | ("*", Py::Tuple(x), _) | ("*", _, Py::Tuple(x)) => {
            let other = if matches!(a, Py::List(_) | Py::Tuple(_)) { b } else { a };
            let Some(Num::I(n)) = num(other) else {
                return Err(type_err(format!("can't multiply sequence by non-int of type '{}'", type_name(other))));
            };
            let out = repeat(x, n);
            return Ok(if matches!(a, Py::Tuple(_)) || matches!(b, Py::Tuple(_)) { tuple(out) } else { list(out) });
        }
        ("*", Py::Bytes(x), _) | ("*", _, Py::Bytes(x)) => {
            let other = if matches!(a, Py::Bytes(_)) { b } else { a };
            let Some(Num::I(n)) = num(other) else { return Err(unsupported()) };
            return Ok(Py::Bytes(Rc::from(x.repeat(n.max(0) as usize))));
        }
        ("%", Py::Str(f), _) => return format_percent(f, b),
        _ => {}
    }
    let (Some(x), Some(y)) = (num(a), num(b)) else { return Err(unsupported()) };
    let both_bool = matches!((a, b), (Py::Bool(_), Py::Bool(_)));
    Ok(match (x, y) {
        (Num::I(x), Num::I(y)) => match op {
            "+" => Py::Int(x.checked_add(y).ok_or_else(overflow)?),
            "-" => Py::Int(x.checked_sub(y).ok_or_else(overflow)?),
            "*" => Py::Int(x.checked_mul(y).ok_or_else(overflow)?),
            "/" => {
                if y == 0 {
                    return Err(PyErr::new("ZeroDivisionError", "division by zero"));
                }
                Py::Float(x as f64 / y as f64)
            }
            "//" => {
                if y == 0 {
                    return Err(PyErr::new("ZeroDivisionError", "integer division or modulo by zero"));
                }
                Py::Int(floor_div_i(x, y))
            }
            "%" => {
                if y == 0 {
                    return Err(PyErr::new("ZeroDivisionError", "integer modulo by zero"));
                }
                Py::Int(x - floor_div_i(x, y) * y)
            }
            "**" => {
                if y >= 0 {
                    let e = u32::try_from(y).map_err(|_| overflow())?;
                    Py::Int(x.checked_pow(e).ok_or_else(overflow)?)
                } else {
                    if x == 0 {
                        return Err(PyErr::new("ZeroDivisionError", "0.0 cannot be raised to a negative power"));
                    }
                    Py::Float((x as f64).powf(y as f64))
                }
            }
            "&" if both_bool => Py::Bool(x & y != 0),
            "|" if both_bool => Py::Bool(x | y != 0),
            "^" if both_bool => Py::Bool(x ^ y != 0),
            "&" => Py::Int(x & y),
            "|" => Py::Int(x | y),
            "^" => Py::Int(x ^ y),
            "<<" => {
                if y < 0 {
                    return Err(value_err("negative shift count"));
                }
                Py::Int(x.checked_shl(y as u32).filter(|r| r >> y as u32 == x).ok_or_else(overflow)?)
            }
            ">>" => {
                if y < 0 {
                    return Err(value_err("negative shift count"));
                }
                Py::Int(if y >= 127 { if x < 0 { -1 } else { 0 } } else { x >> y })
            }
            _ => return Err(unsupported()),
        },
        (x, y) => {
            let (x, y) = (as_f(x), as_f(y));
            match op {
                "+" => Py::Float(x + y),
                "-" => Py::Float(x - y),
                "*" => Py::Float(x * y),
                "/" => {
                    if y == 0.0 {
                        return Err(PyErr::new("ZeroDivisionError", "float division by zero"));
                    }
                    Py::Float(x / y)
                }
                "//" => {
                    if y == 0.0 {
                        return Err(PyErr::new("ZeroDivisionError", "float floor division by zero"));
                    }
                    Py::Float(((x - py_mod_f(x, y)) / y).round())
                }
                "%" => {
                    if y == 0.0 {
                        return Err(PyErr::new("ZeroDivisionError", "float modulo"));
                    }
                    Py::Float(py_mod_f(x, y))
                }
                "**" => {
                    if x == 0.0 && y < 0.0 {
                        return Err(PyErr::new("ZeroDivisionError", "0.0 cannot be raised to a negative power"));
                    }
                    if x < 0.0 && y.fract() != 0.0 {
                        return Err(value_err("complex results are not supported"));
                    }
                    Py::Float(x.powf(y))
                }
                _ => return Err(unsupported()),
            }
        }
    })
}

/// printf-style `str % args` (the common `%s %d %i %f %r %x %%` subset).
fn format_percent(fmt: &str, args: &Py) -> R<Py> {
    let args: Vec<Py> = match args {
        Py::Tuple(v) => (**v).clone(),
        other => vec![other.clone()],
    };
    let mut it = args.into_iter();
    let mut out = String::new();
    let c: Vec<char> = fmt.chars().collect();
    let mut i = 0;
    while i < c.len() {
        if c[i] != '%' {
            out.push(c[i]);
            i += 1;
            continue;
        }
        i += 1;
        let mut spec = String::new();
        while i < c.len() && "0123456789.-+ #".contains(c[i]) {
            spec.push(c[i]);
            i += 1;
        }
        let Some(&conv) = c.get(i) else { return Err(value_err("incomplete format")) };
        i += 1;
        if conv == '%' {
            out.push('%');
            continue;
        }
        let arg = it.next().ok_or_else(|| type_err("not enough arguments for format string"))?;
        let prec = spec.split_once('.').and_then(|(_, p)| p.parse::<usize>().ok());
        let text = match conv {
            's' => py_str(&arg),
            'r' | 'a' => py_repr(&arg),
            'd' | 'i' | 'u' => match to_int(&arg)? {
                Py::Int(v) => v.to_string(),
                _ => unreachable!(),
            },
            'f' | 'F' => format!("{:.*}", prec.unwrap_or(6), to_float(&arg)?),
            'e' => {
                let t = format!("{:.*e}", prec.unwrap_or(6), to_float(&arg)?);
                let (m, e) = t.split_once('e').unwrap();
                let ev: i32 = e.parse().unwrap();
                format!("{m}e{}{:02}", if ev < 0 { '-' } else { '+' }, ev.abs())
            }
            'x' => format!("{:x}", as_int(&arg)?),
            'X' => format!("{:X}", as_int(&arg)?),
            'o' => format!("{:o}", as_int(&arg)?),
            _ => return Err(value_err(format!("unsupported format character '{conv}'"))),
        };
        let width: usize = spec.split('.').next().unwrap_or("").trim_start_matches(['-', '+', ' ', '#', '0']).parse().unwrap_or(0);
        let pad = width.saturating_sub(text.chars().count());
        if spec.starts_with('-') {
            out.push_str(&text);
            out.push_str(&" ".repeat(pad));
        } else if spec.starts_with('0') && conv != 's' {
            out.push_str(&"0".repeat(pad));
            out.push_str(&text);
        } else {
            out.push_str(&" ".repeat(pad));
            out.push_str(&text);
        }
    }
    if it.next().is_some() {
        return Err(type_err("not all arguments converted during string formatting"));
    }
    Ok(s(&out))
}

// ------------------------------------------------ attributes / indexing ----

const STR_METHODS: &[&str] = &[
    "startswith", "endswith", "lower", "upper", "strip", "lstrip", "rstrip", "find", "rfind", "index", "rindex", "split",
    "rsplit", "count", "replace", "isdigit", "isalpha", "isalnum", "isspace", "isupper", "islower", "isnumeric",
    "isdecimal", "join", "title", "capitalize", "casefold", "swapcase", "zfill", "partition", "rpartition", "encode",
    "splitlines", "removeprefix", "removesuffix", "center", "ljust", "rjust", "format", "istitle", "isidentifier",
    "isascii",
];
const BYTES_METHODS: &[&str] = &["decode", "hex", "startswith", "endswith", "count", "find", "index", "lower", "upper", "strip"];
const LIST_METHODS: &[&str] = &["count", "index"];
const ARRAY_METHODS: &[&str] = &["count", "index", "tolist", "tobytes"];
const ND_METHODS: &[&str] = &["any", "all", "sum", "mean", "min", "max", "tolist", "argmax", "argmin", "item", "prod", "std", "copy"];

fn getattr(obj: &Py, name: &str) -> R<Py> {
    let no_attr = || PyErr::new("AttributeError", format!("'{}' object has no attribute '{name}'", type_name(obj)));
    let method = |names: &[&str]| -> R<Py> {
        if names.contains(&name) { Ok(Py::Method(Rc::new(obj.clone()), Rc::from(name))) } else { Err(no_attr()) }
    };
    match obj {
        Py::Msg(m) => {
            if let Some(i) = m.schema.fields.iter().position(|f| f.name == name) {
                return Ok(from_value(&m.fields[i], Some(&m.schema.fields[i])));
            }
            if let Some(c) = m.schema.constants.iter().find(|c| c.name == name) {
                return Ok(constant(c));
            }
            Err(no_attr())
        }
        Py::Str(_) => method(STR_METHODS),
        Py::Bytes(_) => method(BYTES_METHODS),
        Py::List(_) | Py::Tuple(_) => method(LIST_METHODS),
        Py::PyArray(code, v) => match name {
            "typecode" => Ok(s(&code.to_string())),
            "itemsize" => Ok(Py::Int(typecode_size(*code))),
            _ => {
                let _ = v;
                method(ARRAY_METHODS)
            }
        },
        Py::Nd(_, v, _) => match name {
            "size" => Ok(Py::Int(v.len() as i128)),
            "ndim" => Ok(Py::Int(1)),
            "shape" => Ok(tuple(vec![Py::Int(v.len() as i128)])),
            "T" => Ok(obj.clone()),
            _ => method(ND_METHODS),
        },
        Py::Int(i) => match name {
            "real" | "numerator" => Ok(Py::Int(*i)),
            "imag" => Ok(Py::Int(0)),
            "denominator" => Ok(Py::Int(1)),
            "bit_length" => method(&["bit_length"]),
            _ => Err(no_attr()),
        },
        Py::Bool(b) => match name {
            "real" | "numerator" => Ok(Py::Int(*b as i128)),
            "imag" => Ok(Py::Int(0)),
            _ => Err(no_attr()),
        },
        Py::Float(f) => match name {
            "real" => Ok(Py::Float(*f)),
            "imag" => Ok(Py::Float(0.0)),
            "is_integer" => method(&["is_integer"]),
            _ => Err(no_attr()),
        },
        _ => Err(no_attr()),
    }
}

fn typecode_size(c: char) -> i128 {
    match c {
        'b' | 'B' => 1,
        'h' | 'H' => 2,
        'i' | 'I' | 'f' => 4,
        _ => 8,
    }
}

fn as_index(i: &Py, what: &str, container: &Py) -> R<i128> {
    match i {
        Py::Int(v) => Ok(*v),
        Py::Bool(b) => Ok(*b as i128),
        _ if matches!(container, Py::Nd(..)) => Err(PyErr::new(
            "IndexError",
            "only integers, slices (`:`), ellipsis (`...`), numpy.newaxis (`None`) and integer or boolean arrays are valid indices",
        )),
        _ => Err(type_err(format!("{what} indices must be integers or slices, not {}", type_name(i)))),
    }
}

fn index(obj: &Py, i: &Py) -> R<Py> {
    let norm = |idx: i128, len: usize, err: &dyn Fn() -> PyErr| -> R<usize> {
        let j = if idx < 0 { idx + len as i128 } else { idx };
        if j < 0 || j >= len as i128 { Err(err()) } else { Ok(j as usize) }
    };
    match obj {
        Py::Str(x) => {
            let idx = as_index(i, "string", obj)?;
            let chars: Vec<char> = x.chars().collect();
            let j = norm(idx, chars.len(), &|| PyErr::new("IndexError", "string index out of range"))?;
            Ok(s(&chars[j].to_string()))
        }
        Py::Bytes(b) => {
            let idx = as_index(i, "byte", obj)?;
            let j = norm(idx, b.len(), &|| PyErr::new("IndexError", "index out of range"))?;
            Ok(Py::Int(b[j] as i128))
        }
        Py::List(v) | Py::Tuple(v) => {
            let what = if matches!(obj, Py::List(_)) { "list" } else { "tuple" };
            let idx = as_index(i, what, obj)?;
            let j = norm(idx, v.len(), &|| PyErr::new("IndexError", format!("{what} index out of range")))?;
            Ok(v[j].clone())
        }
        Py::PyArray(_, v) => {
            let idx = as_index(i, "array", obj)?;
            let j = norm(idx, v.len(), &|| PyErr::new("IndexError", "array index out of range"))?;
            Ok(v[j].clone())
        }
        Py::Nd(d, v, _) => {
            // boolean mask / integer index arrays
            if let Py::Nd(_, mask, _) | Py::List(mask) = i
                && (matches!(i, Py::Nd(..)) || !mask.is_empty())
            {
                if mask.iter().all(|x| matches!(x, Py::Bool(_))) {
                    if mask.len() != v.len() {
                        return Err(PyErr::new(
                            "IndexError",
                            format!(
                                "boolean index did not match indexed array along dimension 0; dimension is {} but corresponding boolean dimension is {}",
                                v.len(),
                                mask.len()
                            ),
                        ));
                    }
                    let out: Vec<Py> = v.iter().zip(mask.iter()).filter(|(_, m)| matches!(m, Py::Bool(true))).map(|(x, _)| x.clone()).collect();
                    return Ok(Py::Nd(d, Rc::new(out), None));
                }
                let mut out = Vec::new();
                for m in mask.iter() {
                    out.push(index(obj, m)?);
                }
                return Ok(Py::Nd(d, Rc::new(out), None));
            }
            let idx = as_index(i, "array", obj)?;
            let len = v.len();
            let j = norm(idx, len, &|| PyErr::new("IndexError", format!("index {idx} is out of bounds for axis 0 with size {len}")))?;
            Ok(v[j].clone())
        }
        Py::Msg(_) | Py::Int(_) | Py::Float(_) | Py::Bool(_) | Py::None | Py::Builtin(_) | Py::Method(..) => {
            Err(type_err(format!("'{}' object is not subscriptable", type_name(obj))))
        }
    }
}

/// `PySlice_AdjustIndices`: the selected positions.
fn slice_positions(len: usize, start: Option<i128>, stop: Option<i128>, step: Option<i128>) -> R<Vec<usize>> {
    let len = len as i128;
    let step = step.unwrap_or(1);
    if step == 0 {
        return Err(value_err("slice step cannot be zero"));
    }
    let adj = |v: Option<i128>, def: i128, lo: i128, hi: i128| -> i128 {
        match v {
            None => def,
            Some(x) => {
                let x = if x < 0 { x + len } else { x };
                x.clamp(lo, hi)
            }
        }
    };
    let mut out = Vec::new();
    if step > 0 {
        let a = adj(start, 0, 0, len);
        let b = adj(stop, len, 0, len);
        let mut i = a;
        while i < b {
            out.push(i as usize);
            i += step;
        }
    } else {
        let a = adj(start, len - 1, -1, len - 1);
        let b = adj(stop, -1, -1, len - 1);
        let mut i = a;
        while i > b {
            out.push(i as usize);
            i += step;
        }
    }
    Ok(out)
}

fn slice(obj: &Py, a: Option<Py>, b: Option<Py>, c: Option<Py>) -> R<Py> {
    let conv = |v: Option<Py>| -> R<Option<i128>> {
        match v {
            None | Some(Py::None) => Ok(None),
            Some(Py::Int(i)) => Ok(Some(i)),
            Some(Py::Bool(x)) => Ok(Some(x as i128)),
            Some(_) => Err(type_err("slice indices must be integers or None or have an __index__ method")),
        }
    };
    let (a, b, c) = (conv(a)?, conv(b)?, conv(c)?);
    let pick = |v: &[Py]| -> R<Vec<Py>> { Ok(slice_positions(v.len(), a, b, c)?.into_iter().map(|i| v[i].clone()).collect()) };
    Ok(match obj {
        Py::Str(x) => {
            let chars: Vec<char> = x.chars().collect();
            s(&slice_positions(chars.len(), a, b, c)?.into_iter().map(|i| chars[i]).collect::<String>())
        }
        Py::Bytes(x) => Py::Bytes(Rc::from(slice_positions(x.len(), a, b, c)?.into_iter().map(|i| x[i]).collect::<Vec<u8>>())),
        Py::List(v) => list(pick(v)?),
        Py::Tuple(v) => tuple(pick(v)?),
        Py::PyArray(code, v) => Py::PyArray(*code, Rc::new(pick(v)?)),
        Py::Nd(d, v, _) => Py::Nd(d, Rc::new(pick(v)?), None),
        other => return Err(type_err(format!("'{}' object is not subscriptable", type_name(other)))),
    })
}

fn iterate(v: &Py) -> R<Vec<Py>> {
    Ok(match v {
        Py::Str(x) => x.chars().map(|c| s(&c.to_string())).collect(),
        Py::Bytes(b) => b.iter().map(|x| Py::Int(*x as i128)).collect(),
        Py::List(v) | Py::Tuple(v) | Py::PyArray(_, v) => (**v).clone(),
        Py::Nd(_, v, _) => (**v).clone(),
        other => return Err(type_err(format!("'{}' object is not iterable", type_name(other)))),
    })
}

// --------------------------------------------------------- str / repr ------

fn float_str(f: f64) -> String {
    pyfmt::float_repr(f)
}

pub fn py_repr(v: &Py) -> String {
    match v {
        Py::None => "None".into(),
        Py::Bool(b) => if *b { "True" } else { "False" }.into(),
        Py::Int(i) => i.to_string(),
        Py::Float(f) => float_str(*f),
        Py::Str(x) => pyfmt::str_repr(x),
        Py::Bytes(b) => pyfmt::bytes_repr(b),
        Py::List(v) => format!("[{}]", v.iter().map(py_repr).collect::<Vec<_>>().join(", ")),
        Py::Tuple(v) => {
            if v.len() == 1 {
                format!("({},)", py_repr(&v[0]))
            } else {
                format!("({})", v.iter().map(py_repr).collect::<Vec<_>>().join(", "))
            }
        }
        Py::PyArray(c, v) => {
            if v.is_empty() {
                format!("array('{c}')")
            } else {
                format!("array('{c}', [{}])", v.iter().map(py_repr).collect::<Vec<_>>().join(", "))
            }
        }
        Py::Nd(d, v, src) => match src {
            Some(a) => numpy::array_repr(a),
            None => {
                let body = v.iter().map(py_repr).collect::<Vec<_>>().join(", ");
                if matches!(*d, "float64" | "int64" | "bool") { format!("array([{body}])") } else { format!("array([{body}], dtype={d})") }
            }
        },
        Py::Msg(m) => crate::format::to_repr(m),
        Py::Builtin(n) if is_type(n) => format!("<class '{n}'>"),
        Py::Builtin(n) => format!("<built-in function {n}>"),
        Py::Method(o, n) => format!("<built-in method {n} of {} object>", type_name(o)),
    }
}

pub fn py_str(v: &Py) -> String {
    match v {
        Py::Str(x) => x.to_string(),
        Py::Nd(_, v, src) => match src {
            Some(a) => numpy::array_str(a),
            None => format!("[{}]", v.iter().map(py_repr).collect::<Vec<_>>().join(" ")),
        },
        other => py_repr(other),
    }
}

// ------------------------------------------------------------- calls -------

fn arity(name: &str, args: &[Py], min: usize, max: usize) -> R<()> {
    if args.len() < min || args.len() > max {
        let expected = if min == max {
            format!("exactly {min} argument{}", if min == 1 { "" } else { "s" })
        } else if args.len() < min {
            format!("at least {min} argument{}", if min == 1 { "" } else { "s" })
        } else {
            format!("at most {max} argument{}", if max == 1 { "" } else { "s" })
        };
        return Err(type_err(format!("{name}() takes {expected} ({} given)", args.len())));
    }
    Ok(())
}

fn kw<'a>(kwargs: &'a [(String, Py)], name: &str) -> Option<&'a Py> {
    kwargs.iter().find(|(k, _)| k == name).map(|(_, v)| v)
}

fn check_kwargs(fname: &str, kwargs: &[(String, Py)], allowed: &[&str]) -> R<()> {
    if let Some((k, _)) = kwargs.iter().find(|(k, _)| !allowed.contains(&k.as_str())) {
        return Err(type_err(format!("{fname}() got an unexpected keyword argument '{k}'")));
    }
    Ok(())
}

fn as_int(v: &Py) -> R<i128> {
    match v {
        Py::Int(i) => Ok(*i),
        Py::Bool(b) => Ok(*b as i128),
        other => Err(type_err(format!("'{}' object cannot be interpreted as an integer", type_name(other)))),
    }
}

fn to_int(v: &Py) -> R<Py> {
    Ok(Py::Int(match v {
        Py::Int(i) => *i,
        Py::Bool(b) => *b as i128,
        Py::Float(f) => {
            if f.is_nan() {
                return Err(value_err("cannot convert float NaN to integer"));
            }
            if f.is_infinite() {
                return Err(PyErr::new("OverflowError", "cannot convert float infinity to integer"));
            }
            f.trunc() as i128
        }
        Py::Str(x) => {
            let t = x.trim();
            let clean = t.replace('_', "");
            if t.starts_with('_') || t.ends_with('_') || t.contains("__") || clean.is_empty() {
                return Err(value_err(format!("invalid literal for int() with base 10: {}", pyfmt::str_repr(x))));
            }
            clean.parse::<i128>().map_err(|_| value_err(format!("invalid literal for int() with base 10: {}", pyfmt::str_repr(x))))?
        }
        Py::Bytes(b) => {
            let t = String::from_utf8_lossy(b);
            t.trim().parse::<i128>().map_err(|_| value_err(format!("invalid literal for int() with base 10: {}", pyfmt::bytes_repr(b))))?
        }
        Py::Nd(_, v, _) if v.len() == 1 => return to_int(&v[0]),
        Py::Nd(..) => return Err(type_err("only length-1 arrays can be converted to Python scalars")),
        other => {
            return Err(type_err(format!(
                "int() argument must be a string, a bytes-like object or a real number, not '{}'",
                type_name(other)
            )));
        }
    }))
}

fn to_float(v: &Py) -> R<f64> {
    Ok(match v {
        Py::Int(i) => *i as f64,
        Py::Bool(b) => *b as u8 as f64,
        Py::Float(f) => *f,
        Py::Str(x) => {
            let t = x.trim().to_ascii_lowercase().replace('_', "");
            match t.trim_start_matches(['+', '-']) {
                "nan" => f64::NAN,
                "inf" | "infinity" => {
                    if t.starts_with('-') {
                        f64::NEG_INFINITY
                    } else {
                        f64::INFINITY
                    }
                }
                _ => t.parse::<f64>().map_err(|_| value_err(format!("could not convert string to float: {}", pyfmt::str_repr(x))))?,
            }
        }
        Py::Nd(_, v, _) if v.len() == 1 => return to_float(&v[0]),
        Py::Nd(..) => return Err(type_err("only length-1 arrays can be converted to Python scalars")),
        other => return Err(type_err(format!("float() argument must be a string or a real number, not '{}'", type_name(other)))),
    })
}

fn round_half_even(x: f64) -> f64 {
    let r = x.round();
    if (x - x.trunc()).abs() == 0.5 { 2.0 * (x / 2.0).round() } else { r }
}

fn minmax(name: &str, args: Vec<Py>, kwargs: &[(String, Py)], want: Ordering) -> R<Py> {
    check_kwargs(name, kwargs, &["default"])?;
    let items = match args.len() {
        0 => return Err(type_err(format!("{name} expected at least 1 argument, got 0"))),
        1 => iterate(&args[0])?,
        _ => args,
    };
    let mut best: Option<Py> = None;
    for it in items {
        best = Some(match best {
            None => it,
            Some(b) => {
                let op = if want == Ordering::Greater { Cmp::Gt } else { Cmp::Lt };
                if truthy(&compare(op, &it, &b)?)? { it } else { b }
            }
        });
    }
    match best {
        Some(b) => Ok(b),
        None => kw(kwargs, "default").cloned().ok_or_else(|| value_err(format!("{name}() iterable argument is empty"))),
    }
}

fn isinstance(v: &Py, t: &Py) -> R<bool> {
    match t {
        Py::Tuple(ts) => {
            for t in ts.iter() {
                if isinstance(v, t)? {
                    return Ok(true);
                }
            }
            Ok(false)
        }
        Py::Builtin(n) if is_type(n) => Ok(match *n {
            "int" => matches!(v, Py::Int(_) | Py::Bool(_)),
            "float" => matches!(v, Py::Float(_)),
            "str" => matches!(v, Py::Str(_)),
            "bool" => matches!(v, Py::Bool(_)),
            "list" => matches!(v, Py::List(_)),
            "tuple" => matches!(v, Py::Tuple(_)),
            "bytes" => matches!(v, Py::Bytes(_)),
            _ => false,
        }),
        _ => Err(type_err("isinstance() arg 2 must be a type, a tuple of types, or a union")),
    }
}

fn call(f: &Py, args: Vec<Py>, kwargs: Vec<(String, Py)>) -> R<Py> {
    match f {
        Py::Builtin(name) => call_builtin(name, args, &kwargs),
        Py::Method(obj, name) => call_method(obj, name, args, &kwargs),
        other => Err(type_err(format!("'{}' object is not callable", type_name(other)))),
    }
}

fn call_builtin(name: &str, args: Vec<Py>, kwargs: &[(String, Py)]) -> R<Py> {
    if !matches!(name, "min" | "max" | "sorted" | "sum" | "round" | "int" | "enumerate") {
        check_kwargs(name, kwargs, &[])?;
    }
    Ok(match name {
        "len" => {
            arity(name, &args, 1, 1)?;
            Py::Int(match &args[0] {
                Py::Str(x) => x.chars().count(),
                Py::Bytes(b) => b.len(),
                Py::List(v) | Py::Tuple(v) | Py::PyArray(_, v) | Py::Nd(_, v, _) => v.len(),
                other => return Err(type_err(format!("object of type '{}' has no len()", type_name(other)))),
            } as i128)
        }
        "abs" => {
            arity(name, &args, 1, 1)?;
            match &args[0] {
                Py::Nd(d, v, _) => {
                    let out = v.iter().map(|x| call_builtin("abs", vec![x.clone()], &[])).collect::<R<Vec<_>>>()?;
                    Py::Nd(d, Rc::new(out), None)
                }
                x => match num(x) {
                    Some(Num::I(i)) => Py::Int(i.abs()),
                    Some(Num::F(f)) => Py::Float(f.abs()),
                    None => return Err(type_err(format!("bad operand type for abs(): '{}'", type_name(x)))),
                },
            }
        }
        "min" => minmax(name, args, kwargs, Ordering::Less)?,
        "max" => minmax(name, args, kwargs, Ordering::Greater)?,
        "sum" => {
            check_kwargs(name, kwargs, &["start"])?;
            arity(name, &args, 1, 2)?;
            let mut acc = args.get(1).cloned().or_else(|| kw(kwargs, "start").cloned()).unwrap_or(Py::Int(0));
            if matches!(acc, Py::Str(_)) {
                return Err(type_err("sum() can't sum strings [use ''.join(seq) instead]"));
            }
            for it in iterate(&args[0])? {
                acc = binop("+", &acc, &it)?;
            }
            acc
        }
        "int" => {
            check_kwargs(name, kwargs, &["base"])?;
            arity(name, &args, 0, 2)?;
            let base = args.get(1).or_else(|| kw(kwargs, "base"));
            match (args.first(), base) {
                (None, _) => Py::Int(0),
                (Some(Py::Str(x)), Some(b)) => {
                    let b = as_int(b)?;
                    let t = x.trim().replace('_', "");
                    let (neg, t) = match t.strip_prefix('-') {
                        Some(r) => (true, r.to_string()),
                        None => (false, t.trim_start_matches('+').to_string()),
                    };
                    let lower = t.to_ascii_lowercase();
                    let (radix, digits) = match (b, lower.get(..2)) {
                        (0 | 16, Some("0x")) => (16, &t[2..]),
                        (0 | 8, Some("0o")) => (8, &t[2..]),
                        (0 | 2, Some("0b")) => (2, &t[2..]),
                        (0, _) => (10, &t[..]),
                        (r, _) => (r as u32, &t[..]),
                    };
                    let v = i128::from_str_radix(digits, radix)
                        .map_err(|_| value_err(format!("invalid literal for int() with base {b}: {}", pyfmt::str_repr(x))))?;
                    Py::Int(if neg { -v } else { v })
                }
                (Some(_), Some(_)) => return Err(type_err("int() can't convert non-string with explicit base")),
                (Some(x), None) => to_int(x)?,
            }
        }
        "float" => {
            arity(name, &args, 0, 1)?;
            Py::Float(match args.first() {
                None => 0.0,
                Some(x) => to_float(x)?,
            })
        }
        "str" => {
            arity(name, &args, 0, 1)?;
            match args.first() {
                None => s(""),
                Some(x) => s(&py_str(x)),
            }
        }
        "repr" => {
            arity(name, &args, 1, 1)?;
            s(&py_repr(&args[0]))
        }
        "bool" => {
            arity(name, &args, 0, 1)?;
            Py::Bool(match args.first() {
                None => false,
                Some(x) => truthy(x)?,
            })
        }
        "round" => {
            check_kwargs(name, kwargs, &["ndigits"])?;
            arity(name, &args, 1, 2)?;
            let nd = args.get(1).or_else(|| kw(kwargs, "ndigits")).filter(|v| !matches!(v, Py::None)).map(as_int).transpose()?;
            match (&args[0], nd) {
                (Py::Float(f), None) => {
                    let r = round_half_even(*f);
                    if f.is_nan() {
                        return Err(value_err("cannot convert float NaN to integer"));
                    }
                    if f.is_infinite() {
                        return Err(PyErr::new("OverflowError", "cannot convert float infinity to integer"));
                    }
                    Py::Int(r as i128)
                }
                (Py::Float(f), Some(n)) => {
                    if !f.is_finite() {
                        Py::Float(*f)
                    } else if n >= 0 {
                        Py::Float(format!("{:.*}", n.min(300) as usize, f).parse().unwrap_or(*f))
                    } else {
                        let p = 10f64.powi((-n) as i32);
                        Py::Float(round_half_even(f / p) * p)
                    }
                }
                (x, n) => match num(x) {
                    Some(Num::I(i)) => match n {
                        Some(n) if n < 0 => {
                            let p = 10i128.checked_pow((-n) as u32).ok_or_else(overflow)?;
                            let q = floor_div_i(i, p);
                            let r = i - q * p;
                            let q = if 2 * r > p || (2 * r == p && q % 2 != 0) { q + 1 } else { q };
                            Py::Int(q * p)
                        }
                        _ => Py::Int(i),
                    },
                    _ => return Err(type_err(format!("type {} doesn't define __round__ method", type_name(x)))),
                },
            }
        }
        "any" | "all" => {
            arity(name, &args, 1, 1)?;
            let items = iterate(&args[0])?;
            let mut r = name == "all";
            for it in items {
                if truthy(&it)? != (name == "all") {
                    r = !r;
                    break;
                }
            }
            Py::Bool(r)
        }
        "list" => {
            arity(name, &args, 0, 1)?;
            list(match args.first() {
                None => vec![],
                Some(x) => iterate(x)?,
            })
        }
        "tuple" => {
            arity(name, &args, 0, 1)?;
            tuple(match args.first() {
                None => vec![],
                Some(x) => iterate(x)?,
            })
        }
        "set" => {
            arity(name, &args, 0, 1)?;
            dedup(match args.first() {
                None => vec![],
                Some(x) => iterate(x)?,
            })?
        }
        "bytes" => {
            arity(name, &args, 0, 1)?;
            match args.first() {
                None => Py::Bytes(Rc::from(Vec::new())),
                Some(Py::Int(n)) => Py::Bytes(Rc::from(vec![0u8; (*n).max(0) as usize])),
                Some(Py::Bytes(b)) => Py::Bytes(b.clone()),
                Some(Py::Str(_)) => return Err(type_err("string argument without an encoding")),
                Some(x) => {
                    let mut out = Vec::new();
                    for it in iterate(x)? {
                        let v = as_int(&it)?;
                        if !(0..256).contains(&v) {
                            return Err(value_err("bytes must be in range(0, 256)"));
                        }
                        out.push(v as u8);
                    }
                    Py::Bytes(Rc::from(out))
                }
            }
        }
        "sorted" => {
            check_kwargs(name, kwargs, &["reverse"])?;
            arity(name, &args, 1, 1)?;
            let mut items = iterate(&args[0])?;
            let mut err = None;
            items.sort_by(|a, b| match order(Cmp::Lt, a, b) {
                Ok(o) => o.unwrap_or(Ordering::Equal),
                Err(e) => {
                    err.get_or_insert(e);
                    Ordering::Equal
                }
            });
            if let Some(e) = err {
                return Err(e);
            }
            if kw(kwargs, "reverse").map(truthy).transpose()?.unwrap_or(false) {
                items.reverse();
            }
            list(items)
        }
        "reversed" => {
            arity(name, &args, 1, 1)?;
            let mut items = iterate(&args[0])?;
            items.reverse();
            list(items)
        }
        "range" => {
            arity(name, &args, 1, 3)?;
            let v: Vec<i128> = args.iter().map(as_int).collect::<R<_>>()?;
            let (a, b, st) = match v.len() {
                1 => (0, v[0], 1),
                2 => (v[0], v[1], 1),
                _ => (v[0], v[1], v[2]),
            };
            if st == 0 {
                return Err(value_err("range() arg 3 must not be zero"));
            }
            let mut out = Vec::new();
            let mut i = a;
            while (st > 0 && i < b) || (st < 0 && i > b) {
                if out.len() > 10_000_000 {
                    return Err(PyErr::new("MemoryError", ""));
                }
                out.push(Py::Int(i));
                i += st;
            }
            list(out)
        }
        "enumerate" => {
            check_kwargs(name, kwargs, &["start"])?;
            arity(name, &args, 1, 2)?;
            let start = args.get(1).or_else(|| kw(kwargs, "start")).map(as_int).transpose()?.unwrap_or(0);
            list(iterate(&args[0])?.into_iter().enumerate().map(|(i, x)| tuple(vec![Py::Int(start + i as i128), x])).collect())
        }
        "zip" => {
            let seqs: Vec<Vec<Py>> = args.iter().map(iterate).collect::<R<_>>()?;
            let n = seqs.iter().map(|s| s.len()).min().unwrap_or(0);
            list((0..n).map(|i| tuple(seqs.iter().map(|s| s[i].clone()).collect())).collect())
        }
        "ord" => {
            arity(name, &args, 1, 1)?;
            match &args[0] {
                Py::Str(x) if x.chars().count() == 1 => Py::Int(x.chars().next().unwrap() as i128),
                Py::Bytes(b) if b.len() == 1 => Py::Int(b[0] as i128),
                Py::Str(x) => {
                    return Err(type_err(format!("ord() expected a character, but string of length {} found", x.chars().count())));
                }
                other => return Err(type_err(format!("ord() expected string of length 1, but {} found", type_name(other)))),
            }
        }
        "chr" => {
            arity(name, &args, 1, 1)?;
            let i = as_int(&args[0])?;
            let c = u32::try_from(i).ok().and_then(char::from_u32).ok_or_else(|| value_err("chr() arg not in range(0x110000)"))?;
            s(&c.to_string())
        }
        "hex" | "oct" | "bin" => {
            arity(name, &args, 1, 1)?;
            let i = as_int(&args[0])?;
            let (sign, a) = if i < 0 { ("-", i.unsigned_abs()) } else { ("", i as u128) };
            s(&match name {
                "hex" => format!("{sign}0x{a:x}"),
                "oct" => format!("{sign}0o{a:o}"),
                _ => format!("{sign}0b{a:b}"),
            })
        }
        "isinstance" => {
            arity(name, &args, 2, 2)?;
            Py::Bool(isinstance(&args[0], &args[1])?)
        }
        "divmod" => {
            arity(name, &args, 2, 2)?;
            tuple(vec![binop("//", &args[0], &args[1])?, binop("%", &args[0], &args[1])?])
        }
        "pow" => {
            arity(name, &args, 2, 3)?;
            let r = binop("**", &args[0], &args[1])?;
            match args.get(2) {
                Some(m) => binop("%", &r, m)?,
                None => r,
            }
        }
        "getattr" => {
            arity(name, &args, 2, 3)?;
            let Py::Str(n) = &args[1] else {
                return Err(type_err(format!("attribute name must be string, not '{}'", type_name(&args[1]))));
            };
            match (getattr(&args[0], n), args.get(2)) {
                (Ok(v), _) => v,
                (Err(e), Some(d)) if e.kind == "AttributeError" => d.clone(),
                (Err(e), _) => return Err(e),
            }
        }
        "hasattr" => {
            arity(name, &args, 2, 2)?;
            let Py::Str(n) = &args[1] else {
                return Err(type_err(format!("attribute name must be string, not '{}'", type_name(&args[1]))));
            };
            Py::Bool(getattr(&args[0], n).is_ok())
        }
        "type" => {
            arity(name, &args, 1, 1)?;
            match &args[0] {
                Py::Int(_) => Py::Builtin("int"),
                Py::Float(_) => Py::Builtin("float"),
                Py::Str(_) => Py::Builtin("str"),
                Py::Bool(_) => Py::Builtin("bool"),
                Py::List(_) => Py::Builtin("list"),
                Py::Tuple(_) => Py::Builtin("tuple"),
                Py::Bytes(_) => Py::Builtin("bytes"),
                other => return Err(type_err(format!("type() of '{}' is not supported in filter expressions", type_name(other)))),
            }
        }
        _ => return Err(PyErr::new("NameError", format!("name '{name}' is not defined"))),
    })
}

fn str_arg<'a>(m: &str, args: &'a [Py], i: usize) -> R<Option<&'a str>> {
    match args.get(i) {
        None | Some(Py::None) => Ok(None),
        Some(Py::Str(x)) => Ok(Some(x)),
        Some(other) => Err(type_err(format!("{m} arg must be None or str, not {}", type_name(other)))),
    }
}

fn need_str<'a>(m: &str, args: &'a [Py], i: usize) -> R<&'a str> {
    match args.get(i) {
        Some(Py::Str(x)) => Ok(x),
        Some(other) => Err(type_err(format!("must be str, not {}", type_name(other)))),
        None => Err(type_err(format!("{m}() takes at least {} argument ({} given)", i + 1, args.len()))),
    }
}

/// Python's `str.split()` without a separator.
fn split_ws(x: &str, maxsplit: i128, from_right: bool) -> Vec<Py> {
    let words: Vec<&str> = x.split_whitespace().collect();
    if maxsplit < 0 || (maxsplit as usize) >= words.len().saturating_sub(1) {
        return words.into_iter().map(s).collect();
    }
    let m = maxsplit as usize;
    if from_right {
        // keep the left remainder unsplit
        let mut parts: Vec<Py> = Vec::new();
        let mut rest = x.trim_end();
        for _ in 0..m {
            let idx = rest.rfind(char::is_whitespace).unwrap();
            parts.push(s(&rest[idx + 1..]));
            rest = rest[..idx].trim_end();
        }
        parts.push(s(rest.trim_start()));
        parts.reverse();
        parts
    } else {
        let mut parts: Vec<Py> = Vec::new();
        let mut rest = x.trim_start();
        for _ in 0..m {
            let idx = rest.find(char::is_whitespace).unwrap();
            parts.push(s(&rest[..idx]));
            rest = rest[idx..].trim_start();
        }
        parts.push(s(rest));
        parts
    }
}

fn affix_match(hay: &Py, arg: &Py, start: bool, mname: &str) -> R<bool> {
    let one = |p: &Py| -> R<bool> {
        match (hay, p) {
            (Py::Str(h), Py::Str(p)) => Ok(if start { h.starts_with(&**p) } else { h.ends_with(&**p) }),
            (Py::Bytes(h), Py::Bytes(p)) => Ok(if start { h.starts_with(p) } else { h.ends_with(p) }),
            (Py::Str(_), other) => Err(type_err(format!(
                "{mname} first arg must be str or a tuple of str, not {}",
                type_name(other)
            ))),
            (_, other) => Err(type_err(format!(
                "{mname} first arg must be bytes or a tuple of bytes, not {}",
                type_name(other)
            ))),
        }
    };
    match arg {
        Py::Tuple(v) => {
            for p in v.iter() {
                if one(p)? {
                    return Ok(true);
                }
            }
            Ok(false)
        }
        p => one(p),
    }
}

fn call_method(obj: &Py, name: &str, args: Vec<Py>, kwargs: &[(String, Py)]) -> R<Py> {
    if !matches!(name, "split" | "rsplit" | "encode" | "decode") {
        check_kwargs(name, kwargs, &[])?;
    }
    let a = &args;
    match obj {
        Py::Str(x) => {
            let x: &str = x;
            Ok(match name {
                "startswith" | "endswith" => {
                    arity(name, a, 1, 1)?;
                    Py::Bool(affix_match(obj, &a[0], name == "startswith", name)?)
                }
                "lower" => s(&x.to_lowercase()),
                "upper" => s(&x.to_uppercase()),
                "casefold" => s(&x.to_lowercase()),
                "swapcase" => s(&x.chars().map(|c| if c.is_uppercase() { c.to_lowercase().collect::<String>() } else { c.to_uppercase().collect() }).collect::<String>()),
                "strip" | "lstrip" | "rstrip" => {
                    arity(name, a, 0, 1)?;
                    let chars = str_arg(name, a, 0)?;
                    let pred = |c: char| match chars {
                        Some(cs) => cs.contains(c),
                        None => c.is_whitespace(),
                    };
                    s(match name {
                        "strip" => x.trim_matches(pred),
                        "lstrip" => x.trim_start_matches(pred),
                        _ => x.trim_end_matches(pred),
                    })
                }
                "find" | "rfind" | "index" | "rindex" | "count" => {
                    arity(name, a, 1, 3)?;
                    let sub = need_str(name, a, 0)?;
                    let chars: Vec<char> = x.chars().collect();
                    let pos = slice_positions(
                        chars.len(),
                        a.get(1).map(as_int).transpose()?,
                        a.get(2).map(as_int).transpose()?,
                        None,
                    )?;
                    let (lo, hi) = match (pos.first(), pos.last()) {
                        (Some(l), Some(h)) => (*l, *h + 1),
                        _ => {
                            let l = a.get(1).map(as_int).transpose()?.unwrap_or(0).clamp(0, chars.len() as i128) as usize;
                            (l, l)
                        }
                    };
                    let hay: String = chars[lo..hi].iter().collect();
                    let to_chars = |byte_idx: usize| hay[..byte_idx].chars().count() + lo;
                    match name {
                        "count" => {
                            if sub.is_empty() {
                                Py::Int(hay.chars().count() as i128 + 1)
                            } else {
                                Py::Int(hay.matches(sub).count() as i128)
                            }
                        }
                        _ => {
                            let found = if name.starts_with('r') { hay.rfind(sub) } else { hay.find(sub) };
                            match found {
                                Some(b) => Py::Int(to_chars(b) as i128),
                                None if name.contains("index") => return Err(value_err("substring not found")),
                                None => Py::Int(-1),
                            }
                        }
                    }
                }
                "split" | "rsplit" => {
                    check_kwargs(name, kwargs, &["sep", "maxsplit"])?;
                    arity(name, a, 0, 2)?;
                    let sep = match a.first().or_else(|| kw(kwargs, "sep")) {
                        None | Some(Py::None) => None,
                        Some(Py::Str(x)) => Some(x.to_string()),
                        Some(other) => return Err(type_err(format!("must be str or None, not {}", type_name(other)))),
                    };
                    let maxsplit = a.get(1).or_else(|| kw(kwargs, "maxsplit")).map(as_int).transpose()?.unwrap_or(-1);
                    match sep {
                        None => list(split_ws(x, maxsplit, name == "rsplit")),
                        Some(sep) if sep.is_empty() => return Err(value_err("empty separator")),
                        Some(sep) => {
                            let parts: Vec<Py> = if maxsplit < 0 {
                                x.split(&*sep).map(s).collect()
                            } else if name == "rsplit" {
                                let mut v: Vec<Py> = x.rsplitn(maxsplit as usize + 1, &*sep).map(s).collect();
                                v.reverse();
                                v
                            } else {
                                x.splitn(maxsplit as usize + 1, &*sep).map(s).collect()
                            };
                            list(parts)
                        }
                    }
                }
                "splitlines" => list(x.lines().map(s).collect()),
                "replace" => {
                    arity(name, a, 2, 3)?;
                    let old = need_str(name, a, 0)?;
                    let new = need_str(name, a, 1)?;
                    let count = a.get(2).map(as_int).transpose()?.unwrap_or(-1);
                    if count < 0 { s(&x.replace(old, new)) } else { s(&x.replacen(old, new, count as usize)) }
                }
                "isdigit" | "isdecimal" | "isnumeric" => Py::Bool(!x.is_empty() && x.chars().all(|c| c.is_numeric())),
                "isalpha" => Py::Bool(!x.is_empty() && x.chars().all(char::is_alphabetic)),
                "isalnum" => Py::Bool(!x.is_empty() && x.chars().all(char::is_alphanumeric)),
                "isspace" => Py::Bool(!x.is_empty() && x.chars().all(char::is_whitespace)),
                "isascii" => Py::Bool(x.is_ascii()),
                "isidentifier" => Py::Bool(
                    x.chars().next().is_some_and(|c| c.is_alphabetic() || c == '_') && x.chars().all(|c| c.is_alphanumeric() || c == '_'),
                ),
                "isupper" => Py::Bool(x.chars().any(char::is_uppercase) && !x.chars().any(char::is_lowercase)),
                "islower" => Py::Bool(x.chars().any(char::is_lowercase) && !x.chars().any(char::is_uppercase)),
                "istitle" => Py::Bool(call_method(obj, "title", vec![], &[]).map(|t| eq(&t, obj))? && x.chars().any(char::is_alphabetic)),
                "title" | "capitalize" => {
                    let mut out = String::new();
                    let mut prev_alpha = false;
                    for (i, c) in x.chars().enumerate() {
                        let up = if name == "title" { !prev_alpha } else { i == 0 };
                        if up {
                            out.extend(c.to_uppercase());
                        } else {
                            out.extend(c.to_lowercase());
                        }
                        prev_alpha = c.is_alphabetic();
                    }
                    s(&out)
                }
                "join" => {
                    arity(name, a, 1, 1)?;
                    let mut parts = Vec::new();
                    for (i, it) in iterate(&a[0])?.into_iter().enumerate() {
                        match it {
                            Py::Str(p) => parts.push(p.to_string()),
                            other => {
                                return Err(type_err(format!("sequence item {i}: expected str instance, {} found", type_name(&other))));
                            }
                        }
                    }
                    s(&parts.join(x))
                }
                "zfill" => {
                    arity(name, a, 1, 1)?;
                    let w = as_int(&a[0])?.max(0) as usize;
                    let n = x.chars().count();
                    if n >= w {
                        s(x)
                    } else {
                        let (sign, rest) = if x.starts_with(['+', '-']) { x.split_at(1) } else { ("", x) };
                        s(&format!("{sign}{}{rest}", "0".repeat(w - n)))
                    }
                }
                "center" | "ljust" | "rjust" => {
                    arity(name, a, 1, 2)?;
                    let w = as_int(&a[0])?.max(0) as usize;
                    let fill = match a.get(1) {
                        Some(Py::Str(f)) if f.chars().count() == 1 => f.chars().next().unwrap(),
                        Some(_) => return Err(type_err("The fill character must be exactly one character long")),
                        None => ' ',
                    };
                    let n = x.chars().count();
                    let pad = w.saturating_sub(n);
                    let f = |k: usize| fill.to_string().repeat(k);
                    s(&match name {
                        "ljust" => format!("{x}{}", f(pad)),
                        "rjust" => format!("{}{x}", f(pad)),
                        _ => {
                            let left = pad / 2 + (pad & w & 1);
                            format!("{}{x}{}", f(left), f(pad - left))
                        }
                    })
                }
                "partition" | "rpartition" => {
                    arity(name, a, 1, 1)?;
                    let sep = need_str(name, a, 0)?;
                    if sep.is_empty() {
                        return Err(value_err("empty separator"));
                    }
                    let found = if name == "partition" { x.find(sep) } else { x.rfind(sep) };
                    match found {
                        Some(i) => tuple(vec![s(&x[..i]), s(sep), s(&x[i + sep.len()..])]),
                        None if name == "partition" => tuple(vec![s(x), s(""), s("")]),
                        None => tuple(vec![s(""), s(""), s(x)]),
                    }
                }
                "removeprefix" => s(x.strip_prefix(need_str(name, a, 0)?).unwrap_or(x)),
                "removesuffix" => s(x.strip_suffix(need_str(name, a, 0)?).unwrap_or(x)),
                "encode" => Py::Bytes(Rc::from(x.as_bytes().to_vec())),
                "format" => {
                    // positional `{}` / `{0}` only
                    let mut out = String::new();
                    let mut auto = 0usize;
                    let mut rest = x;
                    while let Some(i) = rest.find(['{', '}']) {
                        out.push_str(&rest[..i]);
                        let r = &rest[i..];
                        if r.starts_with("{{") || r.starts_with("}}") {
                            out.push_str(&r[..1]);
                            rest = &r[2..];
                            continue;
                        }
                        let Some(end) = r.find('}') else { return Err(value_err("Single '{' encountered in format string")) };
                        let field = &r[1..end];
                        let idx = if field.is_empty() {
                            auto += 1;
                            auto - 1
                        } else {
                            field.parse::<usize>().map_err(|_| PyErr::new("KeyError", pyfmt::str_repr(field)))?
                        };
                        let v = a.get(idx).ok_or_else(|| PyErr::new("IndexError", format!("Replacement index {idx} out of range for positional args tuple")))?;
                        out.push_str(&py_str(v));
                        rest = &r[end + 1..];
                    }
                    out.push_str(rest);
                    s(&out)
                }
                _ => return Err(getattr(obj, name).err().unwrap_or_else(|| PyErr::new("AttributeError", name.to_string()))),
            })
        }
        Py::Bytes(b) => Ok(match name {
            "decode" => s(&String::from_utf8(b.to_vec()).map_err(|e| {
                PyErr::new("UnicodeDecodeError", format!("'utf-8' codec can't decode byte 0x{:02x} in position {}: invalid start byte", b[e.utf8_error().valid_up_to()], e.utf8_error().valid_up_to()))
            })?),
            "hex" => s(&b.iter().map(|x| format!("{x:02x}")).collect::<String>()),
            "startswith" | "endswith" => {
                arity(name, a, 1, 1)?;
                Py::Bool(affix_match(obj, &a[0], name == "startswith", name)?)
            }
            "count" => {
                arity(name, a, 1, 1)?;
                match &a[0] {
                    Py::Int(i) => Py::Int(b.iter().filter(|x| **x as i128 == *i).count() as i128),
                    Py::Bytes(n) if !n.is_empty() => {
                        let mut c = 0;
                        let mut i = 0;
                        while i + n.len() <= b.len() {
                            if &b[i..i + n.len()] == &n[..] {
                                c += 1;
                                i += n.len();
                            } else {
                                i += 1;
                            }
                        }
                        Py::Int(c)
                    }
                    Py::Bytes(_) => Py::Int(b.len() as i128 + 1),
                    other => return Err(type_err(format!("argument should be integer or bytes-like object, not '{}'", type_name(other)))),
                }
            }
            "find" | "index" => {
                arity(name, a, 1, 1)?;
                let pos = match &a[0] {
                    Py::Int(i) => b.iter().position(|x| *x as i128 == *i),
                    Py::Bytes(n) => (0..=b.len().saturating_sub(n.len())).find(|&i| b.get(i..i + n.len()) == Some(&n[..])),
                    other => return Err(type_err(format!("argument should be integer or bytes-like object, not '{}'", type_name(other)))),
                };
                match pos {
                    Some(p) => Py::Int(p as i128),
                    None if name == "index" => return Err(value_err("subsection not found")),
                    None => Py::Int(-1),
                }
            }
            "lower" => Py::Bytes(Rc::from(b.to_ascii_lowercase())),
            "upper" => Py::Bytes(Rc::from(b.to_ascii_uppercase())),
            "strip" => {
                let t: &[u8] = b;
                let start = t.iter().position(|c| !c.is_ascii_whitespace()).unwrap_or(t.len());
                let end = t.iter().rposition(|c| !c.is_ascii_whitespace()).map(|e| e + 1).unwrap_or(start);
                Py::Bytes(Rc::from(t[start..end.max(start)].to_vec()))
            }
            _ => return Err(PyErr::new("AttributeError", format!("'bytes' object has no attribute '{name}'"))),
        }),
        Py::List(v) | Py::Tuple(v) | Py::PyArray(_, v) => Ok(match name {
            "count" => {
                arity(name, a, 1, 1)?;
                Py::Int(v.iter().filter(|x| eq(x, &a[0])).count() as i128)
            }
            "index" => {
                arity(name, a, 1, 1)?;
                match v.iter().position(|x| eq(x, &a[0])) {
                    Some(p) => Py::Int(p as i128),
                    None => {
                        return Err(value_err(match obj {
                            Py::List(_) => format!("{} is not in list", py_repr(&a[0])),
                            Py::Tuple(_) => "tuple.index(x): x not in tuple".into(),
                            _ => "array.index(x): x not in array".into(),
                        }));
                    }
                }
            }
            "tolist" => list((**v).clone()),
            "tobytes" => {
                let Py::PyArray(code, _) = obj else { unreachable!() };
                let mut out = Vec::new();
                for x in v.iter() {
                    match (code, x) {
                        ('f', Py::Float(f)) => out.extend((*f as f32).to_le_bytes()),
                        ('d', Py::Float(f)) => out.extend(f.to_le_bytes()),
                        (c, Py::Int(i)) => out.extend(&i.to_le_bytes()[..typecode_size(*c) as usize]),
                        _ => {}
                    }
                }
                Py::Bytes(Rc::from(out))
            }
            _ => return Err(PyErr::new("AttributeError", format!("'{}' object has no attribute '{name}'", type_name(obj)))),
        }),
        Py::Nd(d, v, _) => {
            let empty_err = |op: &str| value_err(format!("zero-size array to reduction operation {op} which has no identity"));
            Ok(match name {
                "any" => Py::Bool(v.iter().map(truthy).collect::<R<Vec<_>>>()?.into_iter().any(|x| x)),
                "all" => Py::Bool(v.iter().map(truthy).collect::<R<Vec<_>>>()?.into_iter().all(|x| x)),
                "sum" | "prod" => {
                    let mut acc = if *d == "bool" || !d.starts_with("float") { Py::Int((name == "prod") as i128) } else { Py::Float((name == "prod") as u8 as f64) };
                    for x in v.iter() {
                        acc = binop(if name == "sum" { "+" } else { "*" }, &acc, x)?;
                    }
                    acc
                }
                "mean" => {
                    if v.is_empty() {
                        Py::Float(f64::NAN)
                    } else {
                        let mut acc = 0.0;
                        for x in v.iter() {
                            acc += to_float(x)?;
                        }
                        Py::Float(acc / v.len() as f64)
                    }
                }
                "std" => {
                    let n = v.len() as f64;
                    let xs: Vec<f64> = v.iter().map(to_float).collect::<R<_>>()?;
                    let mean = xs.iter().sum::<f64>() / n;
                    Py::Float((xs.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n).sqrt())
                }
                "min" | "max" => {
                    if v.is_empty() {
                        return Err(empty_err(if name == "min" { "minimum" } else { "maximum" }));
                    }
                    if v.iter().any(|x| matches!(x, Py::Float(f) if f.is_nan())) {
                        return Ok(Py::Float(f64::NAN));
                    }
                    minmax(name, vec![list((**v).clone())], &[], if name == "max" { Ordering::Greater } else { Ordering::Less })?
                }
                "argmax" | "argmin" => {
                    if v.is_empty() {
                        return Err(value_err(format!("attempt to get {name} of an empty sequence")));
                    }
                    let mut best = 0;
                    for i in 1..v.len() {
                        let op = if name == "argmax" { Cmp::Gt } else { Cmp::Lt };
                        if truthy(&compare(op, &v[i], &v[best])?)? {
                            best = i;
                        }
                    }
                    Py::Int(best as i128)
                }
                "tolist" => list((**v).clone()),
                "copy" => obj.clone(),
                "item" => {
                    if v.len() != 1 {
                        return Err(value_err("can only convert an array of size 1 to a Python scalar"));
                    }
                    v[0].clone()
                }
                _ => return Err(PyErr::new("AttributeError", format!("'numpy.ndarray' object has no attribute '{name}'"))),
            })
        }
        Py::Int(i) if name == "bit_length" => Ok(Py::Int(128 - i.unsigned_abs().leading_zeros() as i128)),
        Py::Float(f) if name == "is_integer" => Ok(Py::Bool(f.is_finite() && f.fract() == 0.0)),
        other => Err(PyErr::new("AttributeError", format!("'{}' object has no attribute '{name}'", type_name(other)))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev(src: &str) -> String {
        match eval(src, Py::None) {
            Ok(v) => py_repr(&v),
            Err(e) => format!("!{e}"),
        }
    }

    #[test]
    fn literals_and_arith() {
        assert_eq!(ev("1 + 2 * 3"), "7");
        assert_eq!(ev("(1 + 2) * 3"), "9");
        assert_eq!(ev("2 ** 3 ** 2"), "512");
        assert_eq!(ev("-2 ** 2"), "-4");
        assert_eq!(ev("7 // 2, -7 // 2, 7 % -3, -7 % 3"), "(3, -4, -2, 2)");
        assert_eq!(ev("7 / 2"), "3.5");
        assert_eq!(ev("1 / 0"), "!ZeroDivisionError: division by zero");
        assert_eq!(ev("0x1F + 0o17 + 0b11 + 1_000"), "1049");
        assert_eq!(ev("1e3, .5, 5., 1.5e-3"), "(1000.0, 0.5, 5.0, 0.0015)");
        assert_eq!(ev("'a' 'b' + \"c\""), "'abc'");
        assert_eq!(ev(r"'\x41\n\té'"), r"'A\n\té'");
        assert_eq!(ev(r"r'\n'"), r"'\\n'");
        assert_eq!(ev("b'ab' + b'\\x00'"), r"b'ab\x00'");
        assert_eq!(ev("[1, 2] + [3], (1,), ()"), "([1, 2, 3], (1,), ())");
        assert_eq!(ev("'ab' * 2, [0] * 3"), "('abab', [0, 0, 0])");
        assert_eq!(ev("True + True, 3 & 5, 3 | 4, 1 << 4, ~0"), "(2, 1, 7, 16, -1)");
        assert_eq!(ev("'%s=%d %.2f' % ('x', 3, 1.005)"), "'x=3 1.00'");
        assert_eq!(ev("0.1 + 0.2"), "0.30000000000000004");
        assert_eq!(ev("'a' + 1"), "!TypeError: can only concatenate str (not \"int\") to str");
    }

    #[test]
    fn logic_and_compare() {
        assert_eq!(ev("1 < 2 < 3, 1 < 3 < 2, 3 > 2 == 2"), "(True, False, True)");
        assert_eq!(ev("0 or 'x', 1 and 0, None or [] or 5, not 0"), "('x', 0, 5, True)");
        assert_eq!(ev("1 == 1.0, 'a' == 1, None is None, None is not None"), "(True, False, True, False)");
        assert_eq!(ev("'b' in 'abc', 2 in [1, 2], 3 not in (1, 2), 1 in {1, 2}"), "(True, True, True, True)");
        assert_eq!(ev("'a' < 'b', [1, 2] < [1, 3], (1, 2) == (1, 2)"), "(True, True, True)");
        assert_eq!(ev("1 < 'a'"), "!TypeError: '<' not supported between instances of 'int' and 'str'");
        assert_eq!(ev("1 if 0 else 2"), "2");
        assert_eq!(ev("float('nan') == float('nan')"), "False");
        assert_eq!(ev("x"), "!NameError: name 'x' is not defined");
        assert_eq!(ev("1 in 'a'"), "!TypeError: 'in <string>' requires string as left operand, not int");
    }

    #[test]
    fn builtins_and_methods() {
        assert_eq!(ev("len('héllo'), abs(-3), min(3, 1, 2), max([1, 5, 2]), sum([1, 2, 3])"), "(5, 3, 1, 5, 6)");
        assert_eq!(ev("int('12'), int(3.9), int(-3.9), float('1.5'), str(1.0), bool([])"), "(12, 3, -3, 1.5, '1.0', False)");
        assert_eq!(ev("round(2.5), round(3.5), round(1.2345, 2), round(1234, -2)"), "(2, 4, 1.23, 1200)");
        assert_eq!(ev("any([0, 1]), all([1, 0]), all([])"), "(True, False, True)");
        assert_eq!(ev("sorted([3, 1, 2]), list('ab'), list(range(3))"), "([1, 2, 3], ['a', 'b'], [0, 1, 2])");
        assert_eq!(ev("'Hello'.lower(), 'hi'.upper(), '  x '.strip(), 'a,b'.split(','), 'a b  c'.split()"), "('hello', 'HI', 'x', ['a', 'b'], ['a', 'b', 'c'])");
        assert_eq!(ev("'map'.startswith('ma'), 'x.png'.endswith(('.jpg', '.png')), 'abcabc'.find('c'), 'abc'.count('b')"), "(True, True, 2, 1)");
        assert_eq!(ev("'aaa'.replace('a', 'b', 2), '-'.join(['a', 'b']), '12'.isdigit(), 'a1 b'.split(maxsplit=1)"), "('bba', 'a-b', True, ['a1', 'b'])");
        assert_eq!(ev("[x * 2 for x in range(4) if x % 2]"), "[2, 6]");
        assert_eq!(ev("any(x > 2 for x in [1, 3])"), "True");
        assert_eq!(ev("sum(a * b for a, b in zip([1, 2], [3, 4]))"), "11");
        assert_eq!(ev("'abcdef'[1:4], 'abcdef'[::-1], [1, 2, 3][-1], 'abc'[-2:]"), "('bcd', 'fedcba', 3, 'bc')");
        assert_eq!(ev("[1][5]"), "!IndexError: list index out of range");
        assert_eq!(ev("isinstance(1, int), isinstance('a', (int, str)), ord('a'), chr(98), hex(255)"), "(True, True, 97, 'b', '0xff')");
        assert_eq!(ev("'{}-{}'.format(1, 'a')"), "'1-a'");
        assert_eq!(ev("len(5)"), "!TypeError: object of type 'int' has no len()");
    }

    #[test]
    fn syntax_errors_are_lazy() {
        let f = Filter::new("m.data ==");
        assert_eq!(f.matches_py(Py::None).unwrap_err().kind, "SyntaxError");
        assert_eq!(Filter::new("(1").matches_py(Py::None).unwrap_err().kind, "SyntaxError");
        assert_eq!(Filter::new("1 +* 2").matches_py(Py::None).unwrap_err().kind, "SyntaxError");
    }

    #[test]
    fn numpy_and_array_semantics() {
        let nd = Py::Nd("float64", Rc::new(vec![Py::Float(0.0), Py::Float(2.0), Py::Float(3.0)]), None);
        let r = |src: &str| match eval(src, nd.clone()) {
            Ok(v) => py_repr(&v),
            Err(e) => format!("!{e}"),
        };
        assert_eq!(r("(m > 1).any(), (m > 1).all(), m.sum(), m.max(), len(m), m[1], m[-1]"), "(True, False, 5.0, 3.0, 3, 2.0, 3.0)");
        assert_eq!(r("2.0 in m, 5 in m"), "(True, False)");
        assert_eq!(r("m > 1").as_str(), "array([False, True, True])");
        assert!(r("bool(m > 1)").starts_with("!ValueError: The truth value of an array"));
        assert_eq!(r("list(m[m > 1])"), "[2.0, 3.0]");
        let arr = Py::PyArray('B', Rc::new(vec![Py::Int(1), Py::Int(2)]));
        let r = |src: &str| py_repr(&eval(src, arr.clone()).unwrap());
        assert_eq!(r("m == [1, 2], m.tolist() == [1, 2], len(m), m[0] + 1, 2 in m"), "(False, True, 2, 2, True)");
        assert_eq!(r("m"), "array('B', [1, 2])");
    }

    #[test]
    fn messages() {
        use crate::idl::{Field, Schema};
        use std::sync::Arc;
        let header_schema = Arc::new(Schema {
            full_name: "std_msgs/msg/Header".into(),
            pkg: "std_msgs".into(),
            name: "Header".into(),
            fields: vec![Field { name: "frame_id".into(), ty: FieldType::Prim(Primitive::String(None)), array: ArrayKind::Single, default: None }],
            constants: vec![],
            empty: false,
        });
        let schema = Arc::new(Schema {
            full_name: "test_msgs/msg/T".into(),
            pkg: "test_msgs".into(),
            name: "T".into(),
            fields: vec![
                Field { name: "header".into(), ty: FieldType::Msg(header_schema.clone()), array: ArrayKind::Single, default: None },
                Field { name: "data".into(), ty: FieldType::Prim(Primitive::Float32), array: ArrayKind::Unbounded, default: None },
                Field { name: "k".into(), ty: FieldType::Prim(Primitive::Float64), array: ArrayKind::Fixed(2), default: None },
                Field { name: "names".into(), ty: FieldType::Prim(Primitive::String(None)), array: ArrayKind::Unbounded, default: None },
                Field { name: "b".into(), ty: FieldType::Prim(Primitive::Byte), array: ArrayKind::Single, default: None },
                Field { name: "c".into(), ty: FieldType::Prim(Primitive::Char), array: ArrayKind::Single, default: None },
            ],
            constants: vec![crate::idl::ConstantDef { name: "MAX".into(), ty: Primitive::Int32, value: "10".into() }],
            empty: false,
        });
        let msg = Value::Struct(Struct {
            schema,
            fields: vec![
                Value::Struct(Struct { schema: header_schema, fields: vec![Value::String("map".into())] }),
                Value::Array(Array::F32(vec![0.5, 1.5])),
                Value::Array(Array::F64(vec![1.0, 2.0])),
                Value::Array(Array::String(vec!["a".into(), "b".into()])),
                Value::Byte(7),
                Value::Char(65),
            ],
        });
        let t = |src: &str| Filter::new(src).matches(&msg, None);
        assert_eq!(t("m.header.frame_id == 'map'"), Ok(true));
        assert_eq!(t("m.header.frame_id.startswith('ma') and len(m.data) == 2"), Ok(true));
        assert_eq!(t("m.data[1] > 1"), Ok(true));
        assert_eq!(t("m.data == [0.5, 1.5]"), Ok(false)); // array.array != list
        assert_eq!(t("list(m.data) == [0.5, 1.5]"), Ok(true));
        assert_eq!(t("m.k[0] == 1 and (m.k == [1, 2]).all()"), Ok(true));
        assert_eq!(t("'b' in m.names"), Ok(true));
        assert_eq!(t("m.b == b'\\x07' and m.c == 65 and m.MAX == 10"), Ok(true));
        assert_eq!(t("m.k").unwrap_err().kind, "ValueError");
        assert_eq!(t("m.nope").unwrap_err().to_string(), "AttributeError: 'T' object has no attribute 'nope'");
        assert_eq!(t("m"), Ok(true));
        assert_eq!(py_str(&from_value(&msg, None)).starts_with("test_msgs.msg.T(header=std_msgs.msg.Header(frame_id='map')"), true);
    }
}
