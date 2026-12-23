//! `PythonExpression` / `$(eval ...)` without starting Python: a small
//! evaluator for the expression subset launch files use (literals, boolean
//! logic, comparisons, arithmetic, conditionals, `math`, common builtins and
//! str methods). Anything else is handed to the embedded interpreter.

use crate::context::LaunchContext;
use crate::val::Val;
use crate::Result;

#[derive(Clone, Debug, PartialEq)]
enum Tok {
    Num(String),
    Str(String),
    Name(String),
    Op(String),
    End,
}

/// Evaluation failure: a Python exception, or "this needs real Python".
enum Err {
    /// Its type and message; real Python then runs the expression and reports it.
    #[allow(dead_code)]
    Py(&'static str, String),
    Unsupported,
}

type R<T> = std::result::Result<T, Err>;

fn lex(s: &str) -> R<Vec<Tok>> {
    let c: Vec<char> = s.chars().collect();
    let mut i = 0;
    let mut out = vec![];
    while i < c.len() {
        let ch = c[i];
        if ch.is_whitespace() {
            i += 1;
            continue;
        }
        if ch.is_ascii_digit() || (ch == '.' && c.get(i + 1).is_some_and(|d| d.is_ascii_digit())) {
            let st = i;
            while i < c.len() && (c[i].is_ascii_alphanumeric() || c[i] == '.' || c[i] == '_' || ((c[i] == '+' || c[i] == '-') && matches!(c[i - 1], 'e' | 'E') && !c[st..i].iter().any(|x| *x == 'x'))) {
                i += 1;
            }
            out.push(Tok::Num(c[st..i].iter().collect()));
            continue;
        }
        if ch.is_alphabetic() || ch == '_' {
            let st = i;
            while i < c.len() && (c[i].is_alphanumeric() || c[i] == '_') {
                i += 1;
            }
            let w: String = c[st..i].iter().collect();
            // string prefixes
            if i < c.len() && (c[i] == '\'' || c[i] == '"') && matches!(w.to_lowercase().as_str(), "r" | "b" | "u" | "f" | "rb" | "br" | "fr" | "rf") {
                if w.to_lowercase().contains('f') || w.to_lowercase().contains('b') {
                    return Err(Err::Unsupported);
                }
                let raw = w.to_lowercase().contains('r');
                let (s, ni) = lex_str(&c, i, raw)?;
                out.push(Tok::Str(s));
                i = ni;
                continue;
            }
            out.push(Tok::Name(w));
            continue;
        }
        if ch == '\'' || ch == '"' {
            let (s, ni) = lex_str(&c, i, false)?;
            out.push(Tok::Str(s));
            i = ni;
            continue;
        }
        let three: String = c[i..(i + 3).min(c.len())].iter().collect();
        let two: String = c[i..(i + 2).min(c.len())].iter().collect();
        if ["**=", "//=", ">>=", "<<="].contains(&three.as_str()) {
            return Err(Err::Unsupported);
        }
        if ["**", "//", "==", "!=", "<=", ">=", "<<", ">>"].contains(&two.as_str()) {
            out.push(Tok::Op(two));
            i += 2;
            continue;
        }
        if "+-*/%<>()[]{},.:~&|^".contains(ch) {
            out.push(Tok::Op(ch.to_string()));
            i += 1;
            continue;
        }
        return Err(Err::Py("SyntaxError", format!("invalid character '{ch}'")));
    }
    out.push(Tok::End);
    Ok(out)
}

fn lex_str(c: &[char], mut i: usize, raw: bool) -> R<(String, usize)> {
    let q = c[i];
    let triple = c.get(i + 1) == Some(&q) && c.get(i + 2) == Some(&q);
    if triple {
        i += 3;
    } else {
        i += 1;
    }
    let mut s = String::new();
    loop {
        if i >= c.len() {
            return Err(Err::Py("SyntaxError", "unterminated string literal".into()));
        }
        let ch = c[i];
        if triple {
            if ch == q && c.get(i + 1) == Some(&q) && c.get(i + 2) == Some(&q) {
                return Ok((s, i + 3));
            }
        } else if ch == q {
            return Ok((s, i + 1));
        } else if ch == '\n' {
            return Err(Err::Py("SyntaxError", "unterminated string literal".into()));
        }
        if ch == '\\' && !raw {
            i += 1;
            let e = c.get(i).copied().unwrap_or('\\');
            match e {
                'n' => s.push('\n'),
                't' => s.push('\t'),
                'r' => s.push('\r'),
                '\\' => s.push('\\'),
                '\'' => s.push('\''),
                '"' => s.push('"'),
                '0' => s.push('\0'),
                '\n' => {}
                o => {
                    s.push('\\');
                    s.push(o);
                }
            }
            i += 1;
            continue;
        }
        if ch == '\\' && raw {
            s.push('\\');
            if let Some(n) = c.get(i + 1) {
                s.push(*n);
                i += 2;
                continue;
            }
        }
        s.push(ch);
        i += 1;
    }
}

#[derive(Clone, Debug)]
enum V {
    V(Val),
    Module(String),
    Func(String),
    /// bound str method
    Method(String, Box<Val>),
}

struct P<'a> {
    t: Vec<Tok>,
    i: usize,
    modules: &'a [String],
}

fn py_err<T>(k: &'static str, m: impl Into<String>) -> R<T> {
    Err(Err::Py(k, m.into()))
}

fn val(v: V) -> R<Val> {
    match v {
        V::V(v) => Ok(v),
        _ => Err(Err::Unsupported),
    }
}

impl<'a> P<'a> {
    fn peek(&self) -> &Tok {
        &self.t[self.i]
    }
    fn is_op(&self, o: &str) -> bool {
        matches!(self.peek(), Tok::Op(x) if x == o)
    }
    fn is_kw(&self, k: &str) -> bool {
        matches!(self.peek(), Tok::Name(x) if x == k)
    }
    fn eat_op(&mut self, o: &str) -> R<()> {
        if self.is_op(o) {
            self.i += 1;
            Ok(())
        } else {
            py_err("SyntaxError", "invalid syntax")
        }
    }

    // expr: or_test ['if' or_test 'else' expr]
    fn expr(&mut self) -> R<V> {
        if self.is_kw("lambda") {
            return Err(Err::Unsupported);
        }
        let start = self.i;
        let v = self.or_test()?;
        if self.is_kw("if") {
            self.i += 1;
            let c = self.or_test()?;
            if !self.is_kw("else") {
                return py_err("SyntaxError", "expected 'else' after 'if' expression");
            }
            self.i += 1;
            let alt = self.expr()?;
            let _ = start;
            return Ok(if val(c)?.truthy() { v } else { alt });
        }
        Ok(v)
    }

    fn or_test(&mut self) -> R<V> {
        let mut v = self.and_test()?;
        while self.is_kw("or") {
            self.i += 1;
            let r = self.and_test()?;
            if !val(v.clone())?.truthy() {
                v = r;
            }
        }
        Ok(v)
    }

    fn and_test(&mut self) -> R<V> {
        let mut v = self.not_test()?;
        while self.is_kw("and") {
            self.i += 1;
            let r = self.not_test()?;
            if val(v.clone())?.truthy() {
                v = r;
            }
        }
        Ok(v)
    }

    fn not_test(&mut self) -> R<V> {
        if self.is_kw("not") {
            self.i += 1;
            let v = self.not_test()?;
            return Ok(V::V(Val::Bool(!val(v)?.truthy())));
        }
        self.comparison()
    }

    fn comp_op(&mut self) -> Option<String> {
        let op = match self.peek() {
            Tok::Op(o) if ["==", "!=", "<", ">", "<=", ">="].contains(&o.as_str()) => o.clone(),
            Tok::Name(n) if n == "in" => "in".into(),
            Tok::Name(n) if n == "not" && matches!(self.t.get(self.i + 1), Some(Tok::Name(x)) if x == "in") => {
                self.i += 1;
                "not in".into()
            }
            Tok::Name(n) if n == "is" => {
                if matches!(self.t.get(self.i + 1), Some(Tok::Name(x)) if x == "not") {
                    self.i += 1;
                    "is not".into()
                } else {
                    "is".into()
                }
            }
            _ => return None,
        };
        self.i += 1;
        Some(op)
    }

    fn comparison(&mut self) -> R<V> {
        let mut left = self.arith()?;
        let mut result: Option<bool> = None;
        while let Some(op) = self.comp_op() {
            let right = self.arith()?;
            let (l, r) = (val(left.clone())?, val(right.clone())?);
            let b = compare(&op, &l, &r)?;
            result = Some(result.unwrap_or(true) && b);
            left = right;
        }
        Ok(match result {
            Some(b) => V::V(Val::Bool(b)),
            None => left,
        })
    }

    fn arith(&mut self) -> R<V> {
        let mut v = self.term()?;
        loop {
            let op = match self.peek() {
                Tok::Op(o) if o == "+" || o == "-" => o.clone(),
                Tok::Op(o) if ["|", "&", "^", "<<", ">>"].contains(&o.as_str()) => return Err(Err::Unsupported),
                _ => break,
            };
            self.i += 1;
            let r = self.term()?;
            v = V::V(binop(&op, val(v)?, val(r)?)?);
        }
        Ok(v)
    }

    fn term(&mut self) -> R<V> {
        let mut v = self.factor()?;
        loop {
            let op = match self.peek() {
                Tok::Op(o) if ["*", "/", "//", "%"].contains(&o.as_str()) => o.clone(),
                _ => break,
            };
            self.i += 1;
            let r = self.factor()?;
            v = V::V(binop(&op, val(v)?, val(r)?)?);
        }
        Ok(v)
    }

    fn factor(&mut self) -> R<V> {
        if self.is_op("-") || self.is_op("+") {
            let neg = self.is_op("-");
            self.i += 1;
            let v = val(self.factor()?)?;
            return Ok(V::V(match (neg, v) {
                (true, Val::Int(i)) => Val::Int(-i),
                (true, Val::Float(f)) => Val::Float(-f),
                (true, Val::Bool(b)) => Val::Int(-(b as i64)),
                (false, v @ (Val::Int(_) | Val::Float(_))) => v,
                (false, Val::Bool(b)) => Val::Int(b as i64),
                (_, o) => return py_err("TypeError", format!("bad operand type for unary {}: '{}'", if neg { "-" } else { "+" }, o.type_name())),
            }));
        }
        if self.is_op("~") {
            return Err(Err::Unsupported);
        }
        let b = self.power()?;
        Ok(b)
    }

    fn power(&mut self) -> R<V> {
        let b = self.atom_expr()?;
        if self.is_op("**") {
            self.i += 1;
            let e = self.factor()?;
            return Ok(V::V(binop("**", val(b)?, val(e)?)?));
        }
        Ok(b)
    }

    fn atom_expr(&mut self) -> R<V> {
        let mut v = self.atom()?;
        loop {
            if self.is_op("(") {
                self.i += 1;
                let mut args = vec![];
                while !self.is_op(")") {
                    if matches!(self.peek(), Tok::Name(_)) && matches!(self.t.get(self.i + 1), Some(Tok::Op(o)) if o == "=") {
                        return Err(Err::Unsupported);
                    }
                    if self.is_op("*") || self.is_op("**") {
                        return Err(Err::Unsupported);
                    }
                    args.push(val(self.expr()?)?);
                    if !self.is_op(")") {
                        self.eat_op(",")?;
                    }
                }
                self.i += 1;
                v = call(v, args)?;
            } else if self.is_op("[") {
                self.i += 1;
                let base = val(v)?;
                if self.is_op(":") || self.has_colon_ahead() {
                    let lo = if self.is_op(":") { None } else { Some(val(self.expr()?)?) };
                    self.eat_op(":")?;
                    let hi = if self.is_op("]") { None } else { Some(val(self.expr()?)?) };
                    self.eat_op("]")?;
                    v = V::V(slice(&base, lo, hi)?);
                } else {
                    let idx = val(self.expr()?)?;
                    self.eat_op("]")?;
                    v = V::V(index(&base, &idx)?);
                }
            } else if self.is_op(".") {
                self.i += 1;
                let Tok::Name(attr) = self.peek().clone() else { return py_err("SyntaxError", "invalid syntax") };
                self.i += 1;
                v = getattr(v, &attr, self.modules)?;
            } else {
                break;
            }
        }
        Ok(v)
    }

    fn has_colon_ahead(&self) -> bool {
        let mut depth = 0;
        for t in &self.t[self.i..] {
            match t {
                Tok::Op(o) if o == "[" || o == "(" => depth += 1,
                Tok::Op(o) if o == "]" || o == ")" => {
                    if depth == 0 {
                        return false;
                    }
                    depth -= 1
                }
                Tok::Op(o) if o == ":" && depth == 0 => return true,
                Tok::End => return false,
                _ => {}
            }
        }
        false
    }

    fn atom(&mut self) -> R<V> {
        let t = self.peek().clone();
        self.i += 1;
        match t {
            Tok::Num(n) => Ok(V::V(parse_num(&n)?)),
            Tok::Str(mut s) => {
                while let Tok::Str(more) = self.peek().clone() {
                    self.i += 1;
                    s.push_str(&more);
                }
                Ok(V::V(Val::Str(s)))
            }
            Tok::Name(n) => match n.as_str() {
                "True" => Ok(V::V(Val::Bool(true))),
                "False" => Ok(V::V(Val::Bool(false))),
                "None" => Ok(V::V(Val::None)),
                "str" | "int" | "float" | "bool" | "len" | "abs" | "min" | "max" | "round" | "list" | "tuple" | "sum" | "any" | "all" => {
                    Ok(V::Func(n))
                }
                _ => {
                    if self.modules.iter().any(|m| m == &n) {
                        return Ok(V::Module(n));
                    }
                    if self.modules.iter().any(|m| m == "math") && math_name(&n) {
                        return Ok(V::Func(format!("math.{n}")).math_const());
                    }
                    if ["for", "lambda", "yield", "await"].contains(&n.as_str()) {
                        return Err(Err::Unsupported);
                    }
                    // unknown names: real Python raises NameError; builtins we don't model need Python
                    Err(Err::Unsupported)
                }
            },
            Tok::Op(o) if o == "(" => {
                if self.is_op(")") {
                    self.i += 1;
                    return Ok(V::V(Val::Tuple(vec![])));
                }
                let first = self.expr()?;
                if self.is_kw("for") {
                    return Err(Err::Unsupported);
                }
                if self.is_op(",") {
                    let mut items = vec![val(first)?];
                    while self.is_op(",") {
                        self.i += 1;
                        if self.is_op(")") {
                            break;
                        }
                        items.push(val(self.expr()?)?);
                    }
                    self.eat_op(")")?;
                    return Ok(V::V(Val::Tuple(items)));
                }
                self.eat_op(")")?;
                Ok(first)
            }
            Tok::Op(o) if o == "[" => {
                let mut items = vec![];
                while !self.is_op("]") {
                    items.push(val(self.expr()?)?);
                    if self.is_kw("for") {
                        return Err(Err::Unsupported);
                    }
                    if !self.is_op("]") {
                        self.eat_op(",")?;
                    }
                }
                self.i += 1;
                Ok(V::V(Val::List(items)))
            }
            Tok::Op(o) if o == "{" => Err(Err::Unsupported),
            Tok::End => py_err("SyntaxError", "invalid syntax"),
            _ => py_err("SyntaxError", "invalid syntax"),
        }
    }
}

impl V {
    fn math_const(self) -> V {
        match &self {
            V::Func(f) if f == "math.pi" => V::V(Val::Float(std::f64::consts::PI)),
            V::Func(f) if f == "math.e" => V::V(Val::Float(std::f64::consts::E)),
            V::Func(f) if f == "math.tau" => V::V(Val::Float(std::f64::consts::TAU)),
            V::Func(f) if f == "math.inf" => V::V(Val::Float(f64::INFINITY)),
            V::Func(f) if f == "math.nan" => V::V(Val::Float(f64::NAN)),
            _ => self,
        }
    }
}

fn math_name(n: &str) -> bool {
    [
        "pi", "e", "tau", "inf", "nan", "sqrt", "sin", "cos", "tan", "asin", "acos", "atan", "atan2", "floor", "ceil", "fabs", "pow", "exp", "log", "log10",
        "log2", "radians", "degrees", "hypot", "isclose", "trunc",
    ]
    .contains(&n)
}

fn parse_num(n: &str) -> R<Val> {
    let s = n.replace('_', "");
    let l = s.to_lowercase();
    if let Some(h) = l.strip_prefix("0x") {
        return i64::from_str_radix(h, 16).map(Val::Int).map_err(|_| Err::Unsupported);
    }
    if let Some(h) = l.strip_prefix("0o") {
        return i64::from_str_radix(h, 8).map(Val::Int).map_err(|_| Err::Unsupported);
    }
    if let Some(h) = l.strip_prefix("0b") {
        return i64::from_str_radix(h, 2).map(Val::Int).map_err(|_| Err::Unsupported);
    }
    if l.ends_with('j') {
        return Err(Err::Unsupported);
    }
    if l.contains('.') || l.contains('e') {
        return l.parse::<f64>().map(Val::Float).map_err(|_| Err::Py("SyntaxError", "invalid decimal literal".into()));
    }
    if l.len() > 1 && l.starts_with('0') && l.chars().any(|c| c != '0') {
        return py_err("SyntaxError", "leading zeros in decimal integer literals are not permitted; use an 0o prefix for octal integers");
    }
    l.parse::<i64>().map(Val::Int).map_err(|_| Err::Unsupported)
}

fn num(v: &Val) -> Option<f64> {
    match v {
        Val::Int(i) => Some(*i as f64),
        Val::Float(f) => Some(*f),
        Val::Bool(b) => Some(*b as i64 as f64),
        _ => None,
    }
}

fn int_of(v: &Val) -> Option<i64> {
    match v {
        Val::Int(i) => Some(*i),
        Val::Bool(b) => Some(*b as i64),
        _ => None,
    }
}

fn eq(l: &Val, r: &Val) -> bool {
    match (l, r) {
        (Val::Str(a), Val::Str(b)) => a == b,
        (Val::None, Val::None) => true,
        (Val::List(a), Val::List(b)) | (Val::Tuple(a), Val::Tuple(b)) => a.len() == b.len() && a.iter().zip(b).all(|(x, y)| eq(x, y)),
        _ => match (num(l), num(r)) {
            (Some(a), Some(b)) => a == b,
            _ => false,
        },
    }
}

fn compare(op: &str, l: &Val, r: &Val) -> R<bool> {
    Ok(match op {
        "==" => eq(l, r),
        "!=" => !eq(l, r),
        "is" => matches!((l, r), (Val::None, Val::None)) || matches!((l, r), (Val::Bool(a), Val::Bool(b)) if a == b),
        "is not" => !(matches!((l, r), (Val::None, Val::None)) || matches!((l, r), (Val::Bool(a), Val::Bool(b)) if a == b)),
        "in" | "not in" => {
            let found = match r {
                Val::Str(h) => match l {
                    Val::Str(n) => h.contains(n.as_str()),
                    o => return py_err("TypeError", format!("'in <string>' requires string as left operand, not {}", o.type_name())),
                },
                Val::List(v) | Val::Tuple(v) => v.iter().any(|x| eq(x, l)),
                Val::Dict(d) => d.iter().any(|(k, _)| eq(k, l)),
                o => return py_err("TypeError", format!("argument of type '{}' is not iterable", o.type_name())),
            };
            if op == "in" { found } else { !found }
        }
        _ => {
            let ord = match (l, r) {
                (Val::Str(a), Val::Str(b)) => a.cmp(b),
                _ => match (num(l), num(r)) {
                    (Some(a), Some(b)) => a.partial_cmp(&b).unwrap_or(std::cmp::Ordering::Equal),
                    _ => {
                        return py_err("TypeError", format!("'{}' not supported between instances of '{}' and '{}'", op, l.type_name(), r.type_name()));
                    }
                },
            };
            match op {
                "<" => ord.is_lt(),
                ">" => ord.is_gt(),
                "<=" => ord.is_le(),
                ">=" => ord.is_ge(),
                _ => unreachable!(),
            }
        }
    })
}

fn binop(op: &str, l: Val, r: Val) -> R<Val> {
    let unsupported = |l: &Val, r: &Val| -> R<Val> {
        py_err("TypeError", format!("unsupported operand type(s) for {}: '{}' and '{}'", op, l.type_name(), r.type_name()))
    };
    match (op, &l, &r) {
        ("+", Val::Str(a), Val::Str(b)) => return Ok(Val::Str(format!("{a}{b}"))),
        ("+", Val::List(a), Val::List(b)) => return Ok(Val::List(a.iter().chain(b).cloned().collect())),
        ("+", Val::Str(_), _) | ("+", _, Val::Str(_)) => {
            return if matches!(l, Val::Str(_)) {
                py_err("TypeError", format!("can only concatenate str (not \"{}\") to str", r.type_name()))
            } else {
                unsupported(&l, &r)
            };
        }
        ("*", Val::Str(s), _) if int_of(&r).is_some() => return Ok(Val::Str(s.repeat(int_of(&r).unwrap().max(0) as usize))),
        ("%", Val::Str(_), _) => return Err(Err::Unsupported),
        _ => {}
    }
    let (Some(a), Some(b)) = (num(&l), num(&r)) else { return unsupported(&l, &r) };
    let ints = matches!((&l, &r), (Val::Int(_) | Val::Bool(_), Val::Int(_) | Val::Bool(_)));
    let (ia, ib) = (int_of(&l).unwrap_or(0), int_of(&r).unwrap_or(0));
    Ok(match op {
        "+" if ints => Val::Int(ia.checked_add(ib).ok_or(Err::Unsupported)?),
        "-" if ints => Val::Int(ia.checked_sub(ib).ok_or(Err::Unsupported)?),
        "*" if ints => Val::Int(ia.checked_mul(ib).ok_or(Err::Unsupported)?),
        "+" => Val::Float(a + b),
        "-" => Val::Float(a - b),
        "*" => Val::Float(a * b),
        "/" => {
            if b == 0.0 {
                return py_err("ZeroDivisionError", if ints { "division by zero" } else { "float division by zero" });
            }
            Val::Float(a / b)
        }
        "//" => {
            if b == 0.0 {
                return py_err("ZeroDivisionError", if ints { "integer division or modulo by zero" } else { "float floor division by zero" });
            }
            if ints {
                let q = ia.checked_div(ib).ok_or(Err::Unsupported)?;
                Val::Int(if ia % ib != 0 && (ia < 0) != (ib < 0) { q - 1 } else { q })
            } else { Val::Float((a / b).floor()) }
        }
        "%" => {
            if b == 0.0 {
                return py_err("ZeroDivisionError", if ints { "integer modulo by zero" } else { "float modulo" });
            }
            if ints { Val::Int((ia.checked_rem(ib).ok_or(Err::Unsupported)? + ib) % ib) } else { Val::Float(a - b * (a / b).floor()) }
        }
        "**" => {
            if ints && ib >= 0 {
                Val::Int(u32::try_from(ib).ok().and_then(|e| ia.checked_pow(e)).ok_or(Err::Unsupported)?)
            } else {
                Val::Float(a.powf(b))
            }
        }
        _ => return Err(Err::Unsupported),
    })
}

fn index(base: &Val, idx: &Val) -> R<Val> {
    let Some(i) = int_of(idx) else {
        if let Val::Dict(d) = base {
            return d.iter().find(|(k, _)| eq(k, idx)).map(|(_, v)| v.clone()).ok_or(Err::Py("KeyError", idx.py_repr()));
        }
        return py_err("TypeError", format!("{} indices must be integers or slices, not {}", base.type_name(), idx.type_name()));
    };
    let get = |len: usize| -> Option<usize> {
        let j = if i < 0 { len as i64 + i } else { i };
        if j < 0 || j >= len as i64 { None } else { Some(j as usize) }
    };
    match base {
        Val::Str(s) => {
            let c: Vec<char> = s.chars().collect();
            get(c.len()).map(|j| Val::Str(c[j].to_string())).ok_or(Err::Py("IndexError", "string index out of range".into()))
        }
        Val::List(v) => get(v.len()).map(|j| v[j].clone()).ok_or(Err::Py("IndexError", "list index out of range".into())),
        Val::Tuple(v) => get(v.len()).map(|j| v[j].clone()).ok_or(Err::Py("IndexError", "tuple index out of range".into())),
        _ => Err(Err::Unsupported),
    }
}

fn slice(base: &Val, lo: Option<Val>, hi: Option<Val>) -> R<Val> {
    let len = match base {
        Val::Str(s) => s.chars().count(),
        Val::List(v) | Val::Tuple(v) => v.len(),
        _ => return Err(Err::Unsupported),
    } as i64;
    let norm = |v: Option<Val>, d: i64| -> R<i64> {
        match v {
            None => Ok(d),
            Some(x) => {
                let i = int_of(&x).ok_or(Err::Unsupported)?;
                let j = if i < 0 { len + i } else { i };
                Ok(j.clamp(0, len))
            }
        }
    };
    let (a, b) = (norm(lo, 0)?, norm(hi, len)?);
    let (a, b) = (a as usize, (b.max(a as i64)) as usize);
    Ok(match base {
        Val::Str(s) => Val::Str(s.chars().skip(a).take(b - a).collect()),
        Val::List(v) => Val::List(v[a..b].to_vec()),
        Val::Tuple(v) => Val::Tuple(v[a..b].to_vec()),
        _ => unreachable!(),
    })
}

fn getattr(v: V, attr: &str, modules: &[String]) -> R<V> {
    match v {
        V::Module(m) if m == "math" => {
            if math_name(attr) {
                Ok(V::Func(format!("math.{attr}")).math_const())
            } else {
                py_err("AttributeError", format!("module 'math' has no attribute '{attr}'"))
            }
        }
        V::Module(_) => Err(Err::Unsupported),
        V::V(Val::Str(s)) => {
            let _ = modules;
            if ["lower", "upper", "strip", "lstrip", "rstrip", "split", "startswith", "endswith", "replace", "join", "isdigit", "isalpha", "isnumeric", "capitalize", "title", "find", "count"].contains(&attr) {
                Ok(V::Method(attr.to_string(), Box::new(Val::Str(s))))
            } else {
                Err(Err::Unsupported)
            }
        }
        _ => Err(Err::Unsupported),
    }
}

fn to_str_arg(v: &Val) -> R<String> {
    match v {
        Val::Str(s) => Ok(s.clone()),
        o => py_err("TypeError", format!("must be str, not {}", o.type_name())),
    }
}

fn call(f: V, args: Vec<Val>) -> R<V> {
    // Arguments beyond the ones modelled below: Python knows what they mean.
    let most = match &f {
        V::Func(name) => match name.as_str() {
            "min" | "max" | "math.hypot" => usize::MAX,
            "round" | "math.atan2" | "math.pow" | "math.log" => 2,
            _ => 1,
        },
        V::Method(m, _) => match m.as_str() {
            "replace" => 2,
            "lower" | "upper" | "isdigit" | "isnumeric" | "isalpha" | "capitalize" => 0,
            _ => 1,
        },
        _ => usize::MAX,
    };
    if args.len() > most {
        return Err(Err::Unsupported);
    }
    let a0 = args.first().cloned();
    let need = |n: usize| -> R<()> { if args.len() == n { Ok(()) } else { Err(Err::Unsupported) } };
    Ok(V::V(match f {
        V::Func(name) => match name.as_str() {
            "str" => match a0 {
                None => Val::Str(String::new()),
                Some(v) => Val::Str(v.py_str()),
            },
            "bool" => Val::Bool(a0.map(|v| v.truthy()).unwrap_or(false)),
            "int" => match a0 {
                None => Val::Int(0),
                Some(Val::Str(s)) => match crate::subst::py_int(&s) {
                    Some(i) => Val::Int(i),
                    None => return py_err("ValueError", format!("invalid literal for int() with base 10: {}", Val::Str(s).py_repr())),
                },
                Some(Val::Float(x)) => Val::Int(x.trunc() as i64),
                Some(Val::Int(i)) => Val::Int(i),
                Some(Val::Bool(b)) => Val::Int(b as i64),
                Some(_) => return Err(Err::Unsupported),
            },
            "float" => match a0 {
                None => Val::Float(0.0),
                Some(Val::Str(s)) => match crate::subst::py_float(&s) {
                    Some(f) => Val::Float(f),
                    None => return py_err("ValueError", format!("could not convert string to float: {}", Val::Str(s).py_repr())),
                },
                Some(v) => Val::Float(num(&v).ok_or(Err::Unsupported)?),
            },
            "len" => {
                need(1)?;
                Val::Int(match &args[0] {
                    Val::Str(s) => s.chars().count(),
                    Val::List(v) | Val::Tuple(v) => v.len(),
                    Val::Dict(d) => d.len(),
                    o => return py_err("TypeError", format!("object of type '{}' has no len()", o.type_name())),
                } as i64)
            }
            "abs" => {
                need(1)?;
                match &args[0] {
                    Val::Int(i) => Val::Int(i.abs()),
                    Val::Float(f) => Val::Float(f.abs()),
                    _ => return Err(Err::Unsupported),
                }
            }
            "min" | "max" => {
                let items = if args.len() == 1 {
                    match &args[0] {
                        Val::List(v) | Val::Tuple(v) => v.clone(),
                        _ => return Err(Err::Unsupported),
                    }
                } else {
                    args.clone()
                };
                let mut best: Option<Val> = None;
                for it in items {
                    best = Some(match best {
                        None => it,
                        Some(b) => {
                            let lt = compare("<", &it, &b)?;
                            if (name == "min") == lt && !eq(&it, &b) { it } else { b }
                        }
                    });
                }
                best.ok_or(Err::Py("ValueError", format!("{name}() arg is an empty sequence")))?
            }
            "round" => match args.as_slice() {
                [v] => {
                    let x = num(v).ok_or(Err::Unsupported)?;
                    let r = x.round();
                    // banker's rounding
                    let r = if (x - x.trunc()).abs() == 0.5 { 2.0 * (x / 2.0).round() } else { r };
                    Val::Int(r as i64)
                }
                [v, n] => {
                    let x = num(v).ok_or(Err::Unsupported)?;
                    let n = int_of(n).ok_or(Err::Unsupported)?;
                    let p = 10f64.powi(n as i32);
                    Val::Float((x * p).round() / p)
                }
                _ => return Err(Err::Unsupported),
            },
            "list" | "tuple" => {
                let items = match a0 {
                    None => vec![],
                    Some(Val::List(v)) | Some(Val::Tuple(v)) => v,
                    Some(Val::Str(s)) => s.chars().map(|c| Val::Str(c.to_string())).collect(),
                    _ => return Err(Err::Unsupported),
                };
                if name == "list" { Val::List(items) } else { Val::Tuple(items) }
            }
            "any" | "all" => {
                let items = match a0 {
                    Some(Val::List(v)) | Some(Val::Tuple(v)) => v,
                    _ => return Err(Err::Unsupported),
                };
                Val::Bool(if name == "any" { items.iter().any(Val::truthy) } else { items.iter().all(Val::truthy) })
            }
            "sum" => {
                let items = match a0 {
                    Some(Val::List(v)) | Some(Val::Tuple(v)) => v,
                    _ => return Err(Err::Unsupported),
                };
                let mut acc = Val::Int(0);
                for it in items {
                    acc = binop("+", acc, it)?;
                }
                acc
            }
            m if m.starts_with("math.") => {
                let x: Vec<f64> = args.iter().map(|a| num(a).ok_or(Err::Unsupported)).collect::<R<_>>()?;
                let one = || x.first().copied().ok_or(Err::Unsupported);
                match &m[5..] {
                    "sqrt" => {
                        let v = one()?;
                        if v < 0.0 {
                            return py_err("ValueError", "math domain error");
                        }
                        Val::Float(v.sqrt())
                    }
                    "sin" => Val::Float(one()?.sin()),
                    "cos" => Val::Float(one()?.cos()),
                    "tan" => Val::Float(one()?.tan()),
                    "asin" => Val::Float(one()?.asin()),
                    "acos" => Val::Float(one()?.acos()),
                    "atan" => Val::Float(one()?.atan()),
                    "atan2" => Val::Float(one()?.atan2(*x.get(1).ok_or(Err::Unsupported)?)),
                    "floor" => Val::Int(one()?.floor() as i64),
                    "ceil" => Val::Int(one()?.ceil() as i64),
                    "trunc" => Val::Int(one()?.trunc() as i64),
                    "fabs" => Val::Float(one()?.abs()),
                    "pow" => Val::Float(one()?.powf(*x.get(1).ok_or(Err::Unsupported)?)),
                    "exp" => Val::Float(one()?.exp()),
                    "log" => match x.as_slice() {
                        [a] => Val::Float(a.ln()),
                        [a, b] => Val::Float(a.ln() / b.ln()),
                        _ => return Err(Err::Unsupported),
                    },
                    "log10" => Val::Float(one()?.log10()),
                    "log2" => Val::Float(one()?.log2()),
                    "radians" => Val::Float(one()?.to_radians()),
                    "degrees" => Val::Float(one()?.to_degrees()),
                    "hypot" => Val::Float(x.iter().map(|v| v * v).sum::<f64>().sqrt()),
                    _ => return Err(Err::Unsupported),
                }
            }
            _ => return Err(Err::Unsupported),
        },
        V::Method(m, s) => {
            let Val::Str(s) = *s else { return Err(Err::Unsupported) };
            match m.as_str() {
                "lower" => Val::Str(s.to_lowercase()),
                "upper" => Val::Str(s.to_uppercase()),
                "strip" | "lstrip" | "rstrip" => {
                    let chars: Option<String> = match a0 {
                        Some(v) => Some(to_str_arg(&v)?),
                        None => None,
                    };
                    let pat = |c: char| match &chars {
                        Some(cs) => cs.contains(c),
                        None => c.is_whitespace(),
                    };
                    Val::Str(match m.as_str() {
                        "strip" => s.trim_matches(pat).to_string(),
                        "lstrip" => s.trim_start_matches(pat).to_string(),
                        _ => s.trim_end_matches(pat).to_string(),
                    })
                }
                "split" => match a0 {
                    None => Val::List(s.split_whitespace().map(|x| Val::Str(x.into())).collect()),
                    Some(v) => {
                        let sep = to_str_arg(&v)?;
                        if sep.is_empty() {
                            return py_err("ValueError", "empty separator");
                        }
                        Val::List(s.split(sep.as_str()).map(|x| Val::Str(x.into())).collect())
                    }
                },
                "startswith" => Val::Bool(s.starts_with(to_str_arg(&a0.ok_or(Err::Unsupported)?)?.as_str())),
                "endswith" => Val::Bool(s.ends_with(to_str_arg(&a0.ok_or(Err::Unsupported)?)?.as_str())),
                "replace" => {
                    need(2)?;
                    Val::Str(s.replace(to_str_arg(&args[0])?.as_str(), &to_str_arg(&args[1])?))
                }
                "join" => {
                    let items = match a0 {
                        Some(Val::List(v)) | Some(Val::Tuple(v)) => v,
                        _ => return Err(Err::Unsupported),
                    };
                    let strs: Vec<String> = items.iter().map(to_str_arg).collect::<R<_>>()?;
                    Val::Str(strs.join(&s))
                }
                "isdigit" | "isnumeric" => Val::Bool(!s.is_empty() && s.chars().all(|c| c.is_ascii_digit())),
                "isalpha" => Val::Bool(!s.is_empty() && s.chars().all(char::is_alphabetic)),
                "capitalize" => {
                    let mut c = s.chars();
                    Val::Str(match c.next() {
                        Some(f) => f.to_uppercase().collect::<String>() + &c.as_str().to_lowercase(),
                        None => String::new(),
                    })
                }
                "find" => {
                    let n = to_str_arg(&a0.ok_or(Err::Unsupported)?)?;
                    Val::Int(s.find(n.as_str()).map(|b| s[..b].chars().count() as i64).unwrap_or(-1))
                }
                "count" => {
                    let n = to_str_arg(&a0.ok_or(Err::Unsupported)?)?;
                    Val::Int(if n.is_empty() { s.chars().count() as i64 + 1 } else { s.matches(n.as_str()).count() as i64 })
                }
                _ => return Err(Err::Unsupported),
            }
        }
        _ => return Err(Err::Unsupported),
    }))
}

/// Try the native evaluator: `Ok(Some(str(result)))`, `Ok(None)` if Python is needed.
pub fn try_eval(expr: &str, modules: &[String]) -> Result<Option<String>> {
    if modules.iter().any(|m| m != "math") {
        return Ok(None);
    }
    let toks = match lex(expr.trim()) {
        Ok(t) => t,
        // anything we do not know, including `=` in keyword arguments, is for real Python
        Err(_) => return Ok(None),
    };
    let mut p = P { t: toks, i: 0, modules };
    let r = p.expr().and_then(|v| if matches!(p.peek(), Tok::End) { val(v) } else { Err(Err::Py("SyntaxError", "invalid syntax".into())) });
    match r {
        Ok(v) => Ok(Some(v.py_str())),
        Err(Err::Unsupported) => Ok(None),
        // let real Python produce the exact error (and catch our own false negatives)
        Err(Err::Py(..)) => Ok(None),
    }
}

/// `str(eval(expr, {}, {math...}))`.
pub fn eval_to_str(ctx: &mut LaunchContext, expr: &str, modules: &[String]) -> Result<String> {
    if let Some(s) = try_eval(expr, modules)? {
        return Ok(s);
    }
    crate::python::eval_expression(ctx, expr, modules)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev(s: &str) -> Option<String> {
        try_eval(s, &["math".to_string()]).unwrap()
    }

    #[test]
    fn basics() {
        assert_eq!(ev("'a' == 'a'").as_deref(), Some("True"));
        assert_eq!(ev("\"true\" == \"false\"").as_deref(), Some("False"));
        assert_eq!(ev("not True").as_deref(), Some("False"));
        assert_eq!(ev("float(5) + float(5)").as_deref(), Some("10.0"));
        assert_eq!(ev("1 + 2 * 3").as_deref(), Some("7"));
        assert_eq!(ev("'x' if 1 > 2 else 'y'").as_deref(), Some("y"));
        assert_eq!(ev("pi").as_deref(), Some("3.141592653589793"));
        assert_eq!(ev("math.sqrt(4)").as_deref(), Some("2.0"));
        assert_eq!(ev("'abc'.upper()").as_deref(), Some("ABC"));
        assert_eq!(ev("'a' in ['a', 'b']").as_deref(), Some("True"));
        assert_eq!(ev("True and 'x'").as_deref(), Some("x"));
        assert_eq!(ev("10 / 4").as_deref(), Some("2.5"));
        assert_eq!(ev("[1, 2]").as_deref(), Some("[1, 2]"));
        assert_eq!(ev("unknown_name"), None);
        assert_eq!(ev("{'a': 1}"), None);
        assert_eq!(ev("7 // -2").as_deref(), Some("-4"));
        assert_eq!(ev("-7 // 2").as_deref(), Some("-4"));
        assert_eq!(ev("-7 // -2").as_deref(), Some("3"));
        assert_eq!(ev("-7 % 3").as_deref(), Some("2"));
        // left to Python, not answered wrongly
        for e in ["'a/b/c'.split('/', 1)", "int('10', 16)", "sorted([1], reverse=True)", "'a'.startswith('a', 1)"] {
            assert_eq!(ev(e), None, "{e}");
        }
    }
}
