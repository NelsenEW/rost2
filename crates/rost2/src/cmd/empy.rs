//! The subset of EmPy that the `ros2 pkg create` templates use, so the
//! embedded `.em` files expand exactly like `ros2pkg` expands them:
//! `@@`, `@<newline>`, `@name`, `@name.attr`, `@(expr)`, `@[if e]`,
//! `@[else]`, `@[end if]`, `@[for x in e]`, `@[end for]`. Expressions are
//! names, attribute access, `.upper()` and `a or b`.

use std::collections::BTreeMap;

#[derive(Debug, Clone)]
pub enum Val {
    None,
    Str(String),
    List(Vec<Val>),
    Obj(BTreeMap<String, Val>),
}

impl Val {
    fn truthy(&self) -> bool {
        match self {
            Val::None => false,
            Val::Str(s) => !s.is_empty(),
            Val::List(l) => !l.is_empty(),
            Val::Obj(_) => true,
        }
    }
    fn render(&self) -> String {
        match self {
            Val::None => "None".into(),
            Val::Str(s) => s.clone(),
            Val::List(l) => format!("[{}]", l.iter().map(|v| v.render()).collect::<Vec<_>>().join(", ")),
            Val::Obj(_) => "<object>".into(),
        }
    }
}

impl From<&str> for Val {
    fn from(s: &str) -> Val {
        Val::Str(s.to_string())
    }
}
impl From<String> for Val {
    fn from(s: String) -> Val {
        Val::Str(s)
    }
}
impl From<Option<String>> for Val {
    fn from(s: Option<String>) -> Val {
        s.map(Val::Str).unwrap_or(Val::None)
    }
}
impl From<Vec<String>> for Val {
    fn from(v: Vec<String>) -> Val {
        Val::List(v.into_iter().map(Val::Str).collect())
    }
}

pub type Env = BTreeMap<String, Val>;

#[derive(Debug)]
enum Node {
    Text(String),
    Expr(String),
    If(String, Vec<Node>, Vec<Node>),
    For(String, String, Vec<Node>),
}

fn is_ident_start(c: char) -> bool {
    c.is_ascii_alphabetic() || c == '_'
}
fn is_ident(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_'
}

/// Tokenize into text/expr/directive tokens.
enum Tok {
    Text(String),
    Expr(String),
    Dir(String),
}

fn tokenize(src: &str) -> Vec<Tok> {
    let c: Vec<char> = src.chars().collect();
    let mut out = vec![];
    let mut text = String::new();
    let mut i = 0;
    while i < c.len() {
        if c[i] != '@' {
            text.push(c[i]);
            i += 1;
            continue;
        }
        let Some(&n) = c.get(i + 1) else {
            text.push('@');
            break;
        };
        match n {
            '@' => {
                text.push('@');
                i += 2;
            }
            '\n' => i += 2,
            '(' | '[' => {
                let (open, close) = if n == '(' { ('(', ')') } else { ('[', ']') };
                let mut depth = 0;
                let mut j = i + 1;
                while j < c.len() {
                    if c[j] == open {
                        depth += 1;
                    } else if c[j] == close {
                        depth -= 1;
                        if depth == 0 {
                            break;
                        }
                    }
                    j += 1;
                }
                let inner: String = c[i + 2..j.min(c.len())].iter().collect();
                if !text.is_empty() {
                    out.push(Tok::Text(std::mem::take(&mut text)));
                }
                out.push(if n == '(' { Tok::Expr(inner) } else { Tok::Dir(inner.trim().to_string()) });
                i = j + 1;
            }
            n if is_ident_start(n) => {
                let mut j = i + 1;
                loop {
                    while j < c.len() && is_ident(c[j]) {
                        j += 1;
                    }
                    if j + 1 < c.len() && c[j] == '.' && is_ident_start(c[j + 1]) {
                        j += 1;
                        continue;
                    }
                    break;
                }
                if !text.is_empty() {
                    out.push(Tok::Text(std::mem::take(&mut text)));
                }
                out.push(Tok::Expr(c[i + 1..j].iter().collect()));
                i = j;
            }
            _ => {
                text.push('@');
                i += 1;
            }
        }
    }
    if !text.is_empty() {
        out.push(Tok::Text(text));
    }
    out
}

fn parse(toks: &mut std::iter::Peekable<std::vec::IntoIter<Tok>>, stop: &[&str]) -> (Vec<Node>, Option<String>) {
    let mut out = vec![];
    while let Some(t) = toks.next() {
        match t {
            Tok::Text(s) => out.push(Node::Text(s)),
            Tok::Expr(e) => out.push(Node::Expr(e)),
            Tok::Dir(d) => {
                if stop.iter().any(|s| d == *s) {
                    return (out, Some(d));
                }
                if let Some(cond) = d.strip_prefix("if ") {
                    let (then, end) = parse(toks, &["else", "end if"]);
                    let els = if end.as_deref() == Some("else") { parse(toks, &["end if"]).0 } else { vec![] };
                    out.push(Node::If(cond.trim().to_string(), then, els));
                } else if let Some(rest) = d.strip_prefix("for ") {
                    let (var, expr) = rest.split_once(" in ").unwrap_or((rest, ""));
                    let (body, _) = parse(toks, &["end for"]);
                    out.push(Node::For(var.trim().to_string(), expr.trim().to_string(), body));
                }
            }
        }
    }
    (out, None)
}

fn eval(expr: &str, env: &Env) -> Val {
    let alts: Vec<&str> = expr.split(" or ").collect();
    if alts.len() > 1 {
        let mut last = Val::None;
        for a in alts {
            last = eval(a, env);
            if last.truthy() {
                return last;
            }
        }
        return last;
    }
    let expr = expr.trim();
    let mut parts = expr.split('.');
    let mut v = env.get(parts.next().unwrap_or("")).cloned().unwrap_or(Val::None);
    for p in parts {
        v = match (p, v) {
            ("upper()", Val::Str(s)) => Val::Str(s.to_uppercase()),
            (attr, Val::Obj(m)) => m.get(attr).cloned().unwrap_or(Val::None),
            _ => Val::None,
        };
    }
    v
}

fn exec(nodes: &[Node], env: &mut Env, out: &mut String) {
    for n in nodes {
        match n {
            Node::Text(s) => out.push_str(s),
            Node::Expr(e) => out.push_str(&eval(e, env).render()),
            Node::If(c, t, e) => exec(if eval(c, env).truthy() { t } else { e }, env, out),
            Node::For(var, e, body) => {
                if let Val::List(items) = eval(e, env) {
                    for it in items {
                        env.insert(var.clone(), it);
                        exec(body, env, out);
                    }
                }
            }
        }
    }
}

/// Expand an EmPy template with the given globals.
pub fn expand(template: &str, env: &Env) -> String {
    let mut toks = tokenize(template).into_iter().peekable();
    let (nodes, _) = parse(&mut toks, &[]);
    let mut env = env.clone();
    let mut out = String::new();
    exec(&nodes, &mut env, &mut out);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn basics() {
        let mut env = Env::new();
        env.insert("a".into(), "x_y".into());
        env.insert("l".into(), Val::from(vec!["p".to_string(), "q".to_string()]));
        env.insert("n".into(), Val::None);
        assert_eq!(expand("@@ONLY @(a.upper()) @a.\n", &env), "@ONLY X_Y x_y.\n");
        assert_eq!(expand("@[if l]@\n@[  for d in l]@\n-@d\n@[  end for]@\n@[else]@\nnone\n@[end if]@\n", &env), "-p\n-q\n");
        assert_eq!(expand("@[if n]@\nyes\n@[end if]\nz", &env), "\nz");
        assert_eq!(expand("@[if n or a]@\nyes\n@[end if]@\n", &env), "yes\n");
    }
}
