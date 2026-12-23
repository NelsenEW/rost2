//! `launch.frontend.parse_substitution`: the `$(name arg ...)` grammar
//! (launch/frontend/grammar.lark) and `instantiate_substitution`.

use crate::subst::{Subs, Subst, text};
use crate::{Result, fail};

#[derive(Clone, Copy, PartialEq)]
enum Q {
    None,
    Single,
    Double,
}

struct P<'a> {
    s: &'a [char],
    i: usize,
    src: &'a str,
}

/// `re.sub(r'\\(.)', r'\1', data)`
pub fn replace_escaped(s: &str) -> String {
    let mut out = String::new();
    let mut it = s.chars().peekable();
    while let Some(c) = it.next() {
        if c == '\\' {
            match it.next() {
                Some('\n') => {
                    // '.' does not match a newline: keep both
                    out.push('\\');
                    out.push('\n');
                }
                Some(n) => out.push(n),
                None => out.push('\\'),
            }
        } else {
            out.push(c);
        }
    }
    out
}

impl<'a> P<'a> {
    fn peek(&self) -> Option<char> {
        self.s.get(self.i).copied()
    }
    fn at_subst(&self) -> bool {
        self.peek() == Some('$') && self.s.get(self.i + 1) == Some(&'(') && !(self.i > 0 && self.s[self.i - 1] == '\\')
    }
    fn err<T>(&self, what: &str) -> Result<T> {
        fail!(
            "Unexpected character '{}' at position {} while parsing substitution in '{}': {}",
            self.peek().map(String::from).unwrap_or_else(|| "<end>".into()),
            self.i,
            self.src,
            what
        )
    }

    /// template: fragment+ (top level) or the inside of a quoted template.
    fn template(&mut self, q: Q) -> Result<Subs> {
        let mut out = vec![];
        let mut buf = String::new();
        loop {
            let Some(c) = self.peek() else { break };
            if q == Q::Single && c == '\'' {
                break;
            }
            if q == Q::Double && c == '"' {
                break;
            }
            if self.at_subst() {
                if !buf.is_empty() {
                    out.push(Subst::Text(replace_escaped(&std::mem::take(&mut buf))));
                }
                out.push(self.substitution(q)?);
                continue;
            }
            if c == '\\' && q != Q::None {
                // \' or \" or a lone backslash
                buf.push(c);
                self.i += 1;
                if let Some(n) = self.peek()
                    && ((q == Q::Single && n == '\'') || (q == Q::Double && n == '"'))
                {
                    buf.push(n);
                    self.i += 1;
                }
                continue;
            }
            buf.push(c);
            self.i += 1;
        }
        if !buf.is_empty() {
            out.push(Subst::Text(replace_escaped(&buf)));
        }
        Ok(out)
    }

    fn substitution(&mut self, q: Q) -> Result<Subst> {
        // "$" "("
        self.i += 2;
        let start = self.i;
        match self.peek() {
            Some(c) if c.is_ascii_alphabetic() => self.i += 1,
            _ => return self.err("expected an identifier"),
        }
        while let Some(c) = self.peek() {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                self.i += 1;
            } else {
                break;
            }
        }
        let name: String = self.s[start..self.i].iter().collect();
        let mut args: Vec<Subs> = vec![];
        loop {
            match self.peek() {
                Some(')') => {
                    self.i += 1;
                    break;
                }
                Some(' ') => {
                    self.i += 1;
                    args.push(self.value(q)?);
                }
                _ => return self.err("expected ' ' or ')'"),
            }
        }
        instantiate_substitution(&name, args)
    }

    /// value: part+ | quoted template (quoted templates only outside quotes)
    fn value(&mut self, q: Q) -> Result<Subs> {
        if q == Q::None {
            if self.peek() == Some('\'') {
                self.i += 1;
                let t = self.template(Q::Single)?;
                if self.peek() != Some('\'') {
                    return self.err("unterminated single quoted value");
                }
                self.i += 1;
                return Ok(t);
            }
            if self.peek() == Some('"') {
                self.i += 1;
                let t = self.template(Q::Double)?;
                if self.peek() != Some('"') {
                    return self.err("unterminated double quoted value");
                }
                self.i += 1;
                return Ok(t);
            }
        }
        let mut out: Subs = vec![];
        let mut buf = String::new();
        loop {
            let Some(c) = self.peek() else { break };
            if self.at_subst() {
                if !buf.is_empty() {
                    out.push(Subst::Text(replace_escaped(&std::mem::take(&mut buf))));
                }
                out.push(self.substitution(q)?);
                continue;
            }
            match c {
                ' ' | '(' | ')' => break,
                '\'' if q != Q::Double => break,
                '"' if q != Q::Single => break,
                '\\' => {
                    buf.push(c);
                    self.i += 1;
                    if let Some(n) = self.peek()
                        && n != ' '
                    {
                        buf.push(n);
                        self.i += 1;
                    }
                }
                _ => {
                    buf.push(c);
                    self.i += 1;
                }
            }
        }
        if !buf.is_empty() {
            out.push(Subst::Text(replace_escaped(&buf)));
        }
        if out.is_empty() {
            return self.err("expected a value");
        }
        Ok(out)
    }
}

/// `parse_substitution(string_value)`.
pub fn parse_substitution(s: &str) -> Result<Subs> {
    if s.is_empty() {
        return Ok(text(""));
    }
    let chars: Vec<char> = s.chars().collect();
    let mut p = P { s: &chars, i: 0, src: s };
    let out = p.template(Q::None)?;
    if p.i != chars.len() {
        return p.err("unexpected trailing input");
    }
    Ok(out)
}

fn nargs(name: &str, args: &[Subs], min: usize, max: usize, msg: &str) -> Result<()> {
    if args.len() < min || args.len() > max {
        let _ = name;
        fail!("{}", msg);
    }
    Ok(())
}

/// `instantiate_substitution(type_name, args)`.
pub fn instantiate_substitution(name: &str, mut a: Vec<Subs>) -> Result<Subst> {
    let take = |a: &mut Vec<Subs>| a.remove(0);
    Ok(match name {
        "var" => {
            nargs(name, &a, 1, 2, "var substitution expects 1 or 2 arguments")?;
            let n = take(&mut a);
            Subst::LaunchConfig { name: n, default: a.pop() }
        }
        "env" => {
            nargs(name, &a, 1, 2, "env substitution expects 1 or 2 arguments")?;
            let n = take(&mut a);
            Subst::Env { name: n, default: a.pop() }
        }
        "find-pkg-share" => {
            nargs(name, &a, 1, 1, "find package substitutions expect 1 argument")?;
            Subst::FindPkgShare(take(&mut a))
        }
        "find-pkg-prefix" => {
            nargs(name, &a, 1, 1, "find package substitutions expect 1 argument")?;
            Subst::FindPkgPrefix(take(&mut a))
        }
        "exec-in-pkg" => {
            nargs(name, &a, 2, 2, "exec-in-package substitution expects 2 arguments")?;
            let exec = take(&mut a);
            let pkg = take(&mut a);
            Subst::ExecInPkg { exec, pkg }
        }
        "find-exec" => {
            nargs(name, &a, 1, 1, "find-exec substitution expects 1 argument")?;
            Subst::FindExec(take(&mut a))
        }
        "dirname" => {
            nargs(name, &a, 0, 0, "dirname substitution doesn't expect arguments")?;
            Subst::ThisLaunchFileDir
        }
        "filename" => {
            nargs(name, &a, 0, 0, "filename substitution doesn't expect arguments")?;
            Subst::ThisLaunchFile
        }
        "launch_log_dir" | "log_dir" => {
            nargs(name, &a, 0, 0, "launch_log_dir/log_dir substitution doesn't expect arguments")?;
            Subst::LaunchLogDir
        }
        "eval" => {
            nargs(name, &a, 1, 2, "eval substitution expects 1 or 2 arguments")?;
            let expr = take(&mut a);
            let modules = match a.pop() {
                None => text("math"),
                Some(m) => {
                    let mut out = vec![];
                    if let Some(first) = m.first() {
                        let s = match first {
                            Subst::Text(t) => t.clone(),
                            _ => fail!("eval: python modules must be text"),
                        };
                        for x in s.split(',') {
                            out.push(Subst::Text(x.trim().to_string()));
                        }
                    }
                    out
                }
            };
            Subst::PythonExpr { expr, modules }
        }
        "command" => {
            if a.is_empty() || a.len() > 2 {
                fail!("command substitution expects 1 or 2 arguments");
            }
            let cmd = take(&mut a);
            Subst::Command { cmd, on_stderr: a.pop().unwrap_or_else(|| text("fail")) }
        }
        "anon" => {
            nargs(name, &a, 1, 1, "anon substitution expects 1 argument")?;
            Subst::Anon(take(&mut a))
        }
        "equals" => {
            nargs(name, &a, 2, 2, "and substitution expects 2 arguments")?;
            let l = take(&mut a);
            Subst::Equals(l, take(&mut a))
        }
        "not-equals" => {
            nargs(name, &a, 2, 2, "and substitution expects 2 arguments")?;
            let l = take(&mut a);
            Subst::NotEquals(l, take(&mut a))
        }
        "if" => {
            nargs(name, &a, 2, 3, "if substitution expects from 2 or 3 arguments")?;
            let cond = take(&mut a);
            let then = take(&mut a);
            let otherwise = a.pop().unwrap_or_else(|| text(""));
            Subst::IfElse { cond, then, otherwise }
        }
        "not" => {
            nargs(name, &a, 1, 1, "not substitution expects 1 argument")?;
            Subst::Not(take(&mut a))
        }
        "and" => {
            nargs(name, &a, 2, 2, "AndSubstitution expects 2 arguments")?;
            let l = take(&mut a);
            Subst::And(l, take(&mut a))
        }
        "or" => {
            nargs(name, &a, 2, 2, "OrSubstitution expects 2 arguments")?;
            let l = take(&mut a);
            Subst::Or(l, take(&mut a))
        }
        "any" => Subst::Any(a),
        "all" => Subst::All(a),
        "path-join" => {
            nargs(name, &a, 1, usize::MAX, "PathJoinSubstitution expects at least 1 argument")?;
            Subst::PathJoin(a)
        }
        "string-join" => {
            nargs(name, &a, 2, usize::MAX, "string-join substitution expects at least 2 arguments: 1 delimiter + at least 1 component")?;
            let delimiter = take(&mut a);
            Subst::StringJoin { parts: a, delimiter }
        }
        "for-var" => {
            nargs(name, &a, 1, 2, "ForEachVar substitution expects 1 or 2 arguments")?;
            let n = take(&mut a);
            Subst::LoopVar { name: n, default: a.pop(), index: false }
        }
        "index" => {
            nargs(name, &a, 1, 2, "ForLoopIndex substitution expects 1 or 2 arguments")?;
            // ForLoopIndex ignores a default value
            Subst::LoopVar { name: take(&mut a), default: None, index: true }
        }
        "file-content" => {
            nargs(name, &a, 1, 1, "file content substitutions expect 1 argument")?;
            Subst::FileContent(take(&mut a))
        }
        "param" => {
            nargs(name, &a, 1, 2, "param substitution expects 1 or 2 arguments")?;
            let n = take(&mut a);
            Subst::Param { name: n, default: a.pop() }
        }
        _ => fail!("Unknown substitution: {}", name),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn d(s: &str) -> String {
        crate::subst::describe_subs(&parse_substitution(s).unwrap())
    }

    #[test]
    fn grammar() {
        assert_eq!(d("hello"), "'hello'");
        assert_eq!(d("$(var x)"), "LaunchConfig('x')");
        assert_eq!(d("a $(var x) b"), "'a ' + LaunchConfig('x') + ' b'");
        assert_eq!(d("$(find-pkg-share $(var p))/launch"), "FindPackageShare(pkg=LaunchConfig('p')) + '/launch'");
        assert_eq!(d("$(env HOME '')"), "EnvVar('HOME')");
        assert_eq!(d("\\$(var x)"), "'$(var x)'");
        assert_eq!(d("$(eval '\"$(var a)\" == \"x\"')"), "PythonExpr('\"' + LaunchConfig('a') + '\" == \"x\"', ['math'])");
        assert_eq!(d("$(var a b)"), "LaunchConfig('a')");
        assert_eq!(d(""), "''");
    }
}
