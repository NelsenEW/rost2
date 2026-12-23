//! Parser for the ROS 2 `.msg` / `.srv` / `.action` text format.
//!
//! Grammar follows `rosidl_adapter.parser`:
//! `<type> <name> [<default>]` for fields and `<type> <NAME>=<value>` for
//! constants; `#` starts a comment (outside of quotes); `---` separates the
//! sections of services and actions.

use super::types::*;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum ParseError {
    #[error("{pkg}/{name}: line {line}: {msg}")]
    Syntax {
        pkg: String,
        name: String,
        line: usize,
        msg: String,
    },
    #[error("{0}: expected {1} sections separated by '---', found {2}")]
    Sections(String, usize, usize),
}

/// Strip a trailing comment that is not inside single or double quotes.
pub fn strip_comment(line: &str) -> &str {
    let mut quote: Option<char> = None;
    let mut escaped = false;
    for (i, c) in line.char_indices() {
        if escaped {
            escaped = false;
            continue;
        }
        match (quote, c) {
            (_, '\\') => escaped = true,
            (None, '"') | (None, '\'') => quote = Some(c),
            (Some(q), c) if c == q => quote = None,
            (None, '#') => return &line[..i],
            _ => {}
        }
    }
    line
}

fn parse_type(token: &str, pkg: &str) -> Result<(BaseType, ArrayKind), String> {
    let (base, array) = match token.find('[') {
        Some(i) => {
            let inner = token[i..]
                .strip_prefix('[')
                .and_then(|s| s.strip_suffix(']'))
                .ok_or_else(|| format!("bad array syntax in '{token}'"))?;
            let array = if inner.is_empty() {
                ArrayKind::Unbounded
            } else if let Some(n) = inner.strip_prefix("<=") {
                ArrayKind::Bounded(n.trim().parse().map_err(|_| format!("bad bound '{inner}'"))?)
            } else {
                ArrayKind::Fixed(inner.trim().parse().map_err(|_| format!("bad size '{inner}'"))?)
            };
            (&token[..i], array)
        }
        None => (token, ArrayKind::Single),
    };
    if let Some(p) = Primitive::parse(base) {
        return Ok((BaseType::Prim(p), array));
    }
    let named = match base {
        // ROS 1 legacy aliases still accepted by rosidl_adapter.
        "time" => BaseType::Named {
            pkg: "builtin_interfaces".into(),
            name: "Time".into(),
        },
        "duration" => BaseType::Named {
            pkg: "builtin_interfaces".into(),
            name: "Duration".into(),
        },
        _ => {
            let parts: Vec<&str> = base.split('/').collect();
            match parts.as_slice() {
                [name] => BaseType::Named {
                    pkg: pkg.to_string(),
                    name: name.to_string(),
                },
                [p, name] => BaseType::Named {
                    pkg: p.to_string(),
                    name: name.to_string(),
                },
                // `pkg/msg/Name` form
                [p, _ns, name] => BaseType::Named {
                    pkg: p.to_string(),
                    name: name.to_string(),
                },
                _ => return Err(format!("invalid type '{base}'")),
            }
        }
    };
    if let BaseType::Named { name, .. } = &named
        && !name.chars().next().is_some_and(|c| c.is_ascii_uppercase())
    {
        return Err(format!("unknown type '{base}'"));
    }
    Ok((named, array))
}

/// Parse a single message section.
pub fn parse_message(pkg: &str, name: &str, text: &str) -> Result<MessageDef, ParseError> {
    let mut fields = Vec::new();
    let mut constants = Vec::new();
    for (lineno, raw) in text.lines().enumerate() {
        let err = |msg: String| ParseError::Syntax {
            pkg: pkg.into(),
            name: name.into(),
            line: lineno + 1,
            msg,
        };
        let line = strip_comment(raw).trim();
        if line.is_empty() {
            continue;
        }
        let (ty_tok, rest) = match line.find(char::is_whitespace) {
            Some(i) => (&line[..i], line[i..].trim_start()),
            None => return Err(err(format!("missing field name in '{line}'"))),
        };
        let name_end = rest
            .find(|c: char| c.is_whitespace() || c == '=')
            .unwrap_or(rest.len());
        let fname = &rest[..name_end];
        let after = rest[name_end..].trim_start();
        let (base, array) = parse_type(ty_tok, pkg).map_err(err)?;
        if let Some(value) = after.strip_prefix('=') {
            let BaseType::Prim(p) = base else {
                return Err(err("constants must be primitive".into()));
            };
            if array.is_array() {
                return Err(err("array constants are not supported".into()));
            }
            // String constants keep everything after '=' (rosidl semantics:
            // the comment has already been removed).
            let value = if p.is_string() {
                value.trim().to_string()
            } else {
                value.trim().to_string()
            };
            constants.push(ConstantDef {
                name: fname.to_string(),
                ty: p,
                value,
            });
        } else {
            if fname.is_empty() {
                return Err(err("missing field name".into()));
            }
            let default = if after.is_empty() {
                None
            } else {
                Some(after.to_string())
            };
            fields.push(FieldDef {
                name: fname.to_string(),
                base,
                array,
                default,
                written_type: ty_tok.to_string(),
            });
        }
    }
    Ok(MessageDef {
        pkg: pkg.into(),
        name: name.into(),
        fields,
        constants,
        text: text.to_string(),
    })
}

/// Split interface text into `---`-separated sections.
pub fn split_sections(text: &str) -> Vec<String> {
    let mut sections = vec![String::new()];
    for line in text.split_inclusive('\n') {
        if line.trim() == "---" {
            sections.push(String::new());
        } else {
            sections.last_mut().unwrap().push_str(line);
        }
    }
    sections
}

/// Parsed service: (request, response).
#[derive(Debug, Clone)]
pub struct ServiceDef {
    pub request: MessageDef,
    pub response: MessageDef,
}

/// Parsed action: (goal, result, feedback).
#[derive(Debug, Clone)]
pub struct ActionDef {
    pub goal: MessageDef,
    pub result: MessageDef,
    pub feedback: MessageDef,
}

pub fn parse_service(pkg: &str, name: &str, text: &str) -> Result<ServiceDef, ParseError> {
    let s = split_sections(text);
    if s.len() != 2 {
        return Err(ParseError::Sections(format!("{pkg}/srv/{name}"), 2, s.len()));
    }
    Ok(ServiceDef {
        request: parse_message(pkg, &format!("{name}_Request"), &s[0])?,
        response: parse_message(pkg, &format!("{name}_Response"), &s[1])?,
    })
}

pub fn parse_action(pkg: &str, name: &str, text: &str) -> Result<ActionDef, ParseError> {
    let s = split_sections(text);
    if s.len() != 3 {
        return Err(ParseError::Sections(format!("{pkg}/action/{name}"), 3, s.len()));
    }
    Ok(ActionDef {
        goal: parse_message(pkg, &format!("{name}_Goal"), &s[0])?,
        result: parse_message(pkg, &format!("{name}_Result"), &s[1])?,
        feedback: parse_message(pkg, &format!("{name}_Feedback"), &s[2])?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_fields_constants_defaults() {
        let txt = "# comment\nuint8 DEBUG=10 # dbg\nstring NAME=\"a # b\"\nstd_msgs/Header header\nint32[] data\nfloat64[3] xyz [1.0, 2.0, 3.0]\nstring<=5[<=3] names\nPoint p\nstring s \"hi # there\"\n";
        let m = parse_message("geometry_msgs", "X", txt).unwrap();
        assert_eq!(m.constants.len(), 2);
        assert_eq!(m.constants[0].value, "10");
        assert_eq!(m.constants[1].value, "\"a # b\"");
        assert_eq!(m.fields.len(), 6);
        assert_eq!(m.fields[1].array, ArrayKind::Unbounded);
        assert_eq!(m.fields[2].array, ArrayKind::Fixed(3));
        assert_eq!(m.fields[2].default.as_deref(), Some("[1.0, 2.0, 3.0]"));
        assert_eq!(m.fields[3].base, BaseType::Prim(Primitive::String(Some(5))));
        assert_eq!(m.fields[3].array, ArrayKind::Bounded(3));
        assert_eq!(
            m.fields[4].base,
            BaseType::Named {
                pkg: "geometry_msgs".into(),
                name: "Point".into()
            }
        );
        assert_eq!(m.fields[5].default.as_deref(), Some("\"hi # there\""));
    }

    #[test]
    fn parses_service_sections() {
        let s = parse_service("example_interfaces", "AddTwoInts", "int64 a\nint64 b\n---\nint64 sum\n").unwrap();
        assert_eq!(s.request.fields.len(), 2);
        assert_eq!(s.response.name, "AddTwoInts_Response");
    }
}
