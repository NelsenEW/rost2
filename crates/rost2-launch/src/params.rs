//! Node parameters (`launch_ros.utilities.normalize_parameters` /
//! `evaluate_parameters`, `parameter_descriptions`).

use crate::action::Typed;
use crate::context::LaunchContext;
use crate::subst::{Subs, perform};
use crate::val::{Val, yaml_dump, yaml_load};
use crate::{LaunchError, Result, fail};

/// Value types for `ParameterValue(value_type=...)` / XML `type="..."`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum VType {
    Str,
    Bool,
    Int,
    Float,
    ListStr,
    ListBool,
    ListInt,
    ListFloat,
}

impl VType {
    pub fn from_identifier(s: &str) -> Result<Option<VType>> {
        Ok(Some(match s {
            "str" => VType::Str,
            "bool" => VType::Bool,
            "int" => VType::Int,
            "float" => VType::Float,
            "list_of_str" => VType::ListStr,
            "list_of_bool" => VType::ListBool,
            "list_of_int" => VType::ListInt,
            "list_of_float" => VType::ListFloat,
            "yaml" => return Ok(None),
            _ => fail!("Got invalid type identifier '{}'", s),
        }))
    }
    fn scalar(self) -> (VType, bool) {
        match self {
            VType::ListStr => (VType::Str, true),
            VType::ListBool => (VType::Bool, true),
            VType::ListInt => (VType::Int, true),
            VType::ListFloat => (VType::Float, true),
            s => (s, false),
        }
    }
    pub fn py_name(self) -> &'static str {
        match self {
            VType::Str => "<class 'str'>",
            VType::Bool => "<class 'bool'>",
            VType::Int => "<class 'int'>",
            VType::Float => "<class 'float'>",
            VType::ListStr => "typing.List[str]",
            VType::ListBool => "typing.List[bool]",
            VType::ListInt => "typing.List[int]",
            VType::ListFloat => "typing.List[float]",
        }
    }
}

/// A normalized parameter value (`normalize_parameter_dict` output).
#[derive(Clone, Debug)]
pub enum PValue {
    /// tuple of substitutions, evaluated with yaml rules
    Subs(Subs),
    /// bool/int/float/bytes literal
    Lit(Val),
    /// uniform tuple of literals (ints, floats, bools)
    Seq(Vec<Val>),
    /// tuple of substitution lists, each yaml-evaluated
    SubsSeq(Vec<Subs>),
    /// `ParameterValue(value, value_type=...)`
    Desc { value: Typed, vtype: Option<VType> },
}

#[derive(Clone, Debug)]
pub enum ParamEntry {
    Dict(Vec<(Subs, PValue)>),
    /// `cache`: a `ParameterFile` evaluates once (shared by every node using it).
    File { path: Subs, allow_substs: Typed, cache: Option<std::rc::Rc<std::cell::RefCell<Option<String>>>> },
    /// `launch_ros.parameter_descriptions.Parameter(name, value, value_type)`
    Rule { name: Subs, value: Typed, vtype: Option<VType> },
}

/// Evaluated parameter set (`evaluate_parameters` output).
pub enum Evaluated {
    Dict(Vec<(String, Val)>),
    File(String),
    Rule(String, Val),
}

/// `coerce_to_type(value, data_type)` for a performed substitution.
pub fn coerce(value: &str, vtype: Option<VType>, can_be_str: bool) -> Result<Val> {
    let convert_as_yaml = |v: &str, err: &str| -> Result<Val> {
        if v.is_empty() {
            return Ok(Val::Str(String::new()));
        }
        match yaml_load(v) {
            Ok(out) => {
                if !is_valid_type(&out, can_be_str) {
                    fail!("{}: output type is not allowed, got <class '{}'>", err, out.type_name());
                }
                Ok(out)
            }
            Err(e) => {
                if can_be_str {
                    return Ok(Val::Str(v.to_string()));
                }
                fail!("{}: yaml.safe_load() failed\n{}", err, e)
            }
        }
    };
    let Some(t) = vtype else {
        return convert_as_yaml(value, &format!("Failed to convert '{value}' using yaml rules"));
    };
    let (st, is_list) = t.scalar();
    if is_list {
        let err = format!("Cannot convert value '{value}' to a list of '{}'", st.py_name());
        let out = convert_as_yaml(value, &err)?;
        let Val::List(items) = &out else { fail!("{}", err) };
        if !items.iter().all(|x| is_instance(x, st) || (can_be_str && matches!(x, Val::Str(_)))) {
            fail!("{}, got {}", err, out.py_repr());
        }
        return Ok(out);
    }
    match st {
        VType::Str => Ok(Val::Str(value.to_string())),
        VType::Int => match crate::subst::py_int(value) {
            Some(i) => Ok(Val::Int(i)),
            None if can_be_str => Ok(Val::Str(value.into())),
            None => fail!("invalid literal for int() with base 10: {}", Val::Str(value.into()).py_repr()),
        },
        VType::Float => match crate::subst::py_float(value) {
            Some(f) => Ok(Val::Float(f)),
            None if can_be_str => Ok(Val::Str(value.into())),
            None => fail!("could not convert string to float: {}", Val::Str(value.into()).py_repr()),
        },
        VType::Bool => {
            let v = match value {
                "1" => "true",
                "0" => "false",
                o => o,
            };
            let out = convert_as_yaml(v, &format!("Failed to convert '{v}' to '<class 'bool'>'"))?;
            match out {
                Val::Bool(_) => Ok(out),
                Val::Str(_) if can_be_str => Ok(out),
                _ => fail!("Cannot convert value '{}' to '<class 'bool'>'", v),
            }
        }
        _ => unreachable!(),
    }
}

fn is_instance(v: &Val, t: VType) -> bool {
    match (v, t) {
        (Val::Str(_), VType::Str) => true,
        (Val::Bool(_), VType::Bool) => true,
        // bool is a subclass of int in Python
        (Val::Int(_) | Val::Bool(_), VType::Int) => true,
        (Val::Float(_), VType::Float) => true,
        _ => false,
    }
}

/// `is_instance_of_valid_type`.
fn is_valid_type(v: &Val, can_be_str: bool) -> bool {
    match v {
        Val::List(items) => {
            if items.is_empty() {
                return true;
            }
            let member = items.iter().find(|x| !matches!(x, Val::Str(_))).unwrap_or(&items[0]);
            if !member.is_scalar() {
                return false;
            }
            let same = |x: &Val| std::mem::discriminant(x) == std::mem::discriminant(member) || (member_is_int(member) && matches!(x, Val::Bool(_)));
            items.iter().all(|x| same(x) || (can_be_str && matches!(x, Val::Str(_))))
        }
        v => v.is_scalar(),
    }
}

fn member_is_int(v: &Val) -> bool {
    matches!(v, Val::Int(_))
}

/// `perform_typed_substitution(context, value, data_type)`.
pub fn perform_typed(ctx: &mut LaunchContext, value: &Typed, vtype: Option<VType>) -> Result<Val> {
    match value {
        Typed::Lit(v) => {
            if let Some(t) = vtype {
                let ok = match t.scalar() {
                    (st, false) => is_instance(v, st),
                    (st, true) => matches!(v, Val::List(l) if l.iter().all(|x| is_instance(x, st))),
                };
                if !ok {
                    fail!("value=`{}` is a scalar and not an instance of `{}`", v.py_str(), t.py_name());
                }
            }
            Ok(v.clone())
        }
        Typed::Subs(s) => {
            let v = perform(ctx, s)?;
            coerce(&v, vtype, false)
        }
        Typed::List(items) => {
            let st = match vtype {
                Some(t) => {
                    let (st, is_list) = t.scalar();
                    if !is_list {
                        fail!("The input value is a list, cannot convert it to a scalar. Got value='{}', expected type {}.", value.describe(), st.py_name());
                    }
                    Some(st)
                }
                None => None,
            };
            let mut out = vec![];
            for it in items {
                out.push(match it {
                    Typed::Subs(s) => {
                        let v = perform(ctx, s)?;
                        coerce(&v, st, false)?
                    }
                    Typed::Lit(v) => v.clone(),
                    Typed::List(_) => fail!("nested lists are not supported"),
                });
            }
            let ok = match st {
                Some(st) => out.iter().all(|x| is_instance(x, st)),
                None => is_valid_type(&Val::List(out.clone()), false),
            };
            if !ok {
                match st {
                    Some(st) => fail!("The output list does not match the expected type Got value='{}', expected type {}.", value.describe(), st.py_name()),
                    None => fail!("The output list is not uniform"),
                }
            }
            Ok(Val::List(out))
        }
    }
}

/// `perform_typed_substitution(..., bool)`.
pub fn perform_bool(ctx: &mut LaunchContext, v: &Typed) -> Result<bool> {
    match perform_typed(ctx, v, Some(VType::Bool))? {
        Val::Bool(b) => Ok(b),
        other => Ok(other.truthy()),
    }
}

pub fn perform_float(ctx: &mut LaunchContext, v: &Typed) -> Result<f64> {
    match perform_typed(ctx, v, Some(VType::Float))? {
        Val::Float(f) => Ok(f),
        Val::Int(i) => Ok(i as f64),
        other => fail!("expected float, got {}", other.py_repr()),
    }
}

fn check_sequence(items: &[Val]) -> bool {
    let Some(first) = items.first() else { return false };
    if !first.is_scalar() {
        return false;
    }
    items.iter().all(|x| std::mem::discriminant(x) == std::mem::discriminant(first) || (matches!(first, Val::Int(_)) && matches!(x, Val::Bool(_))))
}

/// `evaluate_parameter_dict`.
pub fn evaluate_dict(ctx: &mut LaunchContext, d: &[(Subs, PValue)]) -> Result<Vec<(String, Val)>> {
    let mut out: Vec<(String, Val)> = vec![];
    for (name, value) in d {
        let n = perform(ctx, name)?;
        let v = match value {
            PValue::Subs(s) if !s.is_empty() => {
                let mut ev = perform(ctx, s)?;
                if ev.is_empty() {
                    ev = "''".into();
                }
                let y = yaml_load(&ev).map_err(|_| {
                    LaunchError::msg(format!(
                        "Unable to parse the value of parameter {n} as yaml. If the parameter is meant to be a string, try wrapping it in launch_ros.parameter_descriptions.ParameterValue(value, value_type=str)"
                    ))
                })?;
                match y {
                    Val::Bool(_) | Val::Int(_) | Val::Float(_) | Val::Str(_) | Val::Bytes(_) => y,
                    Val::List(items) => {
                        if !check_sequence(&items) {
                            fail!(
                                "Expected a non-empty sequence, with items of uniform type. Allowed sequence item types are bool, int, float, str. Got inconsistent input for \"{}\"",
                                n
                            );
                        }
                        Val::Tuple(items)
                    }
                    other => fail!(
                        "Allowed value types are bytes, bool, int, float, str, Sequence[bool], Sequence[int], Sequence[float], Sequence[str]. Got {} for \"{}\". If the parameter is meant to be a string, try wrapping it in launch_ros.parameter_descriptions.ParameterValue(value, value_type=str)",
                        other.type_name(),
                        n
                    ),
                }
            }
            PValue::SubsSeq(items) if !items.is_empty() => {
                let mut vals = vec![];
                for it in items {
                    let s = perform(ctx, it)?;
                    vals.push(yaml_load(&s).map_err(LaunchError::msg)?);
                }
                if !check_sequence(&vals) {
                    fail!(
                        "Expected a non-empty sequence, with items of uniform type. Allowed sequence item types are bool, int, float, str. Got inconsistent input for \"{}\"",
                        n
                    );
                }
                Val::Tuple(vals)
            }
            PValue::Seq(items) if !items.is_empty() => Val::Tuple(items.clone()),
            PValue::Desc { value, vtype } => {
                let v = perform_typed(ctx, value, *vtype)?;
                match v {
                    Val::List(l) => Val::List(l),
                    v => v,
                }
            }
            PValue::Lit(v) => v.clone(),
            _ => fail!("given unnormalized parameters {}, ()", n),
        };
        match out.iter_mut().find(|(k, _)| *k == n) {
            Some(slot) => slot.1 = v,
            None => out.push((n, v)),
        }
    }
    Ok(out)
}

/// `evaluate_parameters` (writing temporary files for `allow_substs`).
pub fn evaluate(ctx: &mut LaunchContext, params: &[ParamEntry]) -> Result<Vec<Evaluated>> {
    let mut out = vec![];
    for p in params {
        out.push(match p {
            ParamEntry::Dict(d) => Evaluated::Dict(evaluate_dict(ctx, d)?),
            ParamEntry::File { cache: Some(c), .. } if c.borrow().is_some() => Evaluated::File(c.borrow().clone().unwrap()),
            ParamEntry::File { path, allow_substs, cache } => {
                let f = perform(ctx, path)?;
                if perform_bool(ctx, allow_substs)? {
                    let text = std::fs::read_to_string(&f).map_err(|e| LaunchError::msg(format!("[Errno 2] No such file or directory: '{f}' ({e})")))?;
                    let subs = crate::frontend::subst_parser::parse_substitution(&text)?;
                    let parsed = perform(ctx, &subs)?;
                    if yaml_load(&parsed).is_err() {
                        fail!("The substituted parameter file is not a valid yaml file");
                    }
                    let t = write_temp(&parsed)?;
                    if let Some(c) = cache {
                        *c.borrow_mut() = Some(t.clone());
                    }
                    Evaluated::File(t)
                } else {
                    if let Some(c) = cache {
                        *c.borrow_mut() = Some(f.clone());
                    }
                    Evaluated::File(f)
                }
            }
            ParamEntry::Rule { name, value, vtype } => {
                let n = perform(ctx, name)?;
                let v = perform_typed(ctx, value, *vtype)?;
                Evaluated::Rule(n, v)
            }
        });
    }
    Ok(out)
}

/// `NamedTemporaryFile(mode='w', prefix='launch_params_', delete=False)`.
pub fn write_temp(content: &str) -> Result<String> {
    let dir = std::env::var("TMPDIR").ok().filter(|d| !d.is_empty()).unwrap_or_else(|| "/tmp".into());
    const CHARS: &[u8] = b"abcdefghijklmnopqrstuvwxyz0123456789_";
    for _ in 0..100 {
        let r = crate::random_bytes::<8>();
        let suffix: String = r.iter().map(|b| CHARS[*b as usize % CHARS.len()] as char).collect();
        let path = format!("{dir}/launch_params_{suffix}");
        use std::io::Write;
        use std::os::unix::fs::OpenOptionsExt;
        match std::fs::OpenOptions::new().write(true).create_new(true).mode(0o600).open(&path) {
            Ok(mut f) => {
                f.write_all(content.as_bytes()).map_err(|e| LaunchError::msg(e.to_string()))?;
                return Ok(path);
            }
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => fail!("{}", e),
        }
    }
    fail!("No usable temporary file name found")
}

/// `Node._create_params_file_from_dict`.
pub fn params_file_from_dict(node_name: Option<&str>, params: &[(String, Val)]) -> Result<String> {
    let key = node_name.unwrap_or("/**").to_string();
    let doc = Val::Dict(vec![(
        Val::Str(key),
        Val::Dict(vec![(
            Val::Str("ros__parameters".into()),
            Val::Dict(params.iter().map(|(k, v)| (Val::Str(k.clone()), v.clone())).collect()),
        )]),
    )]);
    crate::val::register_quoted_strings();
    write_temp(&yaml_dump(&doc))
}

/// Frontend `<param name= value= type=>` value: `ParameterValue(parse_if_substitutions(value), value_type)`.
pub fn frontend_value(value: crate::frontend::AttrValue, vtype: Option<VType>) -> Result<PValue> {
    use crate::frontend::AttrValue;
    let typed = match value {
        AttrValue::Str(s) => {
            let subs = crate::frontend::subst_parser::parse_substitution(&s)?;
            match subs.as_slice() {
                [crate::subst::Subst::Text(t)] => {
                    // `get_attr(data_type=vtype)` already coerced the text; keep its typed form
                    Typed::Lit(coerce_attr(t, vtype)?)
                }
                _ => Typed::Subs(subs),
            }
        }
        AttrValue::Val(v) => typed_from_val(v)?,
        AttrValue::Entities(_) => fail!("unexpected nested entities for a parameter value"),
    };
    Ok(PValue::Desc { value: typed, vtype })
}

/// XML attributes are coerced by `get_typed_value(value, data_type, can_be_str=True)`.
pub fn coerce_attr(t: &str, vtype: Option<VType>) -> Result<Val> {
    coerce(t, vtype, true)
}

fn typed_from_val(v: Val) -> Result<Typed> {
    Ok(match v {
        Val::Str(s) => {
            let subs = crate::frontend::subst_parser::parse_substitution(&s)?;
            match subs.as_slice() {
                [crate::subst::Subst::Text(t)] => Typed::Lit(Val::Str(t.clone())),
                _ => Typed::Subs(subs),
            }
        }
        Val::List(items) => {
            let mut out = vec![];
            for it in items {
                out.push(typed_from_val(it)?);
            }
            // a list of plain literals stays a literal list
            if out.iter().all(|t| matches!(t, Typed::Lit(_))) {
                Typed::Lit(Val::List(out.into_iter().map(|t| if let Typed::Lit(v) = t { v } else { unreachable!() }).collect()))
            } else {
                Typed::List(out)
            }
        }
        other => Typed::Lit(other),
    })
}
