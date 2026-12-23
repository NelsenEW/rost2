//! Port of the parts of numpy's `array2string` used by rclpy for fixed-size
//! numeric array fields (`repr(np.ndarray)` / `str(np.ndarray)` with default
//! print options: precision 8, floatmode 'maxprec', linewidth 75).

use crate::value::Array;

fn shortest_digits_f64(x: f64) -> (String, i32) {
    let s = format!("{:e}", x.abs());
    let (m, e) = s.split_once('e').unwrap();
    (m.replace('.', ""), e.parse().unwrap())
}

fn shortest_digits_f32(x: f32) -> (String, i32) {
    let s = format!("{:e}", x.abs());
    let (m, e) = s.split_once('e').unwrap();
    (m.replace('.', ""), e.parse().unwrap())
}

/// Positional, unique, at most `prec` fractional digits, trim='.'.
fn positional(x: f64, is_f32: bool, prec: usize) -> String {
    let (digits, exp) = if is_f32 { shortest_digits_f32(x as f32) } else { shortest_digits_f64(x) };
    let frac_len = (digits.len() as i32 - 1 - exp).max(0) as usize;
    let body = if frac_len > prec {
        let s = format!("{:.*}", prec, x.abs());
        let s = s.trim_end_matches('0').to_string();
        if s.ends_with('.') { s } else { s }
    } else {
        let n = digits.len() as i32;
        let point = exp + 1;
        if point <= 0 {
            format!("0.{}{}", "0".repeat((-point) as usize), digits)
        } else if point >= n {
            format!("{}{}.", digits, "0".repeat((point - n) as usize))
        } else {
            format!("{}.{}", &digits[..point as usize], &digits[point as usize..])
        }
    };
    let body = if body.contains('.') { body } else { format!("{body}.") };
    if x.is_sign_negative() { format!("-{body}") } else { body }
}

/// Scientific, unique, trim='.' → (mantissa, exponent string).
fn scientific(x: f64, is_f32: bool, prec: usize) -> (String, i32) {
    let (mut digits, mut exp) = if is_f32 { shortest_digits_f32(x as f32) } else { shortest_digits_f64(x) };
    if digits.len() > prec + 1 {
        let s = format!("{:.*e}", prec, x.abs());
        let (m, e) = s.split_once('e').unwrap();
        digits = m.replace('.', "").trim_end_matches('0').to_string();
        if digits.is_empty() {
            digits = "0".into();
        }
        exp = e.parse().unwrap();
    }
    let (first, rest) = digits.split_at(1);
    let m = format!("{}{}.{}", if x.is_sign_negative() { "-" } else { "" }, first, rest);
    (m, exp)
}

struct FloatFmt {
    exp: bool,
    pad_left: usize,
    pad_right: usize,
    precision: usize,
    exp_size: usize,
    is_f32: bool,
}

impl FloatFmt {
    fn new(vals: &[f64], is_f32: bool) -> Self {
        let finite: Vec<f64> = vals.iter().copied().filter(|v| v.is_finite()).collect();
        let nz: Vec<f64> = finite.iter().map(|v| v.abs()).filter(|v| *v != 0.0).collect();
        let mut exp = false;
        if !nz.is_empty() {
            let max = nz.iter().cloned().fold(f64::MIN, f64::max);
            let min = nz.iter().cloned().fold(f64::MAX, f64::min);
            if max >= 1e8 || min < 0.0001 || max / min > 1000.0 {
                exp = true;
            }
        }
        let mut f = FloatFmt { exp, pad_left: 0, pad_right: 0, precision: 8, exp_size: 0, is_f32 };
        if finite.is_empty() {
            f.pad_left = 0;
            f.pad_right = 0;
        } else if exp {
            let parts: Vec<(String, i32)> = finite.iter().map(|x| scientific(*x, is_f32, 8)).collect();
            f.precision = parts.iter().map(|(m, _)| m.split_once('.').unwrap().1.len()).max().unwrap();
            f.exp_size = parts.iter().map(|(_, e)| format!("{:02}", e.abs()).len()).max().unwrap();
            f.pad_left = parts.iter().map(|(m, _)| m.split_once('.').unwrap().0.len()).max().unwrap();
            f.pad_right = f.exp_size + 2 + f.precision;
        } else {
            let strs: Vec<String> = finite.iter().map(|x| positional(*x, is_f32, 8)).collect();
            f.pad_left = strs.iter().map(|s| s.split_once('.').unwrap().0.len()).max().unwrap();
            f.pad_right = strs.iter().map(|s| s.split_once('.').unwrap().1.len()).max().unwrap();
        }
        if finite.len() != vals.len() {
            let neginf = vals.iter().any(|v| v.is_infinite() && *v < 0.0) as usize;
            let offset = f.pad_right + 1;
            f.pad_left = f.pad_left.max(3usize.saturating_sub(offset)).max((3 + neginf).saturating_sub(offset));
        }
        f
    }

    fn fmt(&self, x: f64) -> String {
        if !x.is_finite() {
            let ret = if x.is_nan() { "nan".to_string() } else if x < 0.0 { "-inf".into() } else { "inf".into() };
            let w = self.pad_left + self.pad_right + 1;
            return format!("{:>w$}", ret, w = w);
        }
        if self.exp {
            // min_digits == precision: numpy prints the exact binary value's
            // digits up to `precision`, not zero padding.
            let s = format!("{:.*e}", self.precision, x);
            let (m, e) = s.split_once('e').unwrap();
            let e: i32 = e.parse().unwrap();
            let (ip, fp) = m.split_once('.').map(|(a, b)| (a.to_string(), b.to_string())).unwrap_or((m.to_string(), String::new()));
            let es = format!("{}{:0>w$}", if e < 0 { '-' } else { '+' }, e.abs(), w = self.exp_size);
            format!("{:>pl$}.{}e{}", ip, fp, es, pl = self.pad_left)
        } else {
            let s = positional(x, self.is_f32, self.precision);
            let (ip, fp) = s.split_once('.').unwrap();
            format!("{:>pl$}.{:<pr$}", ip, fp, pl = self.pad_left, pr = self.pad_right)
        }
    }
}

fn words(a: &Array) -> Option<(Vec<String>, Option<&'static str>)> {
    macro_rules! ints {
        ($v:expr, $dt:expr) => {{
            let w = $v.iter().map(|x| x.to_string().len()).max().unwrap_or(0);
            ($v.iter().map(|x| format!("{:>w$}", x, w = w)).collect(), $dt)
        }};
    }
    Some(match a {
        Array::F64(v) => {
            let f = FloatFmt::new(v, false);
            (v.iter().map(|x| f.fmt(*x)).collect(), None)
        }
        Array::F32(v) => {
            let d: Vec<f64> = v.iter().map(|x| *x as f64).collect();
            let f = FloatFmt::new(&d, true);
            (d.iter().map(|x| f.fmt(*x)).collect(), Some("float32"))
        }
        Array::I64(v) => ints!(v, None),
        Array::I8(v) => ints!(v, Some("int8")),
        Array::U8(v) | Array::Char(v) => ints!(v, Some("uint8")),
        Array::I16(v) => ints!(v, Some("int16")),
        Array::U16(v) => ints!(v, Some("uint16")),
        Array::I32(v) => ints!(v, Some("int32")),
        Array::U32(v) => ints!(v, Some("uint32")),
        Array::U64(v) => ints!(v, Some("uint64")),
        _ => return None,
    })
}

fn format_array(words: &[String], sep: &str, line_width: usize, next_line_prefix: &str) -> String {
    let mut s = String::new();
    let hanging = next_line_prefix;
    let mut line = hanging.to_string();
    let elem_width = line_width - sep.trim_end().len().max(1);
    let n = words.len();
    for (i, w) in words.iter().enumerate() {
        let mut needs_wrap = line.len() + w.len() > elem_width;
        if line.len() <= hanging.len() {
            needs_wrap = false;
        }
        if needs_wrap {
            s.push_str(line.trim_end());
            s.push('\n');
            line = hanging.to_string();
        }
        line.push_str(w);
        if i + 1 != n {
            line.push_str(sep);
        }
    }
    s.push_str(&line);
    format!("[{}]", &s[hanging.len()..])
}

/// `repr(np.array(...))`.
pub fn array_repr(a: &Array) -> String {
    let Some((w, dtype)) = words(a) else {
        return format!("{a:?}");
    };
    let suffix = if dtype.is_some() { "," } else { ")" };
    let lst = if w.is_empty() {
        "[]".to_string()
    } else {
        format_array(&w, ", ", 75 - suffix.len(), "       ")
    };
    let arr_str = format!("array({lst}{suffix}");
    match dtype {
        None => arr_str,
        Some(dt) => {
            let dtype_str = format!("dtype={dt})");
            let last = arr_str.len() - arr_str.rfind('\n').map(|i| i + 1).unwrap_or(0);
            let spacer = if last + dtype_str.len() + 1 > 75 { "\n      ".to_string() } else { " ".to_string() };
            format!("{arr_str}{spacer}{dtype_str}")
        }
    }
}

/// `str(np.array(...))`.
pub fn array_str(a: &Array) -> String {
    match words(a) {
        Some((w, _)) if !w.is_empty() => format_array(&w, " ", 75, " "),
        Some(_) => "[]".into(),
        None => format!("{a:?}"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zeros_and_mixed() {
        assert_eq!(array_repr(&Array::F64(vec![0.0; 9])), "array([0., 0., 0., 0., 0., 0., 0., 0., 0.])");
        assert_eq!(array_repr(&Array::F64(vec![0.1, 0.25])), "array([0.1 , 0.25])");
        assert_eq!(array_repr(&Array::U8(vec![1, 20])), "array([ 1, 20], dtype=uint8)");
        assert_eq!(array_str(&Array::F64(vec![0.0, 1.0])), "[0. 1.]");
    }
}
