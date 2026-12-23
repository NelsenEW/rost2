//! Minimal DER encoding/decoding, base64 and PEM: just what the keystore's
//! X.509 certificates and CMS (PKCS#7) signatures need.

use anyhow::{Result, bail};

pub fn tlv(tag: u8, content: &[u8]) -> Vec<u8> {
    let mut out = vec![tag];
    let n = content.len();
    if n < 0x80 {
        out.push(n as u8);
    } else {
        let bytes: Vec<u8> = n.to_be_bytes().iter().copied().skip_while(|b| *b == 0).collect();
        out.push(0x80 | bytes.len() as u8);
        out.extend(bytes);
    }
    out.extend_from_slice(content);
    out
}

pub fn seq(items: &[Vec<u8>]) -> Vec<u8> {
    tlv(0x30, &items.concat())
}

/// DER `SET OF`: elements sorted by their encodings.
pub fn set(items: &[Vec<u8>]) -> Vec<u8> {
    let mut v = items.to_vec();
    v.sort();
    tlv(0x31, &v.concat())
}

/// Encode a dotted OID.
pub fn oid(dotted: &str) -> Vec<u8> {
    let arcs: Vec<u64> = dotted.split('.').map(|a| a.parse().unwrap_or(0)).collect();
    let mut body = vec![];
    let mut push = |mut v: u64| {
        let mut tmp = vec![(v & 0x7f) as u8];
        v >>= 7;
        while v > 0 {
            tmp.push(0x80 | (v & 0x7f) as u8);
            v >>= 7;
        }
        tmp.reverse();
        body.extend(tmp);
    };
    push(arcs[0] * 40 + arcs.get(1).copied().unwrap_or(0));
    for a in arcs.iter().skip(2) {
        push(*a);
    }
    tlv(0x06, &body)
}

/// Unsigned big-endian integer.
pub fn uint(be: &[u8]) -> Vec<u8> {
    let mut b: Vec<u8> = be.iter().copied().skip_while(|x| *x == 0).collect();
    if b.is_empty() || b[0] & 0x80 != 0 {
        b.insert(0, 0);
    }
    tlv(0x02, &b)
}

pub fn small_int(v: u8) -> Vec<u8> {
    uint(&[v])
}

pub fn null() -> Vec<u8> {
    vec![0x05, 0x00]
}

pub fn boolean(v: bool) -> Vec<u8> {
    vec![0x01, 0x01, if v { 0xff } else { 0x00 }]
}

pub fn octets(b: &[u8]) -> Vec<u8> {
    tlv(0x04, b)
}

pub fn bitstring(b: &[u8]) -> Vec<u8> {
    let mut c = vec![0u8];
    c.extend_from_slice(b);
    tlv(0x03, &c)
}

pub fn utf8(s: &str) -> Vec<u8> {
    tlv(0x0c, s.as_bytes())
}

/// Explicit/constructed context tag `[n]`.
pub fn ctx(n: u8, content: &[u8]) -> Vec<u8> {
    tlv(0xa0 | n, content)
}

/// One decoded TLV.
#[derive(Debug, Clone, Copy)]
pub struct Tlv<'a> {
    pub tag: u8,
    pub content: &'a [u8],
    pub raw: &'a [u8],
}

/// Read the TLV at the start of `b`; returns it and the rest.
pub fn read(b: &[u8]) -> Result<(Tlv<'_>, &[u8])> {
    if b.len() < 2 {
        bail!("truncated DER");
    }
    let tag = b[0];
    let (len, hdr) = if b[1] < 0x80 {
        (b[1] as usize, 2)
    } else {
        let n = (b[1] & 0x7f) as usize;
        if n == 0 || n > 4 || b.len() < 2 + n {
            bail!("bad DER length");
        }
        (b[2..2 + n].iter().fold(0usize, |a, x| (a << 8) | *x as usize), 2 + n)
    };
    if b.len() < hdr + len {
        bail!("truncated DER");
    }
    Ok((Tlv { tag, content: &b[hdr..hdr + len], raw: &b[..hdr + len] }, &b[hdr + len..]))
}

/// All TLVs inside `content`.
pub fn children(mut content: &[u8]) -> Result<Vec<Tlv<'_>>> {
    let mut out = vec![];
    while !content.is_empty() {
        let (t, rest) = read(content)?;
        out.push(t);
        content = rest;
    }
    Ok(out)
}

const B64: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

pub fn base64(data: &[u8]) -> String {
    let mut out = String::new();
    for ch in data.chunks(3) {
        let b = [ch[0], *ch.get(1).unwrap_or(&0), *ch.get(2).unwrap_or(&0)];
        let n = ((b[0] as u32) << 16) | ((b[1] as u32) << 8) | b[2] as u32;
        for i in 0..4 {
            if i <= ch.len() {
                out.push(B64[((n >> (18 - 6 * i)) & 63) as usize] as char);
            } else {
                out.push('=');
            }
        }
    }
    out
}

pub fn unbase64(s: &str) -> Result<Vec<u8>> {
    let mut out = vec![];
    let mut acc = 0u32;
    let mut bits = 0;
    for c in s.bytes() {
        let v = match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            b'=' => break,
            c if c.is_ascii_whitespace() => continue,
            _ => bail!("invalid base64"),
        };
        acc = (acc << 6) | v as u32;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((acc >> bits) as u8);
        }
    }
    Ok(out)
}

/// Base64 split into 64-column lines joined by `eol` (no trailing eol).
pub fn base64_lines(data: &[u8], eol: &str) -> String {
    let b = base64(data);
    b.as_bytes().chunks(64).map(|c| std::str::from_utf8(c).unwrap_or("")).collect::<Vec<_>>().join(eol)
}

pub fn pem(label: &str, der: &[u8]) -> String {
    format!("-----BEGIN {label}-----\n{}\n-----END {label}-----\n", base64_lines(der, "\n"))
}

/// First PEM block with `label` in `text`.
pub fn unpem(text: &str, label: &str) -> Result<Vec<u8>> {
    let begin = format!("-----BEGIN {label}-----");
    let end = format!("-----END {label}-----");
    let Some(i) = text.find(&begin) else { bail!("no {label} PEM block") };
    let rest = &text[i + begin.len()..];
    let Some(j) = rest.find(&end) else { bail!("unterminated {label} PEM block") };
    unbase64(&rest[..j])
}

/// Days since 1970-01-01 → (year, month, day) (proleptic Gregorian).
pub fn civil(days: i64) -> (i64, u32, u32) {
    let z = days + 719468;
    let era = z.div_euclid(146097);
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// (year, month, day) → days since 1970-01-01.
#[cfg(test)]
pub fn days_from_civil(y: i64, m: u32, d: u32) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = if m > 2 { m - 3 } else { m + 9 } as i64;
    let doy = (153 * mp + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

/// Broken-down UTC time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Utc {
    pub y: i64,
    pub mo: u32,
    pub d: u32,
    pub h: u32,
    pub mi: u32,
    pub s: u32,
}

impl Utc {
    pub fn from_unix(t: i64) -> Utc {
        let (y, mo, d) = civil(t.div_euclid(86400));
        let r = t.rem_euclid(86400);
        Utc { y, mo, d, h: (r / 3600) as u32, mi: (r % 3600 / 60) as u32, s: (r % 60) as u32 }
    }
    pub fn now() -> i64 {
        std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs() as i64).unwrap_or(0)
    }
    /// Python `datetime.isoformat()` of a UTC-aware datetime (second precision).
    pub fn iso(&self) -> String {
        format!("{:04}-{:02}-{:02}T{:02}:{:02}:{:02}+00:00", self.y, self.mo, self.d, self.h, self.mi, self.s)
    }
    /// RFC 5280 time: UTCTime before 2050, GeneralizedTime after.
    pub fn der(&self) -> Vec<u8> {
        if (1950..2050).contains(&self.y) {
            let s = format!("{:02}{:02}{:02}{:02}{:02}{:02}Z", self.y % 100, self.mo, self.d, self.h, self.mi, self.s);
            tlv(0x17, s.as_bytes())
        } else {
            let s = format!("{:04}{:02}{:02}{:02}{:02}{:02}Z", self.y, self.mo, self.d, self.h, self.mi, self.s);
            tlv(0x18, s.as_bytes())
        }
    }
    pub fn parse_der(t: &Tlv) -> Result<Utc> {
        let s = std::str::from_utf8(t.content)?;
        let digits = |r: std::ops::Range<usize>| -> Result<u32> { Ok(s.get(r).unwrap_or("x").parse()?) };
        let (y, off) = match t.tag {
            0x17 => {
                let yy = digits(0..2)? as i64;
                (if yy >= 50 { 1900 + yy } else { 2000 + yy }, 2)
            }
            0x18 => (digits(0..4)? as i64, 4),
            _ => bail!("not a time"),
        };
        Ok(Utc {
            y,
            mo: digits(off..off + 2)?,
            d: digits(off + 2..off + 4)?,
            h: digits(off + 4..off + 6)?,
            mi: digits(off + 6..off + 8)?,
            s: digits(off + 8..off + 10)?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encodings() {
        assert_eq!(oid("1.2.840.10045.4.3.2"), vec![0x06, 0x08, 0x2a, 0x86, 0x48, 0xce, 0x3d, 0x04, 0x03, 0x02]);
        assert_eq!(uint(&[0x00, 0x80]), vec![0x02, 0x02, 0x00, 0x80]);
        assert_eq!(base64(b"ab"), "YWI=");
        assert_eq!(unbase64("YWJj\nZA==").unwrap(), b"abcd");
        assert_eq!(tlv(0x04, &[0u8; 200])[..3], [0x04, 0x81, 200]);
        let t = Utc::from_unix(1_796_400_000);
        assert_eq!(days_from_civil(t.y, t.mo, t.d) * 86400 + (t.h * 3600 + t.mi * 60 + t.s) as i64, 1_796_400_000);
        let der = t.der();
        assert_eq!(Utc::parse_der(&read(&der).unwrap().0).unwrap(), t);
    }
}
