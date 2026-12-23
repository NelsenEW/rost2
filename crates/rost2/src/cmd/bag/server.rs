//! Hand-rolled CDR for the bag control services' tiny message types.

use rost2_core::cdr::ENCAPSULATION_LEN;

// ---- CDR helpers for the control service types (XCDR1 little endian) ---------

pub struct Cdr(Vec<u8>);

impl Cdr {
    pub fn new() -> Cdr {
        Cdr(vec![0, 1, 0, 0])
    }
    fn align(&mut self, n: usize) {
        while (self.0.len() - ENCAPSULATION_LEN) % n != 0 {
            self.0.push(0);
        }
    }
    pub fn u8(mut self, v: u8) -> Cdr {
        self.0.push(v);
        self
    }
    pub fn bool(self, v: bool) -> Cdr {
        self.u8(v as u8)
    }
    pub fn i32(mut self, v: i32) -> Cdr {
        self.align(4);
        self.0.extend_from_slice(&v.to_le_bytes());
        self
    }
    pub fn u32(mut self, v: u32) -> Cdr {
        self.align(4);
        self.0.extend_from_slice(&v.to_le_bytes());
        self
    }
    pub fn u64(mut self, v: u64) -> Cdr {
        self.align(8);
        self.0.extend_from_slice(&v.to_le_bytes());
        self
    }
    pub fn f64(mut self, v: f64) -> Cdr {
        self.align(8);
        self.0.extend_from_slice(&v.to_le_bytes());
        self
    }
    pub fn string(mut self, s: &str) -> Cdr {
        self = self.u32(s.len() as u32 + 1);
        self.0.extend_from_slice(s.as_bytes());
        self.0.push(0);
        self
    }
    /// An empty struct (`uint8 structure_needs_at_least_one_member`).
    pub fn empty() -> Vec<u8> {
        Cdr::new().u8(0).finish()
    }
    pub fn finish(mut self) -> Vec<u8> {
        while (self.0.len() - ENCAPSULATION_LEN) % 4 != 0 {
            self.0.push(0);
        }
        self.0
    }
}

/// Reads primitives from a request payload (either byte order, XCDR1/2).
pub struct CdrIn<'a> {
    b: &'a [u8],
    pos: usize,
    le: bool,
    max_align: usize,
}

impl<'a> CdrIn<'a> {
    pub fn new(payload: &'a [u8]) -> CdrIn<'a> {
        let le = payload.get(1).is_some_and(|b| b & 1 == 1);
        let max_align = if payload.get(1).is_some_and(|b| *b >= 0x06) { 4 } else { 8 };
        CdrIn { b: payload.get(ENCAPSULATION_LEN..).unwrap_or(&[]), pos: 0, le, max_align }
    }
    fn take<const N: usize>(&mut self) -> Option<[u8; N]> {
        let a = N.min(self.max_align);
        self.pos = self.pos.div_ceil(a) * a;
        let v: [u8; N] = self.b.get(self.pos..self.pos + N)?.try_into().ok()?;
        self.pos += N;
        Some(v)
    }
    pub fn i32(&mut self) -> Option<i32> {
        let v = self.take::<4>()?;
        Some(if self.le { i32::from_le_bytes(v) } else { i32::from_be_bytes(v) })
    }
    pub fn u32(&mut self) -> Option<u32> {
        let v = self.take::<4>()?;
        Some(if self.le { u32::from_le_bytes(v) } else { u32::from_be_bytes(v) })
    }
    pub fn u64(&mut self) -> Option<u64> {
        let v = self.take::<8>()?;
        Some(if self.le { u64::from_le_bytes(v) } else { u64::from_be_bytes(v) })
    }
    pub fn f64(&mut self) -> Option<f64> {
        let v = self.take::<8>()?;
        Some(if self.le { f64::from_le_bytes(v) } else { f64::from_be_bytes(v) })
    }
    pub fn string(&mut self) -> Option<String> {
        let n = self.u32()? as usize;
        let s = self.b.get(self.pos..self.pos + n)?;
        self.pos += n;
        Some(String::from_utf8_lossy(s.strip_suffix(&[0]).unwrap_or(s)).into_owned())
    }
    /// builtin_interfaces/Time or Duration as nanoseconds.
    pub fn time_ns(&mut self) -> Option<i64> {
        let s = self.i32()? as i64;
        let n = self.u32()? as i64;
        Some(s * 1_000_000_000 + n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cdr_roundtrip() {
        let p = Cdr::new().i32(3).u32(5).finish();
        let mut r = CdrIn::new(&p);
        assert_eq!(r.time_ns(), Some(3_000_000_005));
        let p = Cdr::new().bool(true).f64(2.5).finish();
        assert_eq!(p.len(), 4 + 16);
        let p = Cdr::new().f64(1.5).finish();
        assert_eq!(CdrIn::new(&p).f64(), Some(1.5));
        assert_eq!(Cdr::empty(), vec![0, 1, 0, 0, 0, 0, 0, 0]);
    }
}
