//! Per-message attachment and entity GIDs.
//!
//! Adapted from ros2-client 0.12.1 `zenoh_backend/{attachment,gid}.rs`
//! (Apache-2.0). rmw_zenoh_cpp (`attachment_helpers.cpp`) attaches to every
//! publication, request and reply, serialized with the zenoh-ext serializer:
//!
//! ```text
//! | sequence number: i64 LE | source timestamp ns: i64 LE | len = 16 (varint) | source gid: 16 B |
//! ```

/// RMW GID size (`RMW_GID_STORAGE_SIZE`).
pub const GID_LEN: usize = 16;
const I64_LEN: usize = 8;
/// zenoh-ext serializes a `[u8; 16]` with a LEB128 length prefix; 16 fits
/// in one byte.
const GID_LEN_PREFIX: u8 = GID_LEN as u8;
pub const ATTACHMENT_LEN: usize = 2 * I64_LEN + 1 + GID_LEN;

pub type Gid = [u8; GID_LEN];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Attachment {
    pub sequence_number: i64,
    pub source_timestamp: i64,
    pub source_gid: Gid,
}

impl Attachment {
    pub fn encode(&self) -> Vec<u8> {
        let mut v = Vec::with_capacity(ATTACHMENT_LEN);
        v.extend_from_slice(&self.sequence_number.to_le_bytes());
        v.extend_from_slice(&self.source_timestamp.to_le_bytes());
        v.push(GID_LEN_PREFIX);
        v.extend_from_slice(&self.source_gid);
        v
    }

    pub fn decode(b: &[u8]) -> Option<Attachment> {
        if b.len() < ATTACHMENT_LEN || b[2 * I64_LEN] != GID_LEN_PREFIX {
            return None;
        }
        let gid_at = 2 * I64_LEN + 1;
        Some(Attachment {
            sequence_number: i64::from_le_bytes(b[..I64_LEN].try_into().ok()?),
            source_timestamp: i64::from_le_bytes(b[I64_LEN..2 * I64_LEN].try_into().ok()?),
            source_gid: b[gid_at..gid_at + GID_LEN].try_into().ok()?,
        })
    }
}

/// An entity's GID: the 128-bit XXH3 of its liveliness token key, as
/// `low64 LE ‖ high64 LE` (rmw_zenoh_cpp `liveliness_utils.cpp`, `Entity::Entity`).
pub fn gid_from_token(key: &str) -> Gid {
    xxhash_rust::xxh3::xxh3_128(key.as_bytes()).to_le_bytes()
}

/// Wall-clock time in nanoseconds since the UNIX epoch.
pub fn now_nanos() -> i64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_nanos() as i64).unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip() {
        let a = Attachment { sequence_number: 7, source_timestamp: -3, source_gid: [9; GID_LEN] };
        let b = a.encode();
        assert_eq!(b.len(), 33);
        assert_eq!(b[16], 0x10);
        assert_eq!(Attachment::decode(&b), Some(a));
        assert_eq!(Attachment::decode(&b[..20]), None);
    }
}
