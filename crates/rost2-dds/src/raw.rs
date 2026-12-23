//! Raw-bytes adapters: readers yield the full serialized payload (with the
//! 4-byte encapsulation header re-attached) and writers send pre-encoded
//! payloads. All decoding/encoding happens in `rost2_core::cdr`, which lets the
//! same code serve echo, pub, services and bags.

use rustdds::RepresentationIdentifier as RI;
use rustdds::bytes::Bytes;
use rustdds::no_key::{Decode, DefaultDecoder, DeserializerAdapter, SerializerAdapter};
use std::convert::Infallible;

/// A serialized ROS message including its encapsulation header.
#[derive(Debug, Clone)]
pub struct RawMsg(pub Vec<u8>);

impl RawMsg {
    /// Size of the serialized message (as ros2 bw reports).
    pub fn len(&self) -> usize {
        self.0.len()
    }
    pub fn is_empty(&self) -> bool {
        self.0.len() <= 4
    }
}

pub struct RawAdapter;

static ENCODINGS: [RI; 4] = [RI::CDR_LE, RI::CDR_BE, RI::CDR2_LE, RI::CDR2_BE];

impl DeserializerAdapter<RawMsg> for RawAdapter {
    type Error = Infallible;
    type Decoded = RawMsg;
    fn supported_encodings() -> &'static [RI] {
        &ENCODINGS
    }
    fn transform_decoded(decoded: RawMsg) -> RawMsg {
        decoded
    }
}

#[derive(Clone)]
pub struct RawDecoder;

impl<'de> Decode<'de, RawMsg> for RawDecoder {
    type Error = Infallible;
    fn decode_bytes(self, input: &'de [u8], encoding: RI) -> Result<RawMsg, Infallible> {
        let mut v = Vec::with_capacity(input.len() + 4);
        v.extend_from_slice(&encoding.to_bytes());
        v.extend_from_slice(&[0, 0]);
        v.extend_from_slice(input);
        Ok(RawMsg(v))
    }
}

impl DefaultDecoder<RawMsg> for RawAdapter {
    type Decoder = RawDecoder;
    const DECODER: RawDecoder = RawDecoder;
}

impl SerializerAdapter<RawMsg> for RawAdapter {
    type Error = Infallible;
    fn output_encoding() -> RI {
        RI::CDR_LE
    }
    fn to_bytes(value: &RawMsg) -> Result<Bytes, Infallible> {
        Ok(Bytes::copy_from_slice(value.0.get(4..).unwrap_or(&[])))
    }
}
