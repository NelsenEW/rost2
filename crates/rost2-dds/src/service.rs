//! ROS 2 service client over raw DDS readers/writers.
//!
//! Request/reply correlation differs per RMW:
//! * rmw_fastrtps ("enhanced" RPC mapping): the request carries
//!   `related_sample_identity.writer_guid` = the client's response reader
//!   GUID; the reply carries `related_sample_identity` = the request's sample
//!   identity.
//! * rmw_cyclonedds: a 16-byte header `{u64 client_id, i64 seq}` precedes the
//!   CDR body in both directions. rmw_cyclonedds_cpp copies the two fields in
//!   the writer's native byte order right after the encapsulation header
//!   (`Serialization.cpp`, `serialize_top_level(cdds_request_wrapper_t)`),
//!   i.e. in the byte order the encapsulation header announces. The server
//!   echoes both fields back unchanged in its reply (`rmw_send_response`).
//!   A client without `clientid=` USER_DATA is answered without waiting for
//!   its response reader to be matched (`check_for_response_reader`).

use crate::names;
use crate::proto::{self, CYCLONE_HEADER_LEN, GID_LEN};
use crate::qos::Qos;
use crate::timing;
use rost2_core::cdr::{ENCAPSULATION_LEN, Encoding};
use crate::raw::RawMsg;
use crate::session::{Matches, RawReader, RawWriter, ReaderMatches, Session};
use anyhow::{Result, anyhow, bail};
use rustdds::{GUID, RTPSEntity, SampleIdentity, SequenceNumber, Timestamp, WriteOptionsBuilder};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mapping {
    FastDds,
    Cyclone,
}

impl Mapping {
    /// Guess from the vendor id embedded in the remote GUID prefix.
    pub fn from_gid(gid: &[u8; 16]) -> Mapping {
        Mapping::from_vendor(proto::vendor(gid))
    }

    /// From the server participant's RTPS vendor id.
    pub fn from_vendor(vendor: [u8; 2]) -> Mapping {
        if vendor == proto::VENDOR_ECLIPSE_CYCLONE { Mapping::Cyclone } else { Mapping::FastDds }
    }
}

pub struct ServiceClient {
    pub service: String,
    writer: RawWriter,
    reader: RawReader,
    writer_guid: GUID,
    reader_guid: GUID,
    seq: i64,
    matches: Matches,
    reader_matches: ReaderMatches,
}

impl ServiceClient {
    /// `srv_type` is the ROS service type, e.g. `example_interfaces/srv/AddTwoInts`.
    pub fn new(session: &Session, service: &str, srv_type: &str, qos: &Qos) -> Result<ServiceClient> {
        let service = names::expand(service);
        let base = rost2_core::idl::ros_to_dds_type(srv_type).ok_or_else(|| anyhow!("invalid service type '{srv_type}'"))?;
        let base = base.trim_end_matches('_');
        let req_type = format!("{base}_Request_");
        let resp_type = format!("{base}_Response_");
        let writer = session.raw_writer(&names::service_request_dds(&service), &req_type, qos)?;
        let reader = session.raw_reader(&names::service_reply_dds(&service), &resp_type, qos)?;
        let writer_guid = writer.guid();
        let reader_guid = reader.guid();
        Ok(ServiceClient {
            service,
            writer,
            reader,
            writer_guid,
            reader_guid,
            seq: 0,
            matches: Matches::default(),
            reader_matches: ReaderMatches::default(),
        })
    }

    /// Wait until a server is discovered and our endpoints are matched.
    pub fn wait_for_service(&mut self, session: &Session, timeout: Option<Duration>) -> Option<Mapping> {
        let start = Instant::now();
        loop {
            let g = session.graph();
            let servers = g.service_servers(&self.service);
            if let Some(s) = servers.first() {
                self.matches.update(&self.writer);
                let matched = self.matches.0.contains(&s.gid);
                let reply_dds = names::service_reply_dds(&self.service);
                let reply_writer = g
                    .endpoints
                    .iter()
                    .find(|e| e.dds_topic == reply_dds && e.kind == crate::graph::Kind::Writer && proto::prefix(&e.gid) == proto::prefix(&s.gid));
                // With DDS-Security a reply only reaches our reader once the
                // server has our reader's key material, which arrives about
                // when we have its writer's: wait for our reader's match too.
                // Fast DDS reports a secure match only once the remote's
                // crypto tokens have arrived (sent when the remote matched us).
                let reader_ok = !session.secure || {
                    self.reader_matches.update(&self.reader);
                    reply_writer.is_some_and(|w| {
                        self.reader_matches.0.contains(&w.gid)
                            && session.dp.remote_endpoint_keyed(self.reader_guid, GUID::from_bytes(w.gid))
                            && session.dp.remote_endpoint_keyed(self.writer_guid, GUID::from_bytes(s.gid))
                    })
                };
                if matched && reply_writer.is_some() && reader_ok {
                    // The server must know our request writer, or it drops the
                    // request, and our reply reader, or it cannot answer
                    // (Cyclone; see Session::confirm_readers).
                    session.confirm_readers(&self.writer, &self.matches, timing::READER_CONFIRM_WAIT);
                    session.confirm_local_readers_known(&[s.gid], timing::READER_CONFIRM_WAIT);
                    // With DDS-Security the server's reply writer must also
                    // have our reply reader's crypto tokens: it only matches
                    // (and sends to) our reader once it has them.
                    if session.secure
                        && let Some(w) = reply_writer
                    {
                        session.dp.wait_for_remote_endpoints_keyed(self.reader_guid, &[GUID::from_bytes(w.gid)], timing::READER_CONFIRM_WAIT);
                    }
                    if let Some(w) = reply_writer {
                        let t = Instant::now();
                        let heard = self.wait_heard_from(GUID::from_bytes(w.gid), if session.secure { timing::READER_CONFIRM_WAIT } else { Duration::ZERO });
                        if std::env::var_os("ROST2_DEBUG").is_some() {
                            eprintln!("[rost2] reply writer heard={heard} after {:?}", t.elapsed());
                        }
                    }
                    // Give the server's reply writer a moment to match our reader.
                    std::thread::sleep(if session.secure { timing::SECURE_SERVICE_REPLY_MATCH_GRACE } else { timing::SERVICE_REPLY_MATCH_GRACE });
                    return Some(Mapping::from_vendor(session.vendor_of(&s.gid)));
                }
            }
            if timeout.is_some_and(|t| start.elapsed() >= t) {
                return None;
            }
            std::thread::sleep(timing::SERVICE_DISCOVERY_POLL);
        }
    }

    /// Wait (at most `max_wait`) until the server's reply writer has sent our
    /// reply reader a HEARTBEAT, DATA or GAP: proof that it has matched our
    /// reader, so a reply written from now on is sent to us.
    fn wait_heard_from(&self, writer: GUID, max_wait: Duration) -> bool {
        let start = Instant::now();
        loop {
            if self.reader.heard_from_writer(writer) {
                return true;
            }
            if start.elapsed() >= max_wait {
                return false;
            }
            std::thread::sleep(timing::SERVICE_DISCOVERY_POLL);
        }
    }

    /// Send one request (payload with encapsulation header) and wait for
    /// the matching reply payload (with encapsulation header).
    pub fn call(&mut self, mapping: Mapping, request: &[u8], timeout: Duration) -> Result<Vec<u8>> {
        let pending = self.send(mapping, request)?;
        let start = Instant::now();
        let mut reported = false;
        loop {
            if let Some(reply) = self.try_reply(&pending) {
                return Ok(reply);
            }
            if !reported && start.elapsed() >= timing::NO_REPLY_REPORT_AFTER && std::env::var_os("ROST2_DEBUG").is_some() {
                reported = true;
                eprintln!(
                    "[rost2] no reply after 2 s; request acked by all readers: {:?}",
                    self.writer.wait_for_acknowledgments(Duration::ZERO)
                );
            }
            if start.elapsed() >= timeout {
                bail!("timed out waiting for a response from '{}'", self.service);
            }
            std::thread::sleep(timing::SERVICE_REPLY_POLL);
        }
    }

    /// Send a request without waiting; poll the result with [`Self::try_reply`].
    /// Wait (bounded) until the servers have the requests sent so far.
    pub fn flush(&self) {
        let _ = self.writer.wait_for_acknowledgments(timing::PUB_ACK_WAIT);
    }

    pub fn send(&mut self, mapping: Mapping, request: &[u8]) -> Result<Pending> {
        if request.len() < ENCAPSULATION_LEN {
            bail!("request payload too short");
        }
        self.seq += 1;
        // Any id unique to this client works; use the low half of our writer GUID.
        let client_id: [u8; CYCLONE_HEADER_LEN / 2] = self.writer_guid.to_bytes()[GID_LEN / 2..].try_into().unwrap();
        let payload = match mapping {
            Mapping::Cyclone => {
                let mut p = Vec::with_capacity(request.len() + CYCLONE_HEADER_LEN);
                p.extend_from_slice(&request[..ENCAPSULATION_LEN]);
                p.extend_from_slice(&client_id);
                p.extend_from_slice(&seq_bytes(self.seq, little_endian(request)?));
                p.extend_from_slice(&request[ENCAPSULATION_LEN..]);
                p
            }
            Mapping::FastDds => request.to_vec(),
        };
        let opts = WriteOptionsBuilder::new().source_timestamp(Timestamp::now());
        let opts = match mapping {
            Mapping::FastDds => opts.related_sample_identity(SampleIdentity {
                writer_guid: self.reader_guid,
                sequence_number: SequenceNumber::UNKNOWN,
            }),
            Mapping::Cyclone => opts,
        };
        let sent = self
            .writer
            .write_with_options(RawMsg(payload), opts.build())
            .map_err(|e| anyhow!("failed to send request: {e:?}"))?;
        Ok(Pending { mapping, sample_seq: sent.sequence_number, client_id, seq: self.seq })
    }

    /// Non-blocking check for the reply to `pending`. Replies to other
    /// requests (including other clients' on a shared topic) are discarded.
    pub fn try_reply(&mut self, pending: &Pending) -> Option<Vec<u8>> {
        while let Ok(Some(sample)) = self.reader.take_next_sample() {
            let raw = &sample.value().0;
            if std::env::var_os("ROST2_DEBUG").is_some() {
                eprintln!(
                    "[rost2] reply {} bytes {:02x?}, related={:?}, expect seq={:?}",
                    raw.len(),
                    &raw[..raw.len().min(64)],
                    sample.sample_info().related_sample_identity(),
                    pending.sample_seq
                );
            }
            match pending.mapping {
                Mapping::FastDds => {
                    let ok = match sample.sample_info().related_sample_identity() {
                        // rmw_fastrtps echoes the client's advertised response-reader GUID;
                        // other implementations use the request writer GUID.
                        Some(rsi) => (rsi.writer_guid == self.writer_guid || rsi.writer_guid == self.reader_guid) && rsi.sequence_number == pending.sample_seq,
                        None => true,
                    };
                    if ok {
                        return Some(raw.clone());
                    }
                }
                Mapping::Cyclone => {
                    const ID: std::ops::Range<usize> = ENCAPSULATION_LEN..ENCAPSULATION_LEN + CYCLONE_HEADER_LEN / 2;
                    const SEQ: std::ops::Range<usize> = ID.end..ENCAPSULATION_LEN + CYCLONE_HEADER_LEN;
                    if raw.len() >= SEQ.end
                        && raw[ID] == pending.client_id
                        && little_endian(raw).is_ok_and(|le| raw[SEQ] == seq_bytes(pending.seq, le))
                    {
                        let mut out = raw[..ENCAPSULATION_LEN].to_vec();
                        out.extend_from_slice(&raw[SEQ.end..]);
                        return Some(out);
                    }
                }
            }
        }
        None
    }
}

/// Byte order announced by a payload's encapsulation header.
fn little_endian(payload: &[u8]) -> Result<bool> {
    let h = payload.get(..2).ok_or_else(|| anyhow!("payload too short"))?;
    Ok(Encoding::from_header([h[0], h[1]])?.little_endian)
}

/// The Cyclone header's sequence number in the payload's byte order.
fn seq_bytes(seq: i64, little_endian: bool) -> [u8; CYCLONE_HEADER_LEN / 2] {
    if little_endian { seq.to_le_bytes() } else { seq.to_be_bytes() }
}

/// An outstanding request.
pub struct Pending {
    mapping: Mapping,
    sample_seq: SequenceNumber,
    client_id: [u8; CYCLONE_HEADER_LEN / 2],
    seq: i64,
}

#[cfg(test)]
mod tests {
    use super::*;
    use rost2_core::cdr::ENCAPSULATION_CDR_LE;

    #[test]
    fn cyclone_header_follows_encapsulation_byte_order() {
        // CDR_LE request, as written by rmw_cyclonedds_cpp on x86.
        let le = [&ENCAPSULATION_CDR_LE[..], &[0u8; 4]].concat();
        assert!(little_endian(&le).unwrap());
        assert_eq!(seq_bytes(1, true), [1, 0, 0, 0, 0, 0, 0, 0]);
        // CDR_BE (encapsulation id 0x0000), as a big-endian host would write it.
        assert!(!little_endian(&[0, 0, 0, 0]).unwrap());
        assert_eq!(seq_bytes(1, false), [0, 0, 0, 0, 0, 0, 0, 1]);
        assert!(little_endian(&[0x00]).is_err());
    }
}
