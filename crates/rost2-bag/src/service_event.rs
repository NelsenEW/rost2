//! Service introspection topics (`<service>/_service_event`, type
//! `pkg/srv/Name_Event`), as `rosbag2_cpp::service_utils`.

/// `RCL_SERVICE_INTROSPECTION_TOPIC_POSTFIX`.
pub const SERVICE_EVENT_SUFFIX: &str = "/_service_event";
const EVENT_TYPE_SUFFIX: &str = "_Event";

pub const REQUEST_SENT: u8 = 0;
pub const REQUEST_RECEIVED: u8 = 1;
pub const RESPONSE_SENT: u8 = 2;
pub const RESPONSE_RECEIVED: u8 = 3;

pub fn is_service_event_topic(name: &str, ty: &str) -> bool {
    name.len() > SERVICE_EVENT_SUFFIX.len()
        && name.ends_with(SERVICE_EVENT_SUFFIX)
        && ty.len() > EVENT_TYPE_SUFFIX.len()
        && ty.contains("/srv/")
        && ty.ends_with(EVENT_TYPE_SUFFIX)
}

pub fn service_name(topic: &str) -> String {
    topic.strip_suffix(SERVICE_EVENT_SUFFIX).unwrap_or("").to_string()
}

pub fn service_type(event_type: &str) -> String {
    if event_type.contains("/srv/") { event_type.strip_suffix(EVENT_TYPE_SUFFIX).unwrap_or("").to_string() } else { String::new() }
}

pub fn event_topic(service: &str) -> String {
    if service.is_empty() || (service.len() > SERVICE_EVENT_SUFFIX.len() && service.ends_with(SERVICE_EVENT_SUFFIX)) {
        service.to_string()
    } else {
        format!("{service}{SERVICE_EVENT_SUFFIX}")
    }
}

/// The `service_msgs/ServiceEventInfo info` header of a serialized event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EventInfo {
    pub event_type: u8,
    pub stamp_sec: i32,
    pub stamp_nanosec: u32,
    pub client_gid: [u8; 16],
    pub sequence_number: i64,
}

/// Decode the event info from a CDR payload (with encapsulation header).
pub fn parse_event_info(payload: &[u8]) -> Option<EventInfo> {
    let enc = payload.get(..4)?;
    let le = enc[1] & 1 == 1;
    // XCDR2 encapsulations align 8-byte primitives to 4.
    let xcdr2 = enc[1] >= 0x06;
    let b = &payload[4..];
    let u32_at = |o: usize| -> Option<u32> {
        let s: [u8; 4] = b.get(o..o + 4)?.try_into().ok()?;
        Some(if le { u32::from_le_bytes(s) } else { u32::from_be_bytes(s) })
    };
    let event_type = *b.first()?;
    let stamp_sec = u32_at(4)? as i32;
    let stamp_nanosec = u32_at(8)?;
    let client_gid: [u8; 16] = b.get(12..28)?.try_into().ok()?;
    let so = if xcdr2 { 28 } else { 32 };
    let s: [u8; 8] = b.get(so..so + 8)?.try_into().ok()?;
    let sequence_number = if le { i64::from_le_bytes(s) } else { i64::from_be_bytes(s) };
    Some(EventInfo { event_type, stamp_sec, stamp_nanosec, client_gid, sequence_number })
}

/// `client_id_to_string`: 16 decimal bytes joined by `-`.
pub fn client_id_to_string(gid: &[u8; 16]) -> String {
    gid.iter().map(|b| b.to_string()).collect::<Vec<_>>().join("-")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names() {
        assert!(is_service_event_topic("/add/_service_event", "example_interfaces/srv/AddTwoInts_Event"));
        assert!(!is_service_event_topic("/_service_event", "example_interfaces/srv/AddTwoInts_Event"));
        assert!(!is_service_event_topic("/add/_service_event", "std_msgs/msg/String"));
        assert_eq!(service_name("/add/_service_event"), "/add");
        assert_eq!(service_type("example_interfaces/srv/AddTwoInts_Event"), "example_interfaces/srv/AddTwoInts");
        assert_eq!(event_topic("/add"), "/add/_service_event");
        assert_eq!(event_topic("/add/_service_event"), "/add/_service_event");
    }

    #[test]
    fn parse_xcdr1() {
        let mut p = vec![0, 1, 0, 0, 1, 0, 0, 0];
        p.extend_from_slice(&5i32.to_le_bytes());
        p.extend_from_slice(&6u32.to_le_bytes());
        p.extend_from_slice(&[7u8; 16]);
        p.extend_from_slice(&[0u8; 4]);
        p.extend_from_slice(&42i64.to_le_bytes());
        let e = parse_event_info(&p).unwrap();
        assert_eq!(e.event_type, REQUEST_RECEIVED);
        assert_eq!(e.stamp_sec, 5);
        assert_eq!(e.client_gid, [7u8; 16]);
        assert_eq!(e.sequence_number, 42);
    }
}
