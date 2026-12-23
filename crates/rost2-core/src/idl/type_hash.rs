//! REP-2016 type hashes (`RIHS01_<sha256 hex>`) computed from resolved
//! [`Schema`] trees.
//!
//! ROS 2 (Iron and later) advertises a type hash for every topic and service
//! endpoint. The hash is `RIHS01_` followed by the lowercase hex SHA-256 of a
//! canonical JSON serialization of the type's
//! `type_description_interfaces/msg/TypeDescription`:
//!
//! ```text
//! {"type_description": {...}, "referenced_type_descriptions": [...]}
//! ```
//!
//! where each individual description is
//! `{"type_name": ..., "fields": [{"name": ..., "type": {"type_id": ...,
//! "capacity": ..., "string_capacity": ..., "nested_type_name": ...}}]}`
//! (default values stripped), the referenced descriptions are the transitive
//! closure of nested types sorted by name, and the JSON is emitted with
//! Python's `json.dumps(..., separators=(', ', ': '), ensure_ascii=True)`.
//!
//! This is a port of `rosidl_generator_type_description` (Apache-2.0,
//! Copyright 2023 Open Source Robotics Foundation, Inc.), cross-checked
//! against the Rust port in `ros2-client` 0.12 (`zenoh_backend/type_hash.rs`
//! and `type_description.rs`, Apache-2.0). Semantics that matter for the hash:
//!
//! * `.msg` `char` is IDL `uint8` (type id 3); `.msg` `byte` is IDL `octet`
//!   (type id 16).
//! * Messages without fields get the dummy
//!   `uint8 structure_needs_at_least_one_member` member.
//! * Constants are not part of the description.
//! * A service `pkg/srv/Name` is described as a synthetic type with fields
//!   `request_message`, `response_message`, `event_message` referencing
//!   `Name_Request`, `Name_Response` and `Name_Event`; the event message is
//!   `service_msgs/ServiceEventInfo info, Name_Request[<=1] request,
//!   Name_Response[<=1] response`.
//! * An action `pkg/action/Name` is a synthetic type with fields `goal`,
//!   `result`, `feedback`, `send_goal_service`, `get_result_service`,
//!   `feedback_message`.

use super::registry::{InterfaceName, Registry};
use super::types::{ArrayKind, Field, FieldType, InterfaceKind, Primitive, Schema};
use anyhow::{Context, Result, bail};
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::sync::Arc;

/// `type_description_interfaces/msg/FieldType` ids.
mod type_id {
    pub const NESTED_TYPE: u8 = 1;
    pub const INT8: u8 = 2;
    pub const UINT8: u8 = 3;
    pub const INT16: u8 = 4;
    pub const UINT16: u8 = 5;
    pub const INT32: u8 = 6;
    pub const UINT32: u8 = 7;
    pub const INT64: u8 = 8;
    pub const UINT64: u8 = 9;
    pub const FLOAT: u8 = 10;
    pub const DOUBLE: u8 = 11;
    pub const BOOLEAN: u8 = 15;
    pub const BYTE: u8 = 16;
    pub const STRING: u8 = 17;
    pub const WSTRING: u8 = 18;
    pub const BOUNDED_STRING: u8 = 21;
    pub const BOUNDED_WSTRING: u8 = 22;
    pub const ARRAY_OFFSET: u8 = 48;
    pub const BOUNDED_SEQUENCE_OFFSET: u8 = 96;
    pub const UNBOUNDED_SEQUENCE_OFFSET: u8 = 144;
}

const SERVICE_EVENT_INFO: &str = "service_msgs/msg/ServiceEventInfo";

/// One `type_description_interfaces/msg/Field` (without `default_value`).
#[derive(Debug, Clone)]
struct FieldDesc {
    name: String,
    type_id: u8,
    capacity: u64,
    string_capacity: u64,
    nested_type_name: String,
}

impl FieldDesc {
    fn nested(name: &str, type_name: &str) -> Self {
        FieldDesc {
            name: name.into(),
            type_id: type_id::NESTED_TYPE,
            capacity: 0,
            string_capacity: 0,
            nested_type_name: type_name.into(),
        }
    }

    fn from_field(f: &Field) -> Self {
        use Primitive::*;
        let (base, string_capacity, nested_type_name) = match &f.ty {
            FieldType::Prim(p) => {
                let (id, cap) = match p {
                    Bool => (type_id::BOOLEAN, 0),
                    Byte => (type_id::BYTE, 0),
                    // rosidl_adapter maps .msg `char` to IDL `uint8`.
                    Char => (type_id::UINT8, 0),
                    Float32 => (type_id::FLOAT, 0),
                    Float64 => (type_id::DOUBLE, 0),
                    Int8 => (type_id::INT8, 0),
                    Uint8 => (type_id::UINT8, 0),
                    Int16 => (type_id::INT16, 0),
                    Uint16 => (type_id::UINT16, 0),
                    Int32 => (type_id::INT32, 0),
                    Uint32 => (type_id::UINT32, 0),
                    Int64 => (type_id::INT64, 0),
                    Uint64 => (type_id::UINT64, 0),
                    String(None) => (type_id::STRING, 0),
                    String(Some(n)) => (type_id::BOUNDED_STRING, u64::from(*n)),
                    WString(None) => (type_id::WSTRING, 0),
                    WString(Some(n)) => (type_id::BOUNDED_WSTRING, u64::from(*n)),
                };
                (id, cap, std::string::String::new())
            }
            FieldType::Msg(s) => (type_id::NESTED_TYPE, 0, s.full_name.clone()),
        };
        let (offset, capacity) = match f.array {
            ArrayKind::Single => (0, 0),
            ArrayKind::Fixed(n) => (type_id::ARRAY_OFFSET, n as u64),
            ArrayKind::Bounded(n) => (type_id::BOUNDED_SEQUENCE_OFFSET, n as u64),
            ArrayKind::Unbounded => (type_id::UNBOUNDED_SEQUENCE_OFFSET, 0),
        };
        FieldDesc {
            name: f.name.clone(),
            type_id: base + offset,
            capacity,
            string_capacity,
            nested_type_name,
        }
    }
}

/// Collection of `IndividualTypeDescription`s keyed by type name, from which
/// full `TypeDescription`s (and their hashes) are extracted.
#[derive(Default)]
struct Descriptions {
    types: BTreeMap<String, Vec<FieldDesc>>,
}

impl Descriptions {
    /// Add the description of `schema` and, recursively, of its nested types.
    fn add_schema(&mut self, schema: &Schema) {
        if self.types.contains_key(&schema.full_name) {
            return;
        }
        let fields = if schema.fields.is_empty() {
            vec![FieldDesc {
                name: "structure_needs_at_least_one_member".into(),
                type_id: type_id::UINT8,
                capacity: 0,
                string_capacity: 0,
                nested_type_name: String::new(),
            }]
        } else {
            schema.fields.iter().map(FieldDesc::from_field).collect()
        };
        self.types.insert(schema.full_name.clone(), fields);
        for f in &schema.fields {
            if let FieldType::Msg(sub) = &f.ty {
                self.add_schema(sub);
            }
        }
    }

    /// Add a service type (`pkg/srv/Name` or an action sub-service such as
    /// `pkg/action/Name_SendGoal`) with its request/response/event messages.
    fn add_service(&mut self, reg: &Registry, service: &str) -> Result<()> {
        if self.types.contains_key(service) {
            return Ok(());
        }
        let request = format!("{service}_Request");
        let response = format!("{service}_Response");
        let event = format!("{service}_Event");
        self.add_schema(&*resolve(reg, &request)?);
        self.add_schema(&*resolve(reg, &response)?);
        self.add_schema(&*resolve(reg, SERVICE_EVENT_INFO)?);
        let bounded1 = |name: &str, ty: &str| FieldDesc {
            name: name.into(),
            type_id: type_id::NESTED_TYPE + type_id::BOUNDED_SEQUENCE_OFFSET,
            capacity: 1,
            string_capacity: 0,
            nested_type_name: ty.into(),
        };
        self.types.insert(
            event.clone(),
            vec![
                FieldDesc::nested("info", SERVICE_EVENT_INFO),
                bounded1("request", &request),
                bounded1("response", &response),
            ],
        );
        self.types.insert(
            service.to_string(),
            vec![
                FieldDesc::nested("request_message", &request),
                FieldDesc::nested("response_message", &response),
                FieldDesc::nested("event_message", &event),
            ],
        );
        Ok(())
    }

    /// Add an action type (`pkg/action/Name`) with all of its parts.
    fn add_action(&mut self, reg: &Registry, action: &str) -> Result<()> {
        let part = |suffix: &str| format!("{action}{suffix}");
        for suffix in ["_Goal", "_Result", "_Feedback", "_FeedbackMessage"] {
            let name = part(suffix);
            self.add_schema(&*resolve(reg, &name)?);
        }
        self.add_service(reg, &part("_SendGoal"))?;
        self.add_service(reg, &part("_GetResult"))?;
        self.types.insert(
            action.to_string(),
            vec![
                FieldDesc::nested("goal", &part("_Goal")),
                FieldDesc::nested("result", &part("_Result")),
                FieldDesc::nested("feedback", &part("_Feedback")),
                FieldDesc::nested("send_goal_service", &part("_SendGoal")),
                FieldDesc::nested("get_result_service", &part("_GetResult")),
                FieldDesc::nested("feedback_message", &part("_FeedbackMessage")),
            ],
        );
        Ok(())
    }

    /// Canonical hashable JSON of the full type description of `top`
    /// (`extract_full_type_description` + `calculate_type_hash`).
    fn hashable_json(&self, top: &str) -> Result<String> {
        let top_fields = self.types.get(top).with_context(|| format!("no type description for {top}"))?;
        // Transitive closure of referenced types; BTreeSet iterates in the
        // same (code point) order as Python's `sorted`.
        let mut refs = BTreeSet::new();
        let mut queue: Vec<&str> = top_fields.iter().map(|f| f.nested_type_name.as_str()).filter(|n| !n.is_empty()).collect();
        while let Some(name) = queue.pop() {
            if refs.insert(name) {
                let fields = self.types.get(name).with_context(|| format!("no type description for {name}"))?;
                queue.extend(fields.iter().map(|f| f.nested_type_name.as_str()).filter(|n| !n.is_empty()));
            }
        }
        let mut out = String::from("{\"type_description\": ");
        write_individual(&mut out, top, top_fields);
        out.push_str(", \"referenced_type_descriptions\": [");
        for (i, name) in refs.iter().enumerate() {
            if i > 0 {
                out.push_str(", ");
            }
            write_individual(&mut out, name, &self.types[*name]);
        }
        out.push_str("]}");
        Ok(out)
    }

    fn hash(&self, top: &str) -> Result<String> {
        Ok(rihs01(&self.hashable_json(top)?))
    }
}

fn resolve(reg: &Registry, name: &str) -> Result<Arc<Schema>> {
    reg.resolve(name).with_context(|| format!("resolving {name}"))
}

fn write_individual(out: &mut String, type_name: &str, fields: &[FieldDesc]) {
    out.push_str("{\"type_name\": ");
    write_json_string(out, type_name);
    out.push_str(", \"fields\": [");
    for (i, f) in fields.iter().enumerate() {
        if i > 0 {
            out.push_str(", ");
        }
        out.push_str("{\"name\": ");
        write_json_string(out, &f.name);
        let _ = write!(
            out,
            ", \"type\": {{\"type_id\": {}, \"capacity\": {}, \"string_capacity\": {}, \"nested_type_name\": ",
            f.type_id, f.capacity, f.string_capacity
        );
        write_json_string(out, &f.nested_type_name);
        out.push_str("}}");
    }
    out.push_str("]}");
}

/// JSON string with Python `json.dumps(ensure_ascii=True)` escaping.
fn write_json_string(out: &mut String, s: &str) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{08}' => out.push_str("\\b"),
            '\u{0c}' => out.push_str("\\f"),
            // Python escapes everything outside printable ASCII (' '..='~').
            ' '..='~' => out.push(c),
            c => {
                let mut buf = [0u16; 2];
                for unit in c.encode_utf16(&mut buf) {
                    let _ = write!(out, "\\u{unit:04x}");
                }
            }
        }
    }
    out.push('"');
}

fn rihs01(json: &str) -> String {
    let digest = Sha256::digest(json.as_bytes());
    let mut s = String::with_capacity(71);
    s.push_str("RIHS01_");
    for b in digest {
        let _ = write!(s, "{b:02x}");
    }
    s
}

/// RIHS01 hash of a resolved message schema.
pub fn schema_type_hash(schema: &Schema) -> String {
    let mut d = Descriptions::default();
    d.add_schema(schema);
    d.hash(&schema.full_name).expect("closure of a resolved schema is complete")
}

/// RIHS01 hash of a message type, e.g. `std_msgs/msg/String` (also accepts
/// `pkg/Name`, DDS names and srv/action parts such as
/// `pkg/srv/Name_Request` or `pkg/action/Name_FeedbackMessage`).
pub fn message_type_hash(reg: &Registry, ros_type: &str) -> Result<String> {
    let schema = reg.resolve(ros_type)?;
    Ok(schema_type_hash(&schema))
}

/// Parse a service/action name in ROS or DDS form into `pkg/<kind>/Name`.
fn parse_full(name: &str, what: &str) -> Result<InterfaceName> {
    match InterfaceName::parse(name) {
        Some(n) => Ok(n),
        None => bail!("invalid {what} type name '{name}'"),
    }
}

/// RIHS01 hash of a service type, e.g. `example_interfaces/srv/AddTwoInts`
/// (the hash rmw advertises for service endpoints). Action sub-services
/// (`pkg/action/Name_SendGoal`, `pkg/action/Name_GetResult`) are accepted too.
pub fn service_type_hash(reg: &Registry, srv_type: &str) -> Result<String> {
    let n = parse_full(srv_type, "service")?;
    match n.kind {
        InterfaceKind::Srv => {}
        InterfaceKind::Action if n.name.ends_with("_SendGoal") || n.name.ends_with("_GetResult") => {}
        _ => bail!("'{srv_type}' is not a service type (expected pkg/srv/Name)"),
    }
    let full = n.full();
    let mut d = Descriptions::default();
    d.add_service(reg, &full)?;
    d.hash(&full)
}

/// RIHS01 hash of an action type, e.g. `example_interfaces/action/Fibonacci`.
pub fn action_type_hash(reg: &Registry, action_type: &str) -> Result<String> {
    let n = parse_full(action_type, "action")?;
    if n.kind != InterfaceKind::Action {
        bail!("'{action_type}' is not an action type (expected pkg/action/Name)");
    }
    let full = n.full();
    let mut d = Descriptions::default();
    d.add_action(reg, &full)?;
    d.hash(&full)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::idl::AmentIndex;
    use std::path::PathBuf;

    fn reg() -> Registry {
        let prefix = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/prefix");
        Registry::new(AmentIndex::with_prefixes(vec![prefix]))
    }

    #[test]
    fn std_msgs_string() {
        let r = reg();
        let s = r.resolve("std_msgs/msg/String").unwrap();
        let mut d = Descriptions::default();
        d.add_schema(&s);
        assert_eq!(
            d.hashable_json("std_msgs/msg/String").unwrap(),
            "{\"type_description\": {\"type_name\": \"std_msgs/msg/String\", \"fields\": [{\"name\": \"data\", \
             \"type\": {\"type_id\": 17, \"capacity\": 0, \"string_capacity\": 0, \"nested_type_name\": \"\"}}]}, \
             \"referenced_type_descriptions\": []}"
        );
        assert_eq!(
            message_type_hash(&r, "std_msgs/msg/String").unwrap(),
            "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18"
        );
        // Embedded definitions (no sourced environment) give the same hash.
        let bare = Registry::new(AmentIndex::with_prefixes(vec![]));
        assert_eq!(
            message_type_hash(&bare, "std_msgs::msg::dds_::String_").unwrap(),
            "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18"
        );
    }

    #[test]
    fn geometry_msgs_pose_stamped() {
        assert_eq!(
            message_type_hash(&reg(), "geometry_msgs/msg/PoseStamped").unwrap(),
            "RIHS01_10f3786d7d40fd2b54367835614bff85d4ad3b5dab62bf8bca0cc232d73b4cd8"
        );
    }

    #[test]
    fn add_two_ints_service() {
        assert_eq!(
            service_type_hash(&reg(), "example_interfaces/srv/AddTwoInts").unwrap(),
            "RIHS01_e118de6bf5eeb66a2491b5bda11202e7b68f198d6f67922cf30364858239c81a"
        );
        assert_eq!(
            service_type_hash(&reg(), "example_interfaces::srv::dds_::AddTwoInts_").unwrap(),
            "RIHS01_e118de6bf5eeb66a2491b5bda11202e7b68f198d6f67922cf30364858239c81a"
        );
    }

    #[test]
    fn get_parameters_service_from_embedded() {
        let bare = Registry::new(AmentIndex::with_prefixes(vec![]));
        assert_eq!(
            service_type_hash(&bare, "rcl_interfaces/srv/GetParameters").unwrap(),
            "RIHS01_bf9803d5c74cf989a5de3e0c2e99444599a627c7ff75f97b8c05b01003675cbc"
        );
    }

    #[test]
    fn service_part_messages() {
        let r = reg();
        // Hashes of the srv parts as listed in AddTwoInts.json `type_hashes`.
        assert_eq!(
            message_type_hash(&r, "example_interfaces/srv/AddTwoInts_Request").unwrap(),
            "RIHS01_000c5fd92d6b2e1a05949348f584d6d652adea1e92d691792011ac2273508302"
        );
        assert_eq!(
            message_type_hash(&r, "example_interfaces/srv/AddTwoInts_Event").unwrap(),
            "RIHS01_32c1d140259c71e5c355115942bcb31df98b4330e4d906b1b75ccb1c9b3ce6c8"
        );
        assert_eq!(
            message_type_hash(&r, "service_msgs/msg/ServiceEventInfo").unwrap(),
            "RIHS01_41bcbbe07a75c9b52bc96bfd5c24d7f0fc0a08c0cb7921b3373c5732345a6f45"
        );
    }

    /// Ground truth from the `type_hashes` in the Jazzy-installed
    /// `share/<pkg>/<kind>/<Name>.json` files.
    #[test]
    fn jazzy_reference_hashes() {
        const MSGS: &[(&str, &str)] = &[
            ("std_msgs/msg/Empty", "RIHS01_20b625256f32d5dbc0d04fee44f43c41e51c70d3502f84b4a08e7a9c26a96312"),
            ("std_msgs/msg/Header", "RIHS01_f49fb3ae2cf070f793645ff749683ac6b06203e41c891e17701b1cb597ce6a01"),
            ("std_msgs/msg/Float64MultiArray", "RIHS01_1025ddc6b9552d191f89ef1a8d2f60f3d373e28b283d8891ddcc974e8c55397f"),
            ("std_msgs/msg/Char", "RIHS01_3ad2d04dd29ba19d04b16659afa3ccaedd691914b02a64e82e252f2fa6a586a9"),
            ("rcl_interfaces/msg/ParameterDescriptor", "RIHS01_52175dbfda6c51153101d33d2a9da05743f66f02d5ab2ca9ec4709b46b73d704"),
            ("rcl_interfaces/msg/Log", "RIHS01_e28ce254ca8abc06abf92773b74602cdbf116ed34fbaf294fb9f81da9f318eac"),
            ("rmw_dds_common/msg/ParticipantEntitiesInfo", "RIHS01_91a0593bacdcc50ea9bdcf849a938b128412cc1ea821245c663bcd26f83c295e"),
            ("type_description_interfaces/msg/TypeDescription", "RIHS01_739f2508c9fa3a6f330913ff5b9d25fb74159a077da71e1087f51a60c12a080b"),
            ("sensor_msgs/msg/Image", "RIHS01_d31d41a9a4c4bc8eae9be757b0beed306564f7526c88ea6a4588fb9582527d47"),
            ("sensor_msgs/msg/CameraInfo", "RIHS01_b3dfd68ff46c9d56c80fd3bd4ed22c7a4ddce8c8348f2f59c299e73118e7e275"),
            ("sensor_msgs/msg/JointState", "RIHS01_a13ee3a330e346c9d87b5aa18d24e11690752bd33a0350f11c5882bc9179260e"),
            ("geometry_msgs/msg/PoseWithCovarianceStamped", "RIHS01_26432f9803e43727d3c8f668d1fdb3c630f548af631e2f4e31382371bfea3b6e"),
            ("example_interfaces/msg/WString", "RIHS01_32033e06d9dfe5468c5d6e1dc8b7a23c8910bad071cfd4e151a951d580e68dd8"),
            ("action_msgs/msg/GoalStatusArray", "RIHS01_6c1684b00f177d37438febe6e709fc4e2b0d4248dca4854946f9ed8b30cda83e"),
            ("example_interfaces/action/Fibonacci_FeedbackMessage", "RIHS01_c1de71afd52e49a89c53d8262366884185bc0a02f78ce051c4e46b0a7fe59bb2"),
            ("example_interfaces/action/Fibonacci_Goal", "RIHS01_226cb437e4355dcd3e914f930382a3b0cc1da81545bd319ed554e95a03255f51"),
        ];
        const SRVS: &[(&str, &str)] = &[
            ("example_interfaces/srv/Trigger", "RIHS01_cfeeee47f8105dd7685e4c92d46d4074669cb1c477402be1dea37486542a69e0"),
            ("rcl_interfaces/srv/SetParameters", "RIHS01_56eed9a67e169f9cb6c1f987bc88f868c14a8fc9f743a263bc734c154015d7e0"),
            ("rcl_interfaces/srv/ListParameters", "RIHS01_3e6062bfbb27bfb8730d4cef2558221f51a11646d78e7bb30a1e83afac3aad9d"),
            ("type_description_interfaces/srv/GetTypeDescription", "RIHS01_69b9c19c1021405984cc60dbbb1edceb147a6538b411d812ba6afabeed962cd5"),
            ("action_msgs/srv/CancelGoal", "RIHS01_573d8b0a534451d7bc2ac8c5ffde8ac14b8593b7001175d0cd6516dcbeb8689a"),
            ("lifecycle_msgs/srv/GetState", "RIHS01_800a0a5aae599782b02932de0caf563f6dc4e7e94b794eadde075ba2cbef9795"),
            ("sensor_msgs/srv/SetCameraInfo", "RIHS01_a10cca5d33dc637c8d49db50ab288701a3592bb9cd854f2f16a0659613b68984"),
            ("example_interfaces/action/Fibonacci_SendGoal", "RIHS01_d1a57fb2a4afe8c21e34fb10db206f16ce6729b28531141472df92277c55b557"),
            ("example_interfaces/action/Fibonacci_GetResult", "RIHS01_1b0de0d5d29dc955d92f546706568428632771db13ec84c15ec1c1a59f424a57"),
        ];
        let r = reg();
        let mut bad = Vec::new();
        for (ty, want) in MSGS {
            let got = message_type_hash(&r, ty).unwrap();
            if got != *want {
                bad.push(format!("{ty}: got {got}, want {want}"));
            }
        }
        for (ty, want) in SRVS {
            let got = service_type_hash(&r, ty).unwrap();
            if got != *want {
                bad.push(format!("{ty}: got {got}, want {want}"));
            }
        }
        let got = action_type_hash(&r, "example_interfaces/action/Fibonacci").unwrap();
        let want = "RIHS01_9508051da1ea4658de144b09bd0690ff3de52104683d847aed764d2915906f51";
        if got != want {
            bad.push(format!("Fibonacci action: got {got}, want {want}"));
        }
        assert!(bad.is_empty(), "hash mismatches:\n{}", bad.join("\n"));
    }

    #[test]
    fn rejects_wrong_kind() {
        let r = reg();
        assert!(service_type_hash(&r, "std_msgs/msg/String").is_err());
        assert!(action_type_hash(&r, "example_interfaces/srv/AddTwoInts").is_err());
        assert!(message_type_hash(&r, "nope/msg/Nope").is_err());
    }

    #[test]
    fn json_escaping_matches_python() {
        let mut s = String::new();
        write_json_string(&mut s, "a\"b\\c\n\u{1}\u{7f}é😀");
        assert_eq!(s, r#""a\"b\\c\n\u0001\u007f\u00e9\ud83d\ude00""#);
    }
}
