//! Participant discovery reach: multicast on/off, static SPDP peers, "discovery
//! off", and the Fast DDS Discovery Server client protocol.
//!
//! These are the knobs ROS 2 middlewares derive from `ROS_AUTOMATIC_DISCOVERY_RANGE`,
//! `ROS_STATIC_PEERS`, `ROS_LOCALHOST_ONLY` and (Fast DDS only)
//! `ROS_DISCOVERY_SERVER` / `ROS_SUPER_CLIENT`. (rost2 patch, see
//! ROST2_PATCHES.md.)

use crate::structure::{guid::GuidPrefix, locator::Locator};

/// A Fast DDS discovery server this participant is a client of.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DiscoveryServerPeer {
  /// The server's GUID prefix (for `fastdds discovery -i N` it is
  /// `44.53.<N>.5f.45.50.52.4f.53.49.4d.41`).
  pub guid_prefix: GuidPrefix,
  /// Metatraffic unicast locators of the server.
  pub locators: Vec<Locator>,
}

impl DiscoveryServerPeer {
  /// GUID prefix of the server started with `fastdds discovery -i <id>`
  /// (Fast DDS `DEFAULT_ROS2_SERVER_GUIDPREFIX` with byte 2 = id).
  pub fn default_ros2_prefix(id: u8) -> GuidPrefix {
    GuidPrefix::new(&[
      0x44, 0x53, id, 0x5f, 0x45, 0x50, 0x52, 0x4f, 0x53, 0x49, 0x4d, 0x41,
    ])
  }
}

#[derive(Clone, Debug)]
pub struct DiscoveryTransportConfig {
  /// Join the SPDP/user-traffic multicast groups and announce over multicast.
  pub multicast: bool,
  /// Extra unicast SPDP destinations (static peers).
  pub spdp_unicast_peers: Vec<Locator>,
  /// Ignore every remote participant (`ROS_AUTOMATIC_DISCOVERY_RANGE=OFF`).
  pub ignore_remote_participants: bool,
  /// Non-empty: be a Fast DDS discovery-server client of these servers
  /// (reliable SPDP/SEDP with the servers only, no multicast, no
  /// participant leases for relayed participants).
  pub discovery_servers: Vec<DiscoveryServerPeer>,
  /// String properties added to our SPDP data (`PID_PROPERTY_LIST`).
  pub participant_properties: Vec<(String, String)>,
  /// Vendor id announced in our SPDP data instead of RustDDS's (a Fast DDS
  /// server only serves participants that announce eProsima's, `[1, 15]`).
  pub announced_vendor_id: Option<[u8; 2]>,
  /// With `multicast`: use multicast for SPDP only (Cyclone DDS
  /// `AllowMulticast=spdp`). No user-traffic multicast listener and no
  /// multicast destinations for anything but SPDP.
  pub multicast_spdp_only: bool,
  /// How the participant id (well-known unicast port index) is chosen.
  pub participant_index: ParticipantIndexPolicy,
  /// Discovery domain tag (RTPS 2.4 `PID_DOMAIN_TAG`, Cyclone DDS
  /// `Discovery/Tag`). Announced when non-empty; a remote participant whose
  /// tag (absent = empty) differs is ignored.
  pub domain_tag: String,
}

/// Participant id selection (RTPS 9.6.1.1 well-known unicast ports).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParticipantIndexPolicy {
  /// The first free id in `0..120` (RustDDS default).
  FirstFree,
  /// The first free id in `0..=max` (Cyclone DDS `ParticipantIndex=auto`,
  /// `MaxAutoParticipantIndex`); creation fails if all are taken.
  Auto { max: u16 },
  /// Exactly this id; creation fails if its ports are taken.
  Fixed(u16),
  /// No well-known ports: the unicast listeners get ephemeral ports, so the
  /// participant is reached only through the locators it announces
  /// (Cyclone DDS `ParticipantIndex=none`, its default). `participant_id()`
  /// is then `u16::MAX`.
  Ephemeral,
}

impl ParticipantIndexPolicy {
  /// Ids to try, in order.
  pub fn candidates(&self) -> std::ops::RangeInclusive<u16> {
    match *self {
      ParticipantIndexPolicy::FirstFree => 0..=119,
      ParticipantIndexPolicy::Auto { max } => 0..=max,
      ParticipantIndexPolicy::Fixed(n) => n..=n,
      #[allow(clippy::reversed_empty_ranges)]
      ParticipantIndexPolicy::Ephemeral => 1..=0,
    }
  }
}

/// RTPS port mapping parameters (RTPS 9.6.1.1: PB, DG, PG, d0..d3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PortMapping {
  pub base: u16,
  pub domain_gain: u16,
  pub participant_gain: u16,
  /// SPDP multicast offset.
  pub d0: u16,
  /// SPDP (metatraffic) unicast offset.
  pub d1: u16,
  /// User traffic multicast offset.
  pub d2: u16,
  /// User traffic unicast offset.
  pub d3: u16,
}

impl PortMapping {
  pub const RTPS_DEFAULT: PortMapping = PortMapping {
    base: 7400,
    domain_gain: 250,
    participant_gain: 2,
    d0: 0,
    d1: 10,
    d2: 1,
    d3: 11,
  };

  /// Whether every port of `domain` for participant ids up to `max_pid` fits
  /// in 16 bits.
  pub fn fits(&self, domain: u16, max_pid: u16) -> bool {
    let top = self.base as u32
      + self.domain_gain as u32 * domain as u32
      + [self.d0, self.d1, self.d2, self.d3].into_iter().max().unwrap_or(0) as u32
      + self.participant_gain as u32 * max_pid as u32;
    top <= u16::MAX as u32
  }
}

impl Default for PortMapping {
  fn default() -> Self {
    Self::RTPS_DEFAULT
  }
}

static PORT_MAPPING: std::sync::RwLock<PortMapping> =
  std::sync::RwLock::new(PortMapping::RTPS_DEFAULT);

/// Replace the process-wide port mapping. Call before creating participants;
/// participants that already exist keep their sockets.
pub fn set_port_mapping(m: PortMapping) {
  *PORT_MAPPING.write().unwrap_or_else(|e| e.into_inner()) = m;
}

/// The process-wide port mapping (RTPS defaults unless replaced).
pub fn port_mapping() -> PortMapping {
  *PORT_MAPPING.read().unwrap_or_else(|e| e.into_inner())
}

impl Default for DiscoveryTransportConfig {
  fn default() -> Self {
    Self {
      multicast: true,
      spdp_unicast_peers: Vec::new(),
      ignore_remote_participants: false,
      discovery_servers: Vec::new(),
      participant_properties: Vec::new(),
      announced_vendor_id: None,
      multicast_spdp_only: false,
      participant_index: ParticipantIndexPolicy::FirstFree,
      domain_tag: String::new(),
    }
  }
}

impl DiscoveryTransportConfig {
  pub fn is_discovery_server_client(&self) -> bool {
    !self.discovery_servers.is_empty()
  }

  pub fn is_discovery_server(&self, prefix: GuidPrefix) -> bool {
    self.discovery_servers.iter().any(|s| s.guid_prefix == prefix)
  }

  /// Whether SPDP uses multicast (listen + announce).
  pub fn spdp_multicast(&self) -> bool {
    self.multicast && !self.is_discovery_server_client()
  }

  /// Whether anything but SPDP uses multicast (user-traffic listener,
  /// multicast destinations of SEDP and user writers).
  pub fn data_multicast(&self) -> bool {
    self.spdp_multicast() && !self.multicast_spdp_only
  }
}

static TAG_BUILTIN_SAMPLE_IDENTITY: std::sync::atomic::AtomicBool =
  std::sync::atomic::AtomicBool::new(false);

/// Whether discovery DATA carries the writer's own sample identity in inline
/// QoS (set once a discovery-server client participant exists in this
/// process; Fast DDS servers require it).
pub(crate) fn tag_builtin_sample_identity() -> bool {
  TAG_BUILTIN_SAMPLE_IDENTITY.load(std::sync::atomic::Ordering::Relaxed)
}

/// The vendor id in our RTPS headers, as `[high, low]` packed big-endian.
static WIRE_VENDOR_ID: std::sync::atomic::AtomicU16 =
  std::sync::atomic::AtomicU16::new(u16::from_be_bytes(
    crate::messages::vendor_id::VendorId::THIS_IMPLEMENTATION.vendor_id,
  ));

/// The vendor id for RTPS message headers: RustDDS's own, or
/// `announced_vendor_id` once a participant that sets it exists in this
/// process. The two must agree: a Fast DDS 3 discovery server reads our
/// DATA(p) by the rules of the vendor in the header and ignores it otherwise.
pub(crate) fn wire_vendor_id() -> crate::messages::vendor_id::VendorId {
  crate::messages::vendor_id::VendorId {
    vendor_id: WIRE_VENDOR_ID
      .load(std::sync::atomic::Ordering::Relaxed)
      .to_be_bytes(),
  }
}

pub(crate) fn set_wire_vendor_id(vendor_id: [u8; 2]) {
  WIRE_VENDOR_ID.store(
    u16::from_be_bytes(vendor_id),
    std::sync::atomic::Ordering::Relaxed,
  );
}

pub(crate) fn set_tag_builtin_sample_identity() {
  TAG_BUILTIN_SAMPLE_IDENTITY.store(true, std::sync::atomic::Ordering::Relaxed)
}
