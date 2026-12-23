// These constants are from RTPS spec Section 9.6.2.3 Default Port Numbers.
// rost2 patch: they can be replaced process-wide (Cyclone DDS
// `Discovery/Ports`, Fast DDS `<port>`), see
// `crate::discovery::transport_config::PortMapping`.

use crate::discovery::transport_config::PortMapping;

fn pm() -> PortMapping {
  crate::discovery::transport_config::port_mapping()
}

fn port(base: u32) -> u16 {
  // RTPS port numbers are 16 bit; a configuration that overflows is reported
  // by `PortMapping::validate` before any participant is created.
  base.min(u16::MAX as u32) as u16
}

pub fn spdp_well_known_multicast_port(domain_id: u16) -> u16 {
  let m = pm();
  port(m.base as u32 + m.domain_gain as u32 * domain_id as u32 + m.d0 as u32)
}

pub fn spdp_well_known_unicast_port(domain_id: u16, participant_id: u16) -> u16 {
  let m = pm();
  port(
    m.base as u32
      + m.domain_gain as u32 * domain_id as u32
      + m.d1 as u32
      + m.participant_gain as u32 * participant_id as u32,
  )
}

pub fn user_traffic_multicast_port(domain_id: u16) -> u16 {
  let m = pm();
  port(m.base as u32 + m.domain_gain as u32 * domain_id as u32 + m.d2 as u32)
}

pub fn user_traffic_unicast_port(domain_id: u16, participant_id: u16) -> u16 {
  let m = pm();
  port(
    m.base as u32
      + m.domain_gain as u32 * domain_id as u32
      + m.d3 as u32
      + m.participant_gain as u32 * participant_id as u32,
  )
}


/// Default number of same-host participant slots probed by unicast SPDP
/// "localhost peers". SPDP is additionally sent to
/// `127.0.0.1:spdp_well_known_unicast_port(domain, pid)` for
/// `pid in 0..SPDP_LOCALHOST_PEER_COUNT`, so that two participants on the same
/// host discover each other even when there is no external network and
/// multicast on the loopback interface is unavailable (the Linux default for
/// `lo`). See `src/rtps/loopback_same_host_design.md`.
pub const SPDP_LOCALHOST_PEER_COUNT: u16 = 12;
