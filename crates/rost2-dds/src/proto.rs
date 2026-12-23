//! Protocol constants from the RTPS / DDS-RPC specifications and the ROS 2
//! RMW implementations.

/// RTPS GUID = 12-byte GuidPrefix + 4-byte EntityId (RTPS 2.5 §8.2.4).
/// ROS uses the GUID as the 16-byte endpoint GID.
pub const GUID_PREFIX_LEN: usize = 12;
pub const GID_LEN: usize = 16;

/// Vendor IDs occupy the first two bytes of a GuidPrefix by convention
/// (OMG vendor id registry; https://www.dds-foundation.org/dds-rtps-vendor-and-product-ids/).
pub const VENDOR_EPROSIMA: [u8; 2] = [0x01, 0x0f];
pub const VENDOR_ECLIPSE_CYCLONE: [u8; 2] = [0x01, 0x10];

/// The participant (GuidPrefix) part of a GID.
pub fn prefix(gid: &[u8; GID_LEN]) -> [u8; GUID_PREFIX_LEN] {
    gid[..GUID_PREFIX_LEN].try_into().unwrap()
}

pub fn vendor(gid: &[u8; GID_LEN]) -> [u8; 2] {
    [gid[0], gid[1]]
}

/// rmw_cyclonedds request/reply header: `{ uint64 client_id; int64 seq; }`
/// prepended to the CDR body (rmw_cyclonedds_cpp `cdds_request_header_t`).
pub const CYCLONE_HEADER_LEN: usize = 16;
