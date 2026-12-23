# rost2 patches to RustDDS 0.15.1

Vendored from crates.io `rustdds` 0.15.1 (Apache-2.0, Atostek Oy) with examples,
tests, CI, maintenance and interop scripts removed. Changes (intended for upstream):

1. `src/rtps/constant.rs`: `PREEMPTIVE_ACKNACK_PERIOD` 5 s -> 200 ms.
2. `src/rtps/rtps_writer_proxy.rs`, `src/rtps/reader.rs`: periodic pre-emptive
   ACKNACKs target writers that have not had a HEARTBEAT processed yet
   (`awaiting_first_heartbeat`) instead of writers with no cached changes.

Effect: a Reliable reader joining a Fast DDS writer whose sequence numbers are
already advanced receives data within ~0.2 s instead of up to 3 s (the Fast DDS
heartbeat period), because the initial pre-emptive ACKNACK can be dropped when
it races the remote writer's SEDP matching.
3. `src/discovery/sedp_messages.rs`: keep the History QoS (`PID_HISTORY`) from
   remote SEDP data in `Publication/SubscriptionBuiltinTopicData` and return it
   from `qos()`. Cyclone DDS sends it (rmw_cyclonedds_cpp reports e.g.
   `KEEP_LAST (7)` in `ros2 topic info -v`); Fast DDS does not (`UNKNOWN`).
   Our own SEDP output is unchanged (the field is not re-advertised).
4. Discovery reach (`src/discovery/transport_config.rs`, `DomainParticipantBuilder::discovery_transport`):
   the knobs ROS 2 rmws derive from `ROS_AUTOMATIC_DISCOVERY_RANGE`,
   `ROS_STATIC_PEERS`, `ROS_LOCALHOST_ONLY`.
   * `multicast: false` skips the SPDP/user multicast listeners (and with them
     every multicast announcement), `src/dds/participant.rs`.
   * `spdp_unicast_peers` are extra SPDP destinations of the SPDP writer next to
     the localhost peers, `src/rtps/dp_event_loop.rs` `add_local_writer`.
   * `ignore_remote_participants` drops every remote DATA(p) in
     `Discovery::spdp_receive` (range OFF).
5. Fast DDS Discovery Server client (`discovery_servers` non-empty), modelled on
   Fast DDS 2.14 `PDPClient`/`EDPClient`:
   * SPDP writer/reader become RELIABLE (writer TRANSIENT_LOCAL) and are matched
     at start-up with the servers' SPDP endpoints through a placeholder
     participant entry per server (`Discovery::initialize_participant`); the
     server's real DATA(p) then brings its SEDP endpoints.
   * SPDP/SEDP proxies are only created for servers; other participants (whose
     DATA(p) the server relays) only get the participant-message endpoints
     (`DPEventLoop::update_participant`). No localhost/static SPDP peers.
   * Participant leases are not enforced (relayed participants are removed by
     the server's DATA(Up)), `Discovery::participant_cleanup`.
   * Our DATA(p) announces `announced_vendor_id` (eProsima; the server drops
     other vendors) and a `PID_PROPERTY_LIST` with `participant_properties`
     (`PARTICIPANT_TYPE`, `DS_VERSION`), `src/discovery/spdp_participant_data.rs`.
   * SPDP/SEDP DATA carry the writer's own sample identity as inline-QoS
     `PID_RELATED_SAMPLE_IDENTITY` (the server ignores DATA without one),
     `src/rtps/message.rs` `data_msg`, enabled process-wide once a client
     participant exists.
6. DDS-Security observability for ROS service clients:
   `SecurityPlugins` records which (local, remote) endpoint pairs have received
   the remote's crypto tokens, exposed as `DomainParticipant::remote_endpoint_keyed`
   (a remote sends them once it has matched our endpoint; Fast DDS only reports
   a secure match at that point). `AuthenticationStatus` is re-exported so
   participant status events can be matched on.
7. `src/security/cryptographic/cryptographic_builtin/crypto_transform.rs`
   `decode_serialized_payload`: for AES-GCM payloads the CryptoFooter is
   located after the length-prefixed CryptoContent instead of at the end of
   the buffer. Fast DDS pads the DATA submessage after the footer when the
   ciphertext length is not a multiple of 4, so e.g. a `list_parameters`
   reply from a secured Fast DDS node failed authentication ("ring
   Unspecified") and was dropped.
8. No multicast sends with multicast off: reader proxies of discovered
   participants/readers lose their multicast locators when the transport
   config disables multicast (`DPEventLoop::update_participant`,
   `remote_reader_discovered`). Otherwise our SPDP (preferring a peer's
   multicast locator) reached participants outside a LOCALHOST range.
9. PKI-DH handshake interop with Cyclone DDS
   (`src/security/authentication/authentication_builtin/{types,authentication}.rs`):
   algorithm-name binary properties are compared without a trailing NUL
   (Cyclone sends `ECDH+prime256v1-CEUM\0`; the bytes stay as received since
   they are hashed), and `dh1`/`dh2` are optional in the final handshake token
   (spec Table 51), as is `dh1` in the reply token (Table 50); Cyclone omits
   them and each side already has its own.
10. Participant USER_DATA: `SpdpDiscoveredParticipantData::user_data` keeps a
    remote participant's raw `PID_USER_DATA` (ROS 2 rmws announce
    `enclave=<path>;`), exposed by
    `DomainParticipant::discovered_participants_user_data` (our own USER_DATA
    is still not announced).
11. `src/security/cryptographic/cryptographic_builtin/key_material.rs`: a second
    (payload-only) key material of transformation kind NONE is not sent in
    datawriter crypto tokens. Cyclone DDS rejects a NONE key material for an
    endpoint whose submessage protection is not NONE ("Invalid Crypto token"),
    which left Cyclone unable to decode RustDDS's secure SEDP.
12. `src/network/util.rs`: announce the loopback unicast locator only when no
   other IPv4 interface exists (as Fast DDS and Cyclone DDS do). Fast DDS sends
   every datagram to every unicast locator a reader announces, so announcing
   127.0.0.1 next to the NIC address doubled every DATA_FRAG into the same
   socket. Test: `util::tests::unicast_locators_skip_loopback_unless_alone`.
13. `src/rtps/reader.rs`, `src/rtps/constant.rs` (`HEARTBEAT_RESPONSE_DELAY`,
   5 ms): while a fragmented sample a HEARTBEAT announces is still being
   reassembled, answer after the delay, from the state at that time, folding
   in later HEARTBEATs (RTPS heartbeatResponseDelay). Fast DDS piggybacks a
   HEARTBEAT on every DATA_FRAG, and the immediate NACK_FRAG for fragments
   still in flight made it resend them, each resend carrying another
   HEARTBEAT: a retransmission storm (3500 NACK_FRAGs in 5 s for 1 MB at
   30 Hz). Other answers stay immediate.
14. `src/network/rx_thread.rs`, `src/rtps/dp_event_loop.rs`: a dedicated
   thread drains the UDP listeners into a byte-bounded queue (64 MiB) and
   wakes the event loop. The loop used to read its sockets between processing
   everything else; the kernel buffer (capped by `net.core.rmem_max`, ~416 KiB
   effective by default) holds 7 of the 16 datagrams of a 1 MB Fast DDS sample
   (Cyclone: ~750 x 1.4 KiB), so every burst overflowed it.
15. `src/rtps/writer_send_buffer.rs`, `src/rtps/writer.rs`,
   `src/dds/{with_key,no_key}/datawriter.rs`:
   `DataWriter::wait_for_readers_confirmed` (every matched reliable reader has
   sent an ACKNACK) and `DataWriter::wait_for_transmitted` (every written
   sample is on the wire). Cyclone DDS drops DATA from writers it has not
   matched, and a VOLATILE Cyclone reader starts after the first HEARTBEAT it
   sees, so a sample written as soon as *we* matched the reader is lost.
   Test: `writer_send_buffer::tests::wait_for_readers_confirmed_waits_for_first_acknack`.
16. `src/dds/participant.rs`, `src/discovery/discovery.rs`, built-in writers in
   `src/rtps/writer.rs`: `DomainParticipant::wait_for_participants_to_know_local`
   waits until the participants of given remote endpoints have acknowledged our
   SEDP announcements (per-participant acknowledgement frontiers of the
   DCPSPublication/DCPSSubscription writers). This is the only proof that a
   BEST_EFFORT reader can receive our first sample, and that a service server
   can send its reply to our reader. With DDS-Security an acknowledgement on
   DCPSPublicationsSecure/DCPSSubscriptionsSecure counts too (protected
   endpoints are announced there); without that, every secured command waited
   the full timeout.
17. `src/rtps/writer.rs` (`HeartbeatSoon`): after a reader matches, send extra
   HEARTBEATs at 100 ms, doubling up to the 1 s slow period, until all readers
   acknowledge. The initial HEARTBEAT is lost when the reader's participant has
   not processed our SPDP yet, and SEDP towards Cyclone then waited ~0.9 s for
   the next periodic one.
18. `src/test/test_data.rs`: add the `history` field from patch 3 so the
   crate's unit tests compile again.
19. `src/network/util.rs` (`path_mtu_payload_for_peer`): a peer at one of our
   own addresses is on this host and reached over loopback, so it gets the
   loopback MTU budget (64 KiB datagrams) instead of the NIC's 1.4 KiB.
   Test: `util::tests::path_mtu_own_address_uses_loopback_mtu`.
20. `src/rtps/constant.rs`, `src/rtps/writer.rs`: `FRAGMENT_SIZE` 256 -> 1344
   (Cyclone DDS's default) and repair rounds that pack contiguous requested
   fragments into DATAFRAGs of the datagram budget, up to 256 KiB per round
   (was 8 single 256-byte fragments, 2 KiB per 10 ms round). A NACK_FRAG names
   at most 256 fragments, so a reader could request 64 KiB of a sample per
   round; rost2 topic pub of 1 MB at 30 Hz reached a Python echo 7-14 times
   out of 60, now 53-60.
21. `src/dds/ddsdata.rs`, `src/dds/with_key/datawriter.rs`, `src/rtps/message.rs`:
   `DataWriter::dispose` also sends the instance's key hash as inline
   `PID_KEY_HASH` (DDSData::DisposeByKey gains `key_hash`). Fast DDS
   identifies the disposed instance of SEDP DATA(w)/DATA(r) and SPDP DATA(p)
   only by PID_KEY_HASH (captured from rclpy's exit: D=0, K=0, KEY_HASH =
   GUID, STATUS_INFO = 3); without it it ignored our shutdown disposals and
   Python `ros2 topic info` / `service info` kept a rost2 process's endpoints
   for ~50 s, until the lease expired (Cyclone already accepted the
   serialized key). Test: `message::tests::dispose_carries_inline_key_hash`;
   e2e: `tools/e2e/transport.sh exit`.

All 711 unit tests of the vendored crate pass (`cargo test --lib` on a copy of
the crate with its own `[workspace]`, since it is not a workspace member).
Executable regressions for 12-21: `tools/bench/echo/check.sh` and
`tools/e2e/transport.sh`.
22. Secured Cyclone peers:
    * `DomainParticipant::discovered_participant_vendor`: the vendor id from a
      participant's SPDP data. With DDS-Security the GUID prefix comes from the
      identity certificate, so its first bytes no longer name the vendor (rost2
      chose the wrong service request/reply framing for Cyclone).
    * `DomainParticipant::participants_authenticating` (discovery DB
      authentication statuses) for graph settling.
    * PKI-DH `process_handshake` rejects a message that does not fit the
      current handshake state before moving the state out, so a duplicate or
      late resend no longer wipes an in-progress or completed handshake.
    * The ParticipantStatelessMessage reader keeps 256 samples (the writer's
      KEEP_LAST 1 is what the spec requires of writers): handshake messages from
      several remotes arriving before Discovery takes them overwrote each
      other, and a lost final handshake message left that remote
      unauthenticated for good (Cyclone never resends it).
    * SPDP is re-announced at 0.4/1/2/3.5 s after start-up.
23. Secure publishing waits for our keys at the reader:
    `DomainParticipant::wait_for_remote_endpoints_keyed(local, remotes, max_wait)`
    returns once every remote endpoint's participant has acknowledged the
    ParticipantVolatileMessageSecure sample that carried our crypto tokens for
    `local` (sequence numbers recorded per (local, remote) in
    `SecurityPlugins::record_sent_endpoint_tokens`, acknowledgement read from the
    volatile writer's send buffer, `WriterSendBuffer::participant_acked`). A
    reader that receives a sample before it has the writer's tokens drops it
    while still acknowledging it at the RTPS level.
24. `src/rtps/message_receiver.rs` (`note_life_sign`): any message decoded from
    a remote participant renews its participant lease (at most once a second),
    not only its SPDP DATA(p), as Cyclone DDS does. Under load a few lost
    multi-kB secure SPDP datagrams expired a participant; its re-authentication
    is never repeated by the remote, so it vanished from the graph for good.
25. `src/rtps/writer.rs` (`address_to_reader`): every message of the
    ParticipantVolatileMessageSecure writer goes to one reader only, with an
    INFO_DST naming it and its entity id as readerId (instead of UNKNOWN) in
    DATA/GAP/HEARTBEAT. Cyclone DDS filters its volatile-secure reader on the
    destination GUID and ignores HEARTBEATs/GAPs not addressed to that GUID,
    so a key-exchange sample dropped because it arrived before Cyclone had
    finished the handshake was never requested again: the remote never matched
    our secure SEDP readers (whole nodes missing from the graph) or never got
    the keys of our service client's endpoints (no reply).
26. `heard_from_writer(writer)` on `DataReader`/`SimpleDataReader`
    (`TopicCache::heard_from_writer`): whether a reliable reader has processed a
    HEARTBEAT, DATA or GAP from `writer`, i.e. the writer has matched it.
27. `src/rtps/writer.rs` (`heartbeat_last_sn`): a HEARTBEAT announces sequence
    numbers up to the last sample already handed to the network (or the one in
    the same datagram), never samples still queued. A Cyclone DDS VOLATILE
    reader of a non-Cyclone writer starts after the last sequence number of the
    first HEARTBEAT it sees: a periodic HEARTBEAT that announced a just-written
    service request before its DATA went out made Cyclone skip (and acknowledge)
    the request, so the call never got a reply.
28. Vendor discovery configuration (Cyclone DDS `CYCLONEDDS_URI`, Fast DDS XML
    profiles), `src/discovery/transport_config.rs`:
    * `ParticipantIndexPolicy` (`FirstFree` = the old `0..120` loop, `Auto { max }`
      = Cyclone `ParticipantIndex=auto` + `MaxAutoParticipantIndex`, `Fixed(n)`,
      `Ephemeral` = Cyclone's default `none`: no well-known unicast ports),
      `src/dds/participant.rs`. Creation fails with "Failed to find a free
      participant index" when the range is exhausted, as Cyclone does.
    * `PortMapping` / `set_port_mapping`: RTPS PB/DG/PG/d0..d3 are process-wide
      settings instead of constants (`src/network/constant.rs`).
    * `multicast_spdp_only` (Cyclone `AllowMulticast=spdp`; Fast DDS default):
      SPDP keeps its multicast listener and destination, nothing else does (no
      user-traffic multicast listener, no multicast locators for SEDP or user
      writers' reader proxies), `src/rtps/dp_event_loop.rs`.
    * `domain_tag`: announced as `PID_DOMAIN_TAG` (0x4014) and remote
      participants with another tag are ignored before authentication starts
      (`src/discovery/{spdp_participant_data,discovery}.rs`).
    * An interface explicitly selected through `only_networks` is used for
      multicast even without IFF_MULTICAST (Linux `lo`), as Cyclone's
      `<NetworkInterface multicast="true"/>`; callers turn multicast off for
      a selected interface that must not multicast. Test:
      `util::tests::multicast_on_explicitly_selected_non_multicast_interface`.
    * SEDP DATA(w) announces the user-traffic listener's real port (it falls
      back to an ephemeral one when the well-known port is taken), kept in
      `DomainParticipantInner::user_traffic_port`. (A first version read the
      participant's locator table here instead, which made every `topic pub`
      wait out its 2 s flush timeout: 2114 ms vs 120 ms per `topic pub -1`.)
29. `src/rtps/writer.rs`, `src/rtps/rtps_reader_proxy.rs`: NACK_FRAG bounds.
    Fragment numbers outside `1..=num_frags` of a sample we still hold are
    ignored (`mark_frags_requested_within`), and `frags_per_datafrag`
    returns 0 for an out-of-range start instead of computing
    `num_frags - (start - 1)` with wrap-around. Before, fragment 0 underflowed
    the bitmap index and a far-away fragment number grew the request bitmap
    to that size (up to 2^32 bits, 512 MiB) from a single datagram. Tests:
    `nackfrag_bounds_tests::nack_frag_outside_sample_is_ignored`,
    `writer::tests` (`frags_per_datafrag` out-of-range cases).
30. `src/rtps/message_receiver.rs` (patch 24 hardening): with DDS-Security,
    only a message whose SRTPS protection verified renews the sender's
    participant lease; an unprotected datagram can carry any GUID prefix and
    kept departed participants alive. Without security nothing is
    authenticated (a forged SPDP DATA(p) renews a lease as well), so any
    message still counts. `life_signs_sent` is bounded: entries older than the
    1 s rate limit are dropped once it reaches 1024, and a flood of distinct
    prefixes within one second clears it. Test:
    `life_sign_tests::life_signs_rate_limited_and_bounded`.
31. `src/discovery/{discovery,discovery_db}.rs`: a discovery-server client
    enforces the servers' participant leases (`participant_cleanup_where`);
    relayed participants are still not lease-checked (Fast DDS
    `should_check_lease_duration_ = false`, departures come as the server's
    DATA(Up)). A server whose lease expires is replaced by its placeholder
    again, so the client keeps announcing to it until it returns. Test:
    `discovery_db::tests::discdb_participant_cleanup_where_selects`.
32. `src/discovery/discovery_db.rs`: `update_authentication_status` is
    `#[cfg(feature = "security")]` (the crate did not build without the
    `security` feature).

33. `src/rtps/reader.rs`: a HEARTBEAT that arrives before the writer is matched
    (the remote matched us first; its SEDP DATA(w) reaches us later) is kept
    (`early_heartbeats`, at most 64, 10 s) and used when the writer proxy is
    created: the reader starts at its `first_sn` (user-defined VOLATILE
    readers after its `last_sn`, as Cyclone DDS readers do; built-in ones
    never skip, since the DDS-Security volatile channel carries key material
    written for us before we matched the writer: skipping it broke secured
    Cyclone graphs in 2 of 3 runs) and answers it. Before, the proxy
    started at sequence number 1 and only sent a pre-emptive ACKNACK, which
    requests nothing; a Fast DDS service server's reply writer, whose earlier
    replies went to other clients, never sends or GAPs those, so our reply
    (sample n > 1) was withheld until the writer's next periodic HEARTBEAT:
    `service call` / `param get` against Fast DDS took 3.2-4.2 s instead of
    0.25 s. Likewise user DATA dropped for an unmatched writer is remembered
    (`early_data`) and a user-defined VOLATILE reader starts after it: Fast
    DDS starts sending to us before its SEDP DATA(w) reaches us, and the first
    deliverable sample then waited for the repair of those (`topic echo
    --once` on Fast DDS: 0.62 s -> 0.17-0.28 s). Test:
    `reader::tests::early_heartbeat_applied_on_match`.

34. `src/rtps/reader.rs`, `src/rtps/rtps_writer_proxy.rs`: the first HEARTBEAT
    after the match also sets the start of a user-defined VOLATILE topic
    reader (33 covered only one from before it). A Cyclone writer with an
    unresponsive matched reader keeps and announces its whole KEEP_LAST
    history; we requested it and got up to `depth` old samples in a burst.
    Also, DATA addressed to this reader (`readerId`) that was dropped before
    the match is requested again instead of skipped (33 skipped it): Fast DDS sends to us as soon as its
    side has matched, so the first sample published then was lost.
35. `src/dds/participant.rs`: `DomainParticipant::departure()` /
    `Departure::leave`: announce our departure on exit paths that cannot drop
    the participant (signals, `process::exit`).
36. `src/structure/dds_cache.rs`, `src/dds/with_key/simpledatareader.rs`: a
    sample taken by the only DataReader of a topic leaves the TopicCache.
    Before, the last `depth` samples stayed: recording 1 MB messages with
    rosbag2's depth of 1000 held 1 GB.
37. `src/discovery/transport_config.rs` `wire_vendor_id`, `src/rtps/dp_event_loop.rs`:
    Fast DDS 3 discovery servers. RTPS headers carry `announced_vendor_id`
    too (the server parses DATA(p) by the header's vendor), and a server at a
    loopback address gets our first DATA(p) (loopback locators were held back
    until the server had spoken, which it only does in reply).
38. `src/dds/participant.rs` `join_from_drop`: a participant thread that holds
    the last reference for a moment (it upgraded its weak one while the
    application dropped its own) no longer joins itself, which panicked with
    "failed to join thread: Resource deadlock avoided" about once in 20 000
    short-lived participants.

Test status (2026-12-13): `cargo test --lib --features security
-- --test-threads=1` on a copy of the crate with its own `[workspace]`:
726/726 (upstream-patched baseline 721/721). With parallel test threads a few
socket tests (`dw_dispose_test`, `discovery_reader_data_test`,
`udpl_multicast_address`, ...) fail intermittently on a busy host in both the
old and the new tree (fixed UDP ports shared between tests).
