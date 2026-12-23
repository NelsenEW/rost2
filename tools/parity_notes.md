## Environment and middleware configuration

| variable / file | Python `ros2` | rost2 |
|---|---|---|
| `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION` | rcl / rmw | same (Fast DDS, Cyclone DDS, Zenoh) |
| `ROS_AUTOMATIC_DISCOVERY_RANGE`, `ROS_STATIC_PEERS` | rcl + rmw mapping | same mapping per rmw (`tools/e2e/discovery.sh`); `ROS_LOCALHOST_ONLY` too where the installed rcl still reads it (Lyrical does not) |
| `ROS_DISCOVERY_SERVER`, `ROS_SUPER_CLIENT` | Fast DDS | client / super client (`discovery.sh`) |
| `ROS_SECURITY_*` | SROS2 | same (`security.sh`, Fast DDS + Cyclone) |
| `CYCLONEDDS_URI` (Cyclone) | rmw fragment for the discovery options, then the URI | same order; file paths, `file://`, inline XML (implicit `CycloneDDS`/`Domain`, `</>`, unique name prefixes), several `,`-separated sources merged, `Domain` `Id` filtering, `${VAR}` expansion. Honoured: `Interfaces/NetworkInterface` (name, address, network address, `autodetermine`, `multicast`, `presence_required`), deprecated `NetworkInterfaceAddress`, `AllowMulticast` (`false`/`spdp`/`asm`/`ssm`/`true`/`default`, lists, `-x`), the multicast fallback for interfaces without multicast, `Peers` (host, `host:port`, port expansion over `MaxAutoParticipantIndex`), `ParticipantIndex` (`auto`/`none`/N) + `MaxAutoParticipantIndex`, `Discovery/Ports`, `ExternalDomainId`, `Tag`, `SocketReceiveBufferSize@min` (`tools/e2e/vendor_config.sh`) |
| `FASTDDS_DEFAULT_PROFILES_FILE`, `./DEFAULT_FASTDDS_PROFILES.xml` (Fast DDS 2, up to Jazzy: `FASTRTPS` in both; on version 3 the old variable still works, with the same warning), `SKIP_DEFAULT_XML_FILE` (Fast DDS) | default participant profile | default profile: `initialPeersList`, metatraffic unicast/multicast locator lists, UDPv4 `interfaceWhiteList` + `maxInitialPeersRange` with `useBuiltinTransports=false`, `participantID`, `port`, `discoveryProtocol` `CLIENT`/`SUPER_CLIENT`/`NONE` with `discoveryServersList` (`vendor_config.sh`) |
| `ZENOH_SESSION_CONFIG_URI`, `ZENOH_CONFIG_OVERRIDE` | rmw_zenoh | same (`zenoh.sh`) |

Vendor settings rost2 does not reproduce (printed with `ROST2_DEBUG=1`, none of them
changes what a command-line tool discovers on the graphs tested): Cyclone
`SPDPMulticastAddress` other than 239.255.0.1, multicast `Peer` addresses, IPv6, `Transport`
`tcp`, `MaxMessageSize`/`FragmentSize`, `SPDPInterval`/`LeaseDuration` (rost2 keeps its own),
`Tracing`, `Partitioning`, `SharedMemory` (rost2 always uses UDP; Cyclone delivers to it over
UDP), `Security` in the XML (ROS uses `ROS_SECURITY_*`); without a configured interface Cyclone
uses one automatically chosen interface while rost2 announces all of them. Fast DDS: `SERVER`/
`BACKUP` discovery protocol (rost2 cannot be a server), TCP and shared-memory transports (UDPv4
only), data-sharing, QoS profiles from XML (`RMW_FASTRTPS_USE_QOS_FROM_XML`).

## Behaviour differences that are not about arguments

* `--no-daemon` without `--spin-time`: ros2cli spins exactly 0.5 s; rost2 waits until the graph
  is complete (at most 5 s), so it can list more and take longer. An explicit `--spin-time`
  spins that long in both.
* `launch`: `.launch.py` files run on embedded RustPython, so ones that import C extensions
  (rclpy, numpy) cannot load; `OpaqueCoroutine` is not supported; `--debug` prints a subset.
  Python launch's shutdown errors are reproduced (a second Shutdown after ctrl-c with the
  launch_ros node running: "Cannot shutdown a ROS adapter that is not running"; a
  LoadComposableNodes/ChangeState call still waiting for its service at shutdown: "cannot use
  Destroyable because destruction was requested"; exit code 1 in both,
  `tools/e2e/launch_shutdown_rc.sh`), except for `RosTimer`, which does not start the adapter
  in rost2.
* `topic echo` never prints "A message was lost" (RustDDS does not report lost samples).
* `--filter` expressions: no `lambda`, f-strings or dict literals.
* Commands and verbs from Python packages (`ros2cli.command`, `ros2topic.verb`, ... entry points) run
  in the installed Python `ros2`. One that replaces a built-in command or verb is ignored, and so are
  extra `ros2doctor.checks` / `ros2doctor.report` entry points. `rost2-<command>` and
  `rost2-<command>-<verb>` programs on `PATH` are commands too (`tools/e2e/extend.sh`).
* rost2's own nodes (bag player/recorder, launch) do not log to `/rosout`, answer
  `get_type_description` with "no description" and advertise no type hash.
* `.idl`-only interfaces are not supported.
