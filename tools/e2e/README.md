# End-to-end checks

The scripts here run the real Python `ros2` and `rost2` against the same live ROS 2 Lyrical graph
and diff their stdout. They run inside the `rost2-test:lyrical-full` image (ROS 2 Lyrical, demo nodes,
`rmw_fastrtps_cpp`, `rmw_cyclonedds_cpp`, `rmw_zenoh_cpp`, rosbag2 MCAP), with the `rost2` binary
mounted at `/rost2`.

Every container needs its own `ROS_DOMAIN_ID` so parallel runs do not see each other's graphs.
Copy the binary somewhere private first, because another build can overwrite `target/`.

## Fast DDS (default RMW)

```sh
cp target/debug/rost2 /tmp/rost2-e2e
docker run --rm -e ROS_DOMAIN_ID=101 \
  -v /tmp/rost2-e2e:/rost2:ro -v $PWD/tools:/tools:ro \
  rost2-test:lyrical-full bash /tools/e2e/compare.sh
```

## Cyclone DDS

Set `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` for the whole container. The scenario nodes, the
Python `ros2` commands and the Python daemon then all use Cyclone. `rost2` itself always
speaks DDS through RustDDS: every `RMW_IMPLEMENTATION` other than `rmw_zenoh_cpp` selects the
DDS backend (`crates/rost2/src/backend.rs`). Services detect a Cyclone server from the vendor
id in its GUID and switch to Cyclone's request/reply framing (`crates/rost2-dds/src/service.rs`).

```sh
docker run --rm -e ROS_DOMAIN_ID=121 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v /tmp/rost2-e2e:/rost2:ro -v $PWD/tools:/tools:ro \
  rost2-test:lyrical-full bash /tools/e2e/compare.sh
```

`compare.sh --rmw rmw_cyclonedds_cpp` does the same when the variable cannot be set on the
container. It must be set before the scenario nodes start, which the flag handles.

## rmw_zenoh

```sh
docker run --rm -e ROS_DOMAIN_ID=161 -e RMW_IMPLEMENTATION=rmw_zenoh_cpp \
  -v /tmp/rost2-e2e:/rost2:ro -v $PWD/tools:/tools:ro \
  rost2-test:lyrical-full bash /tools/e2e/zenoh.sh
```

## DDS transport regressions

`transport.sh [large] [small] [race]` checks message delivery rather than output: 1 MB messages
each way and into `bag record`, 1000 Hz small messages, and first-sample delivery of `topic pub -1`,
`bag play`, `service call` and `action send_goal` with the CPU saturated (`REPS`, default 20). Run
it with `--cpus 3` so the CPU hogs stay inside the container. `tools/bench/echo/check.sh` compares
echo throughput with Python `ros2`.

## Knobs

| variable      | effect |
|---------------|--------|
| `SKIP_ISHOW=1` | skip the slow `interface show` sweep over every installed interface (it does not depend on the RMW) |
| `CMD_TIMEOUT` | per-command timeout in seconds (default 20) |
| `DIFF_LINES`  | diff lines printed per failing check (default 12) |
| `OUT`         | where both tools' outputs are kept (default `/tmp/e2e`) |

## DDS vendor configuration on a robot-style network

`vendor_config.sh <rost2-binary>` runs on the host. It creates a private `10.42.0.0/24` LAN
(computer A = 10.42.0.1, B = 10.42.0.2, like a two-computer robot) plus a second network on both
containers, and blocks multicast between them (`tc` egress drop of 224.0.0.0/4; multicast inside a
container still works, which the script checks first). A runs talker, add_two_ints_server and
parameter_blackboard, B a listener, all with the robot profile in `vendor_fixtures/` (interface
pinned to the LAN address, `AllowMulticast=spdp`, the other computer as unicast peer,
`ParticipantIndex=auto`, `MaxAutoParticipantIndex=120`). On B, each scenario sets a configuration
for the command-line tools only and compares Python `ros2` and rost2 (`node list`, `topic list -t`,
`service list`, `topic echo --once`, `param list`, `service call`, `param get`, `node info`), with
assertions that the scenario does (or does not) reach A's nodes:

* Cyclone: profile as a path, as `file://`, inline; two sources merged; an override source;
  abbreviated inline XML with the deprecated `NetworkInterfaceAddress`; interface by name with
  `AllowMulticast=false`; `${VAR}` expansion; peers with explicit ports; `Domain` id matching and
  not matching; pinned without peers; no configuration; `ROS_STATIC_PEERS`; a missing file.
* Fast DDS: `FASTDDS_DEFAULT_PROFILES_FILE` (UDPv4 allowlist + initial peer), the
  `./DEFAULT_FASTDDS_PROFILES.xml` in the working directory, `SKIP_DEFAULT_XML_FILE=1`, none.

`KEEP=1` leaves the two containers running for manual checks; `OUTDIR` keeps both tools' outputs.
