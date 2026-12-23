#!/bin/bash
# rmw_zenoh_cpp compatibility checks (run inside rost2-test:lyrical-full, rost2 at /rost2):
#   docker run --rm -e ROS_DOMAIN_ID=161 -e RMW_IMPLEMENTATION=rmw_zenoh_cpp -v $PWD/target/debug/rost2:/rost2:ro -v $PWD/tools:/tools:ro rost2-test:lyrical-full bash /tools/e2e/zenoh.sh
# Runs inside rost2-test:lyrical-full with RMW_IMPLEMENTATION=rmw_zenoh_cpp.
source /opt/ros/$ROS_DISTRO/setup.bash
# zenoh-c logs its warnings/errors on stdout; drop them from Python's output.
ros2() { command ros2 "$@" | sed $'/^\e\[2m[0-9]\{4\}-/d'; return ${PIPESTATUS[0]}; }
ros2 run rmw_zenoh_cpp rmw_zenohd >/dev/null 2>&1 & sleep 4
ros2 run demo_nodes_cpp talker >/dev/null 2>&1 &
ros2 run demo_nodes_cpp add_two_ints_server >/dev/null 2>&1 &
ros2 run action_tutorials_cpp fibonacci_action_server >/dev/null 2>&1 &
sleep 3
for c in "topic list" "topic list -t" "topic list -v" "topic info /chatter" "topic info -v /chatter" "topic type /chatter" "node list" "node info /talker" "service list" "service list -t" "service type /add_two_ints" "action list" "action list -t" "param list /talker"; do
  diff <(ros2 $c 2>&1) <(/rost2 $c 2>&1) && echo "PASS $c" || echo "FAIL $c"
done
echo "--- echo --once"; timeout 10 /rost2 topic echo /chatter --once
echo "--- echo --field"; timeout 10 /rost2 topic echo /chatter --once --field data
echo "--- echo --csv"; timeout 10 /rost2 topic echo /chatter --once --csv
echo "--- echo -i"; timeout 10 /rost2 topic echo /chatter --once -i | head -3
echo "--- hz"; timeout 5 /rost2 topic hz /chatter
echo "--- service call"; timeout 10 /rost2 service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 1, b: 2}"
echo "--- pub -1"; (timeout 8 ros2 topic echo /from_rost2 std_msgs/msg/String --once > /tmp/echo1.txt &) ; sleep 2; timeout 10 /rost2 topic pub -1 /from_rost2 std_msgs/msg/String "{data: hi}"; sleep 1; echo "python echo got:"; cat /tmp/echo1.txt
echo "--- pub -t 3"; (timeout 10 ros2 topic echo /from_rost2b std_msgs/msg/String > /tmp/echo2.txt &) ; sleep 2; timeout 10 /rost2 topic pub -t 3 -r 5 /from_rost2b std_msgs/msg/String "{data: hey}" >/dev/null; sleep 1; echo "python echo got $(grep -c hey /tmp/echo2.txt) msgs"
echo "--- pub no subscriber hash (computed)"; (timeout 8 ros2 topic echo /pose_t geometry_msgs/msg/PoseStamped --once > /tmp/echo3.txt &) ; sleep 2; timeout 10 /rost2 topic pub -1 /pose_t geometry_msgs/msg/PoseStamped "{header: {frame_id: map}}" >/dev/null; sleep 1; grep frame_id /tmp/echo3.txt
echo "--- param get"; timeout 10 /rost2 param get /talker use_sim_time; ros2 param get /talker use_sim_time
echo "--- param set"; timeout 10 /rost2 param set /talker use_sim_time true; timeout 10 /rost2 param get /talker use_sim_time
echo "--- topic info -v /from_rost2 visibility"; (timeout 6 /rost2 topic pub -r 2 /vis std_msgs/msg/String "{data: x}" >/dev/null &); sleep 2; ros2 topic info -v /vis | head -12
echo "--- timing"; time /rost2 topic list >/dev/null

# ---- verbs that used to hand off to Python on Zenoh --------------------------
# ROST2_PYTHON_ROS2 points nowhere, so a Python fallback fails loudly instead
# of passing by running the reference implementation.
R="env ROST2_PYTHON_ROS2=/nonexistent/python-ros2 /rost2"
# check NAME PYTHON_OUT ROST2_OUT [MUST_CONTAIN]: identical, non-empty output
# (and containing MUST_CONTAIN), so two identical failures do not pass.
check() {
  # zenoh-c's own log lines (e.g. a slow scouting) are not the tool's output
  set -- "$1" "$(sed $'/^\e\\[2m[0-9]\\{4\\}-/d' <<<"$2")" "$(sed $'/^\e\\[2m[0-9]\\{4\\}-/d' <<<"$3")" "$4"
  if [ -n "$2" ] && [ "$2" = "$3" ] && { [ -z "$4" ] || grep -qF -- "$4" <<<"$3"; }; then echo "PASS $1"
  else echo "FAIL $1"; diff <(echo "$2") <(echo "$3") | head -20; [ -n "$4" ] && echo "(expected to contain: $4)"; fi
}

echo "--- service echo (no introspection)"
py=$(timeout -s INT -k 2 4 env --default-signal=INT ros2 service echo /add_two_ints 2>&1 | head -1)
rs=$(timeout -s INT -k 2 4 env --default-signal=INT $R service echo /add_two_ints 2>&1 | head -1)
check "service echo no-publishers message" "$py" "$rs" "No publishers on topic"
echo "$rs"
# Unknown service without a type: ros2service.api.get_service_class errors
# (the name is matched as typed, so a relative name is not found either).
for s in /nosrv add_two_ints; do
  py=$(timeout -k 2 10 ros2 service echo $s 2>&1; echo "exit=$?")
  rs=$(timeout -k 2 10 $R service echo $s 2>&1; echo "exit=$?")
  check "service echo unknown service ($s)" "$py" "$rs" "Cannot find type for '$s'"
done

echo "--- service echo (introspection contents)"
# Namespaced so the demo's /add_two_ints does not clash with the server above.
ros2 run demo_nodes_cpp introspection_service --ros-args -r __ns:=/intro -p service_configure_introspection:=contents >/dev/null 2>&1 &
ros2 run demo_nodes_cpp introspection_client --ros-args -r __ns:=/intro -p client_configure_introspection:=contents >/dev/null 2>&1 &
sleep 3
# Client and server events interleave differently per subscriber, so compare
# the set of distinct lines with per-event values (stamps, gids, sequence
# numbers, operands) masked.
mask() { sed -E 's/-?[0-9]+/N/g' | sort -u; }
py=$(timeout -s INT -k 2 5 env --default-signal=INT ros2 service echo /intro/add_two_ints 2>/dev/null | mask)
rs=$(timeout -s INT -k 2 5 env --default-signal=INT $R service echo /intro/add_two_ints 2>/dev/null | mask)
check "service echo event lines" "$py" "$rs" "event_type: RESPONSE_SENT"
timeout -s INT -k 2 3 env --default-signal=INT $R service echo /intro/add_two_ints 2>&1 | head -4

echo "--- topic delay"
ros2 topic pub -r 20 /stamped geometry_msgs/msg/PointStamped "{header: {stamp: now, frame_id: d}}" >/dev/null 2>&1 &
sleep 3
dmask() { sed -E 's/[0-9]+\.[0-9]+/X/g; s/window: [0-9]+/window: W/'; }
py=$(timeout -s INT -k 2 4 env --default-signal=INT ros2 topic delay /stamped 2>&1 | head -2 | dmask)
rs=$(timeout -s INT -k 2 4 env --default-signal=INT $R topic delay /stamped 2>&1 | head -2 | dmask)
check "topic delay format" "$py" "$rs" "average delay: X"
timeout -s INT -k 2 3 env --default-signal=INT $R topic delay /stamped 2>&1 | head -2

echo "--- action send_goal"
ATYPE=$(ros2 action list -t | sed -n 's|^/fibonacci \[\(.*\)\]$|\1|p')
idmask() { sed -E 's/(Goal accepted with ID: )[0-9a-f]{32}/\1<id>/'; }
py=$(timeout -k 2 30 ros2 action send_goal -f /fibonacci "$ATYPE" "{order: 4}" 2>/dev/null | idmask)
rs=$(timeout -k 2 30 $R action send_goal -f /fibonacci "$ATYPE" "{order: 4}" 2>&1 | idmask)
# Python sometimes prints the first feedback before "Goal accepted": compare the lines, not their order.
check "action send_goal -f" "$(sort <<<"$py")" "$(sort <<<"$rs")" "Feedback:"
check "action send_goal -f (accepted first)" "$(grep -m1 -E '^(Goal accepted|Feedback)' <<<"$rs")" "Goal accepted with ID: <id>"
echo "$rs" | tail -6
py=$(timeout -k 2 30 ros2 action send_goal /fibonacci "$ATYPE" "{order: 3}" 2>/dev/null | idmask)
rs=$(timeout -k 2 30 $R action send_goal /fibonacci "$ATYPE" "{order: 3}" 2>&1 | idmask)
check "action send_goal" "$py" "$rs" "Goal finished with status: SUCCEEDED"
# (`env --default-signal=INT`: the container's shell may start us with SIGINT
# ignored, which Python inherits and then never sees the Ctrl-C.)
# Ctrl-C after 8 s (a loaded Python needs several to start) cancels the goal, then waits for the CANCELED result.
# Python (Lyrical) crashes there on every RMW ("Executor is already spinning",
# exit 1, the goal keeps running), so compare with Python up to that line and
# check that rost2 does what ros2cli's send_goal.py means to do.
py=$(python3 /tools/e2e/run_for.py 8 ros2 action send_goal /fibonacci "$ATYPE" "{order: 20}" 2>/dev/null | grep -v "zenoh::" | idmask | sed '/^Canceling goal/q')
rs_full=$(python3 /tools/e2e/run_for.py 8 $R action send_goal /fibonacci "$ATYPE" "{order: 20}" 2>&1 | idmask)
check "action send_goal Ctrl-C (until cancel)" "$py" "$(sed '/^Canceling goal/q' <<<"$rs_full")" "Canceling goal..."
check "action send_goal Ctrl-C (after cancel)" "$(sed -n '/^Canceling goal/,$p' <<<"$rs_full" | grep -E '^(Goal canceled\.|Result:|Goal finished)')" \
  "$(printf 'Goal canceled.\nResult:\nGoal finished with status: CANCELED')"

echo "--- subscription QoS/type hash advertised in the graph (rost2 vs Python)"
# subqos TOPIC CMD...: the SUBSCRIPTION endpoints of TOPIC while CMD runs
# (node name and GID masked), i.e. what CMD's liveliness token advertises.
subqos() {
  local topic=$1; shift
  timeout -s INT -k 2 6 env --default-signal=INT "$@" >/dev/null 2>&1 & local p=$!
  sleep 4
  ros2 topic info -v "$topic" 2>&1 | awk 'BEGIN{RS=""; ORS="\n\n"} /Endpoint type: SUBSCRIPTION/' | grep -vE '^(Node name|GID):'
  timeout 15 tail --pid=$p -f /dev/null
}
check "subscription QoS: action send_goal -f feedback" \
  "$(subqos /fibonacci/_action/feedback ros2 action send_goal -f /fibonacci "$ATYPE" "{order: 20}")" \
  "$(subqos /fibonacci/_action/feedback $R action send_goal -f /fibonacci "$ATYPE" "{order: 20}")" "Reliability: RELIABLE"
check "subscription QoS: topic echo" "$(subqos /chatter ros2 topic echo /chatter)" "$(subqos /chatter $R topic echo /chatter)" "Liveliness: AUTOMATIC"
check "subscription QoS: topic delay" "$(subqos /stamped ros2 topic delay /stamped)" "$(subqos /stamped $R topic delay /stamped)" "Liveliness: AUTOMATIC"
check "subscription QoS: service echo" "$(subqos /intro/add_two_ints/_service_event ros2 service echo /intro/add_two_ints)" \
  "$(subqos /intro/add_two_ints/_service_event $R service echo /intro/add_two_ints)" "Liveliness: AUTOMATIC"
check "subscription QoS: topic echo --qos-profile system_default" \
  "$(subqos /chatter ros2 topic echo --qos-profile system_default /chatter)" \
  "$(subqos /chatter $R topic echo --qos-profile system_default /chatter)" "KEEP_LAST (42)"

echo "--- bag record (rost2) -> bag info (Python)"
rm -rf /tmp/zbag_rs /tmp/zbag_py
timeout -s INT -k 3 5 env --default-signal=INT $R bag record -o /tmp/zbag_rs --topics /chatter /stamped >/tmp/rec_rs.log 2>&1 & rec_rs=$!
timeout -s INT -k 3 5 env --default-signal=INT ros2 bag record -s mcap -o /tmp/zbag_py --topics /chatter /stamped >/tmp/rec_py.log 2>&1 & rec_py=$!
timeout 15 tail --pid=$rec_rs -f /dev/null; timeout 15 tail --pid=$rec_py -f /dev/null
grep -E "Subscribed|Recording" /tmp/rec_rs.log | sed -E 's/\[[0-9.]+\]/[T]/'
py_info=$(ros2 bag info /tmp/zbag_rs 2>&1)
rs_info=$($R bag info /tmp/zbag_rs 2>&1)
check "bag info of rost2 bag (Python vs rost2)" "$py_info" "$rs_info" "Topic: /chatter"
echo "$py_info" | grep -E "Messages|Topic:"
# Same topics/types/serialization and per-topic metadata as a Python
# recording (counts masked).
topics() { ros2 bag info "$1" 2>&1 | grep "Topic:" | sed -E 's/Count: [0-9]+/Count: N/'; }
check "bag topics vs Python recording" "$(topics /tmp/zbag_py)" "$(topics /tmp/zbag_rs)" "Type: geometry_msgs/msg/PointStamped"
# Whole metadata.yaml minus what differs between any two recordings
# (times, counts, file names); topic order is the discovery order, so sort
# by topic block.
meta() {
  python3 -c '
import sys, yaml
m = yaml.safe_load(open(sys.argv[1]))["rosbag2_bagfile_information"]
for k in ("duration", "starting_time", "message_count", "relative_file_paths", "files"):
    m.pop(k, None)
topics = sorted(m.pop("topics_with_message_count"), key=lambda t: t["topic_metadata"]["name"])
for t in topics:
    t.pop("message_count", None)
print(yaml.safe_dump(m, sort_keys=True), yaml.safe_dump(topics, sort_keys=True))' "$1/metadata.yaml"
}
check "bag metadata (qos/type hash) vs Python recording" "$(meta /tmp/zbag_py)" "$(meta /tmp/zbag_rs)" "type_description_hash: RIHS01_"

CHATTER=$(ros2 topic type /chatter)  # std_msgs, example_interfaces since Lyrical
echo "--- bag play (rost2) -> echo (Python)"
timeout -s INT -k 2 10 env --default-signal=INT ros2 topic echo /replayed "$CHATTER" >/tmp/play_rs.txt 2>&1 & e1=$!
sleep 2
timeout -s INT -k 2 15 env --default-signal=INT $R bag play /tmp/zbag_py --topics /chatter --remap /chatter:=/replayed >/tmp/playlog_rs.txt 2>&1
timeout 15 tail --pid=$e1 -f /dev/null
timeout -s INT -k 2 10 env --default-signal=INT ros2 topic echo /replayed "$CHATTER" >/tmp/play_py.txt 2>&1 & e2=$!
sleep 2
timeout -s INT -k 2 15 env --default-signal=INT ros2 bag play /tmp/zbag_py --topics /chatter --remap /chatter:=/replayed >/dev/null 2>&1
timeout 15 tail --pid=$e2 -f /dev/null
echo "python echo got $(grep -c 'data:' /tmp/play_rs.txt) msgs from rost2 play, $(grep -c 'data:' /tmp/play_py.txt) from Python play"
check "echo of bag play (rost2 vs Python player)" "$(cat /tmp/play_py.txt)" "$(cat /tmp/play_rs.txt)" "Hello World:"

# ---- the rost2 player as a ROS node: node info + control services ------------
echo "--- bag player node + control services"
node_view() {  # node_view <player cmd...>: what Python's CLI sees of the player
  env --default-signal=INT "$@" /tmp/zbag_py --start-paused -l >/dev/null 2>&1 & local p=$!
  for i in $(seq 50); do ros2 node list 2>/dev/null | grep -qx /rosbag2_player && break; sleep 0.2; done
  sleep 1
  ros2 node info /rosbag2_player 2>&1
  timeout 10 ros2 param list /rosbag2_player 2>&1
  for s in "is_paused IsPaused" "get_rate GetRate" "resume Resume" "is_paused IsPaused" "pause Pause" "toggle_paused TogglePaused" "is_paused IsPaused"; do
    set -- $s
    timeout 15 ros2 service call /rosbag2_player/$1 rosbag2_interfaces/srv/$2 2>&1 | grep "_Response("
  done
  kill -INT $p; for i in $(seq 100); do kill -0 $p 2>/dev/null || break; sleep 0.1; done; kill -KILL $p 2>/dev/null; wait $p 2>/dev/null
  for i in $(seq 50); do ros2 node list 2>/dev/null | grep -q /rosbag2_player || break; sleep 0.2; done
}
py_view=$(node_view ros2 bag play)
rs_view=$(node_view $R bag play)
check "rost2 player node info, params and control services (vs Python player)" "$py_view" "$rs_view" "IsPaused_Response(paused=True)"

# ---- TRANSIENT_LOCAL history for late joiners (rmw_zenoh advanced pub/sub) ---
echo "--- transient local late joiner"
ros2 run tf2_ros static_transform_publisher --x 1 --y 2 --frame-id map --child-frame-id base >/dev/null 2>&1 &
sleep 3
check "echo /tf_static (published before echo started)" \
  "$(timeout 10 ros2 topic echo --once /tf_static 2>&1)" "$(timeout 10 $R topic echo --once /tf_static 2>&1)" "child_frame_id: base"
# rost2 as the TRANSIENT_LOCAL publisher: a late Python echo gets the cached sample.
timeout 20 $R topic pub -1 -w 0 --keep-alive 15 --qos-durability transient_local --qos-reliability reliable \
  /latched std_msgs/msg/String "{data: kept}" >/dev/null 2>&1 &
sleep 4
check "late Python echo of a rost2 transient-local publisher" "data: kept
---" "$(timeout 10 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /latched std_msgs/msg/String 2>&1 | sed $'/^\e\[2m[0-9]\{4\}-/d')" "kept"

# ---- session configuration (rmw_zenoh_cpp zenoh_config.cpp) -----------------
echo "--- ZENOH_CONFIG_OVERRIDE / ZENOH_SESSION_CONFIG_URI / ZENOH_ROUTER_CHECK_ATTEMPTS"
# The router listens on 7447 only: pointing the session elsewhere leaves it
# alone with its own node (Python: its CLI node's two topics).
NOROUTER='connect/endpoints=["tcp/127.0.0.1:7999"]'
for ov in "$NOROUTER" 'connect/endpoints=["tcp/localhost:7447"]' 'not/a/key=1;connect/endpoints=["tcp/localhost:7447"]'; do
  check "topic list with ZENOH_CONFIG_OVERRIDE=$ov" \
    "$(ZENOH_CONFIG_OVERRIDE="$ov" ros2 topic list --no-daemon 2>/dev/null)" "$(ZENOH_CONFIG_OVERRIDE="$ov" $R topic list --no-daemon 2>/dev/null)" "/parameter_events"
done
sed 's|tcp/localhost:7447|tcp/127.0.0.1:7447|' /opt/ros/$ROS_DISTRO/share/rmw_zenoh_cpp/config/DEFAULT_RMW_ZENOH_SESSION_CONFIG.json5 >/tmp/zsession.json5
check "topic list with ZENOH_SESSION_CONFIG_URI" \
  "$(ZENOH_SESSION_CONFIG_URI=/tmp/zsession.json5 ros2 topic list --no-daemon 2>/dev/null)" "$(ZENOH_SESSION_CONFIG_URI=/tmp/zsession.json5 $R topic list --no-daemon 2>/dev/null)" "/chatter"
check "invalid ZENOH_SESSION_CONFIG_URI fails" \
  "$(ZENOH_SESSION_CONFIG_URI=/nonexistent.json5 ros2 topic list --no-daemon 2>/dev/null; echo "exit=$?")" \
  "$(ZENOH_SESSION_CONFIG_URI=/nonexistent.json5 $R topic list --no-daemon 2>/dev/null; echo "exit=$?")" "exit=1"
for n in 1 3 -1; do
  start=$(date +%s)
  rs=$(ZENOH_ROUTER_CHECK_ATTEMPTS=$n ZENOH_CONFIG_OVERRIDE="$NOROUTER" $R topic list --no-daemon 2>/dev/null)
  took=$(( $(date +%s) - start ))
  py=$(ZENOH_ROUTER_CHECK_ATTEMPTS=$n ZENOH_CONFIG_OVERRIDE="$NOROUTER" ros2 topic list --no-daemon 2>/dev/null)
  check "no router, ZENOH_ROUTER_CHECK_ATTEMPTS=$n" "$py" "$rs" "/rosout"
  # N attempts are one second apart.
  if [ $n -gt 1 ]; then
    [ $took -ge $((n-1)) ] && echo "PASS router check waited ${took}s for $n attempts" || echo "FAIL router check took ${took}s for $n attempts"
  fi
done
# rmw_zenoh ignores ROS_AUTOMATIC_DISCOVERY_RANGE (the router does discovery).
check "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST has no effect" \
  "$(ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 topic list --no-daemon 2>/dev/null)" "$(ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST $R topic list --no-daemon 2>/dev/null)" "/chatter"
unset -f ros2
