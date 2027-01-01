#!/usr/bin/env bash
# End-to-end compatibility check: run the same commands through the real
# Python ros2cli and through rost2 against a live ROS 2 graph, diff stdout.
#
# Usage (inside a ROS 2 container, rost2 binary mounted at $ROST2):
#   ROST2=/rost2 tools/e2e/compare.sh [--rmw rmw_cyclonedds_cpp]
ROST2=${ROST2:-/rost2}
OUT=${OUT:-/tmp/e2e}
mkdir -p "$OUT"
source /opt/ros/${ROS_DISTRO:-lyrical}/setup.bash
set -u
# Isolate from other DDS traffic on the host (e.g. parallel test containers).
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((RANDOM % 100 + 100))}
if [ "${1:-}" = "--rmw" ]; then export RMW_IMPLEMENTATION=$2; fi

# ---- scenario --------------------------------------------------------------
ros2 run demo_nodes_cpp talker >/dev/null 2>&1 &
ros2 run demo_nodes_cpp listener >/dev/null 2>&1 &
ros2 run demo_nodes_cpp listener_best_effort --ros-args -r __node:=listener_best_effort -r chatter:=/best_effort >/dev/null 2>&1 &
ros2 run demo_nodes_cpp add_two_ints_server >/dev/null 2>&1 &
ros2 run demo_nodes_cpp parameter_blackboard >/dev/null 2>&1 &
ros2 run action_tutorials_cpp fibonacci_action_server >/dev/null 2>&1 &
ros2 topic pub -r 10 /fixed geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1.5, y: -2.0, z: 0.25}, orientation: {w: 1.0}}}" >/dev/null 2>&1 &
ros2 topic pub -r 10 /scan_like std_msgs/msg/Float32MultiArray \
  "{layout: {dim: [{label: rows, size: 3, stride: 3}]}, data: [0.1, 2.5, 1.0e+20, -3.0]}" >/dev/null 2>&1 &
sleep 4
ros2 daemon start >/dev/null 2>&1
sleep 2
# The reference must have discovered the whole scenario before the first
# check, or a slow Python daemon on a loaded host makes `topic list` differ.
for _ in $(seq 1 40); do
  tl=$(ros2 topic list 2>/dev/null)
  echo "$tl" | grep -qx /fixed && echo "$tl" | grep -qx /scan_like && echo "$tl" | grep -qx /chatter && break
  sleep 0.5
done

pass=0; fail=0
# wait_sub <topic>: wait (at most ~10 s) for a subscription on <topic> to show
# up in the graph. A fixed sleep is not enough on a loaded machine: Python
# `ros2 topic echo` can take seconds to start, and `bag play` (Python's and
# ours alike) does not wait for subscribers that do not exist yet.
wait_sub() {
  for _ in $(seq 1 50); do
    timeout 5 $ROST2 topic info "$1" 2>/dev/null | grep -q "^Subscription count: [1-9]" && return 0
    sleep 0.2
  done
  return 1
}
# FILTER: optional sed program applied to both outputs before comparing
# (masks legitimately nondeterministic content such as random goal ids).
check() {  # check <name> <args...>   (compares stdout + exit code)
  local name=$1; shift
  timeout ${CMD_TIMEOUT:-20} ros2 "$@" >"$OUT/$name.ros2" 2>/dev/null; local c1=$?
  timeout ${CMD_TIMEOUT:-20} $ROST2 "$@" >"$OUT/$name.rost2" 2>/dev/null; local c2=$?
  # Python ros2 reports lost messages on stdout; that is not part of the data.
  sed -i -e '/^A message was lost!!!/,/^\ttotal count:/d' "$OUT/$name.ros2"
  if [ -n "${FILTER:-}" ]; then sed -i -e "$FILTER" "$OUT/$name.ros2" "$OUT/$name.rost2"; fi
  if [ -n "${SORT:-}" ]; then sort -o "$OUT/$name.ros2" "$OUT/$name.ros2"; sort -o "$OUT/$name.rost2" "$OUT/$name.rost2"; fi
  # UNIQ: compare the sets of distinct lines (order and repetition ignored).
  if [ -n "${UNIQ:-}" ]; then sort -u -o "$OUT/$name.ros2" "$OUT/$name.ros2"; sort -u -o "$OUT/$name.rost2" "$OUT/$name.rost2"; fi
  if cmp -s "$OUT/$name.ros2" "$OUT/$name.rost2" && [ $c1 = $c2 ]; then
    pass=$((pass+1)); echo "PASS $name"
  else
    fail=$((fail+1)); echo "FAIL $name (exit ros2=$c1 rost2=$c2)"
    diff "$OUT/$name.ros2" "$OUT/$name.rost2" | head -${DIFF_LINES:-12} | sed 's/^/     /'
  fi
}

# Graph introspection
check topic_list topic list
check topic_list_t topic list -t
check topic_list_c topic list -c
check topic_list_v topic list -v
check topic_list_hidden topic list --include-hidden-topics -t
check topic_type topic type /chatter
check topic_find topic find std_msgs/msg/String
check topic_info topic info /chatter
check topic_info_v topic info -v /chatter
check topic_info_v_best_effort topic info -v /best_effort
check topic_info_unknown topic info /nope
check node_list node list
check node_list_c node list -c
check node_info_talker node info /talker
check node_info_server node info /add_two_ints_server
check node_info_action node info /fibonacci_action_server
check node_info_hidden node info --include-hidden /fibonacci_action_server
check node_info_missing node info /nope
check service_list service list
check service_list_t service list -t
check service_list_c service list -c
check service_type service type /add_two_ints
check service_find service find example_interfaces/srv/AddTwoInts
check action_list action list
check action_list_t action list -t
check action_type action type /fibonacci
check action_info action info /fibonacci
check action_info_t action info -t /fibonacci
# Services and parameters
# ros2cli prints "waiting for service to become available..." each time its
# 1 s wait_for_service() expires; whether Python's own discovery takes that
# long depends on machine load, so the line is not part of the comparison.
FILTER='/^waiting for service to become available\.\.\.$/d' check service_call service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 1, b: 2}"
check param_list param list
check param_list_node param list /talker
check param_list_types param list --param-type /talker
check param_get param get /talker use_sim_time
check param_get_hide param get --hide-type /talker use_sim_time
check param_get_missing param get /talker nope
check param_describe param describe /talker use_sim_time
check param_dump param dump /talker
check param_set_int param set /parameter_blackboard rost2_int 42
check param_get_int param get /parameter_blackboard rost2_int
check param_set_arr param set /parameter_blackboard rost2_arr "[1.5, 2.5]"
check param_get_arr param get /parameter_blackboard rost2_arr
check param_set_str param set /parameter_blackboard rost2_str "hello world"
check param_get_str param get /parameter_blackboard rost2_str
check param_delete param delete /parameter_blackboard rost2_str
# Echo (deterministic publisher)
check echo_once topic echo /fixed --once
check echo_flow topic echo /fixed --once --flow-style
check echo_csv topic echo /fixed --once --csv
check echo_field topic echo /fixed --once --field pose.position
check echo_field_prim topic echo /fixed --once --field header.frame_id
check echo_noarr topic echo /scan_like --once --no-arr
check echo_float_arr topic echo /scan_like --once
check echo_trunc topic echo /scan_like --once -l 2
# Phase-2 verbs
FILTER='s/Goal accepted with ID: [0-9a-f]*/Goal accepted with ID: <id>/' check send_goal action send_goal /fibonacci action_tutorials_interfaces/action/Fibonacci "{order: 5}"
# rclpy registers the feedback callback when the goal is sent and the server
# publishes its first feedback while the accept response is in flight, so
# Python prints "Goal accepted" before or after the first feedback at random.
# Drop that line (and the blank line after it) here; send_goal above checks it.
FILTER='/^Goal accepted with ID: [0-9a-f]*$/{N;d}' check send_goal_fb action send_goal -f /fibonacci action_tutorials_interfaces/action/Fibonacci "{order: 3}"
check send_goal_bad_type action send_goal /fibonacci nope/action/Nope "{}"
cat > /tmp/params.yaml <<'YAML'
/**:
  ros__parameters:
    wild_flag: yes
/parameter_blackboard:
  ros__parameters:
    loaded_int: 017
    nested:
      ratio: 1.5
      names: [a, b]
    loaded_str: "1e3"
YAML
check param_load param load /parameter_blackboard /tmp/params.yaml
check param_load_get_int param get /parameter_blackboard loaded_int
check param_load_get_wild param get /parameter_blackboard wild_flag
check param_load_get_nested param get /parameter_blackboard nested.names
check param_load_nowild param load --no-use-wildcard /parameter_blackboard /tmp/params.yaml
CMD_TIMEOUT=3 check service_echo_nointrospection service echo /add_two_ints
delay=$(timeout 4 $ROST2 topic delay /fixed 2>/dev/null | head -2)
if echo "$delay" | grep -qE "^average delay: [0-9.]+$"; then pass=$((pass+1)); echo "PASS topic_delay"; else fail=$((fail+1)); echo "FAIL topic_delay: $delay"; fi
echo "{data: from stdin}" | timeout 10 $ROST2 topic pub --stdin -1 -w 0 /stdin_topic std_msgs/msg/String >"$OUT/stdin_pub" 2>&1
if grep -q "from stdin" "$OUT/stdin_pub"; then pass=$((pass+1)); echo "PASS pub_stdin"; else fail=$((fail+1)); echo "FAIL pub_stdin"; head -3 "$OUT/stdin_pub"; fi

# Bags (rosbag2 MCAP): record with both tools, read each other's bags
# record_bag <dir> <recorder...>: a fixed `timeout -s INT 3` is not enough on a
# loaded machine, where Python start-up alone can take longer and the bag is
# never created. Wait until the recorder has opened its storage file, record
# for BAG_RECORD_S seconds, then stop it with SIGINT like Ctrl-C. Background
# jobs of a non-interactive shell start with SIGINT ignored, and Python keeps
# it ignored, so restore the default disposition first.
record_bag() {
  local dir=$1; shift
  env --default-signal=INT "$@" -o "$dir" --topics /fixed /chatter >/dev/null 2>&1 &
  local pid=$! i
  for i in $(seq 300); do ls "$dir"/*.mcap >/dev/null 2>&1 && break; sleep 0.1; done
  # The file exists before the recorder has subscribed; a loaded host can take
  # seconds more for Python's (one run recorded no /fixed sample in 3 s).
  sleep ${BAG_RECORD_S:-5}
  kill -INT $pid 2>/dev/null
  for i in $(seq 100); do kill -0 $pid 2>/dev/null || break; sleep 0.1; done
  kill -KILL $pid 2>/dev/null; wait $pid 2>/dev/null
}
cd /tmp && rm -rf pbag rbag
record_bag pbag ros2 bag record
record_bag rbag $ROST2 bag record
cd - >/dev/null
check bag_info_python_bag bag info /tmp/pbag
check bag_info_v_python_bag bag info -v /tmp/pbag
check bag_info_t_python_bag bag info -t /tmp/pbag
check bag_info_sort_count bag info --sort count /tmp/pbag
check bag_info_rost2_bag bag info /tmp/rbag
check bag_info_v_rost2_bag bag info -v /tmp/rbag
n_rec=$(ros2 bag info /tmp/rbag | sed -n 's/^Messages: *//p')
# wait_sub <topic>: until a subscription on <topic> shows up in the graph.
# A fixed sleep is not enough: Python start-up can exceed it on a loaded
# machine, and a player started before the echo exists cannot wait for it.
wait_sub() {
  local i
  for i in $(seq 40); do
    ros2 topic info "$1" 2>/dev/null | grep -q "^Subscription count: [1-9]" && return
    sleep 0.5
  done
}
timeout 30 ros2 topic echo /replay_fixed geometry_msgs/msg/PoseStamped >"$OUT/replay1" 2>&1 &
E1=$!
wait_sub /replay_fixed
$ROST2 bag play /tmp/rbag --remap /fixed:=/replay_fixed >/dev/null 2>&1
sleep 1; kill $E1 2>/dev/null; wait $E1 2>/dev/null
n_fixed=$(ros2 bag info /tmp/rbag | grep -o "Topic: /fixed .*Count: [0-9]*" | grep -o "[0-9]*$")
n_got=$(grep -c "^---" "$OUT/replay1")
if [ "$n_got" -ge "$n_fixed" ] && [ "$n_fixed" -gt 0 ]; then pass=$((pass+1)); echo "PASS bag_play_rost2_to_ros2 ($n_got/$n_fixed)"; else fail=$((fail+1)); echo "FAIL bag_play_rost2_to_ros2 ($n_got/$n_fixed of $n_rec)"; fi
timeout 30 $ROST2 topic echo /replay2 geometry_msgs/msg/PoseStamped >"$OUT/replay2" 2>&1 &
E2=$!
wait_sub /replay2
# rosbag2's player publishes as soon as its publishers exist, without waiting
# for subscribers (rost2's player does wait), so on a loaded machine the first
# messages can go out before the publisher has matched the echo. --delay gives
# discovery a head start; this check is about bag interop, not discovery.
ros2 bag play -d ${PLAY_DELAY_S:-1} /tmp/pbag --remap /fixed:=/replay2 >/dev/null 2>&1
sleep 1; kill $E2 2>/dev/null; wait $E2 2>/dev/null
p_fixed=$(ros2 bag info /tmp/pbag | grep -o "Topic: /fixed .*Count: [0-9]*" | grep -o "[0-9]*$")
p_got=$(grep -c "^---" "$OUT/replay2")
if [ "$p_got" -ge "$p_fixed" ] && [ "$p_fixed" -gt 0 ]; then pass=$((pass+1)); echo "PASS bag_play_ros2_to_rost2 ($p_got/$p_fixed)"; else fail=$((fail+1)); echo "FAIL bag_play_ros2_to_rost2 ($p_got/$p_fixed)"; fi

# Packages
check pkg_list pkg list
check pkg_prefix pkg prefix std_msgs
check pkg_prefix_share pkg prefix --share std_msgs
check pkg_exec pkg executables demo_nodes_cpp
check pkg_exec_full pkg executables --full-path demo_nodes_cpp
check pkg_xml_tag pkg xml -t version std_msgs
# Interfaces
check iface_list interface list
check iface_list_m interface list -m
check iface_packages interface packages
SORT=1 check iface_package interface package std_msgs
check iface_proto interface proto geometry_msgs/msg/PoseStamped
check iface_proto_srv interface proto example_interfaces/srv/AddTwoInts

# interface show for every installed interface, in all three comment modes
# (SKIP_ISHOW=1 skips this slow sweep; it does not depend on the RMW.)
ishow_bug=0; ishow_pass=0; ishow_fail=0; failed_types=()
for t in $([ -n "${SKIP_ISHOW:-}" ] || ros2 interface list | grep '/' | tr -d ' '); do
  for mode in "" "--no-comments" "--all-comments"; do
    a=$(ros2 interface show $mode "$t" 2>&1); b=$($ROST2 interface show $mode "$t" 2>&1)
    if [ "$a" == "$b" ]; then ishow_pass=$((ishow_pass+1)); else ishow_fail=$((ishow_fail+1)); failed_types+=("$t $mode"); fi
  done
done
# Lyrical's `ros2 interface show` takes the first interface whose name ENDS with
# the wanted one (sensor_msgs/msg/Image prints CompressedImage). Correct that
# line in ros2interface and compare the differing ones again: what still differs
# is rost2's fault.
SHOW_PY=$(python3 -c 'import ros2interface.verb.show as s; print(s.__file__)')
if [ $ishow_fail -gt 0 ]; then
  cp "$SHOW_PY" /tmp/show.py.orig
  sed -i "s/f.endswith(msg_name + /f.endswith('\\/' + msg_name + /" "$SHOW_PY"
  again=("${failed_types[@]}"); failed_types=(); ishow_fail=0
  for t in "${again[@]}"; do
    if [ "$(ros2 interface show $t 2>&1)" == "$($ROST2 interface show $t 2>&1)" ]; then ishow_bug=$((ishow_bug+1))
    else ishow_fail=$((ishow_fail+1)); failed_types+=("$t"); fi
  done
  cp /tmp/show.py.orig "$SHOW_PY"
fi
echo "interface show: $ishow_pass passed, $ishow_fail failed, $ishow_bug where ros2 shows another interface"
if [ $ishow_fail = 0 ]; then pass=$((pass+1)); echo "PASS interface_show_all"; else fail=$((fail+1)); echo "FAIL interface_show_all: ${failed_types[*]}"; fi
for t in "${failed_types[@]:0:8}"; do echo "     ishow FAIL $t"; done

# Interop: rost2 publishes -> Python echo receives; Python publishes -> rost2 echo
timeout 10 ros2 topic echo /from_rost2 std_msgs/msg/String --once >"$OUT/interop1" 2>&1 &
I1=$!
sleep 2
$ROST2 topic pub -1 /from_rost2 std_msgs/msg/String "{data: 'hello from rust'}" >/dev/null 2>&1
wait $I1
if grep -q "hello from rust" "$OUT/interop1"; then pass=$((pass+1)); echo "PASS interop_pub_rost2_to_ros2"; else fail=$((fail+1)); echo "FAIL interop_pub_rost2_to_ros2"; cat "$OUT/interop1" | head -5; fi
timeout 10 $ROST2 topic echo /from_ros2 std_msgs/msg/String --once >"$OUT/interop2" 2>&1 &
I2=$!
sleep 1
ros2 topic pub -t 3 /from_ros2 std_msgs/msg/String "{data: 'hello from python'}" >/dev/null 2>&1
wait $I2
if grep -q "hello from python" "$OUT/interop2"; then pass=$((pass+1)); echo "PASS interop_pub_ros2_to_rost2"; else fail=$((fail+1)); echo "FAIL interop_pub_ros2_to_rost2"; cat "$OUT/interop2" | head -5; fi
# The last report: the first one covers a single second, which a busy CI machine makes uneven.
hzout=$(timeout -s INT 8 $ROST2 topic hz /fixed 2>/dev/null | grep "average rate" | tail -1 || true)
if echo "$hzout" | grep -qE "average rate: (9|10)\."; then pass=$((pass+1)); echo "PASS hz ($hzout)"; else fail=$((fail+1)); echo "FAIL hz ($hzout)"; fi

echo "SUMMARY: $pass passed, $fail failed"
[ $fail = 0 ]
