#!/usr/bin/env bash
# DDS transport regressions for rost2 (no Python involved on the rost2 side):
#   large  - 1 MB messages: rclpy publisher -> rost2 echo, rost2 pub -> Python
#            echo, rclpy publisher -> rost2 bag record (every message must arrive)
#   small  - 1000 Hz small strings -> rost2 echo (every message must arrive)
#   race   - first-sample delivery with the CPU saturated: rost2 topic pub -1,
#            bag play, service call and action send_goal against Python/C++
#            peers, REPS times each (default 20)
#   exit   - after rost2 topic pub -1 / service call exits, Python ros2 (via
#            the daemon and --no-daemon) stops listing its endpoints within 2 s
#
#   docker run --rm --cpus 3 -e ROS_DOMAIN_ID=<id> [-e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp] \
#     [-e FASTDDS_BUILTIN_TRANSPORTS=UDPv4] -v /tmp/rost2-e2e:/rost2:ro -v $PWD/tools:/tools:ro \
#     rost2-test:lyrical-full bash /tools/e2e/transport.sh [large] [small] [race] [exit]
#
# `--cpus` keeps the `race` CPU hogs inside the container. Knobs: REPS, HOGS
# (busy loops during `race`, default 8), SECS (seconds per throughput run).
here=$(cd "$(dirname "$0")" && pwd)
source "$here/lib.sh"
bench=$here/../bench/echo
sections=${*:-large small race exit}
REPS=${REPS:-20}; HOGS=${HOGS:-8}; SECS=${SECS:-10}
has() { [[ " $sections " == *" $1 "* ]]; }
# recv <run.sh line> -> "got sent"
recv() { sed -n 's/.*recv *\([0-9]*\)\/\([0-9]*\).*/\1 \2/p' <<<"$1"; }
complete() { local l; l=$(bash "$bench/run.sh" rost2 "$@" 2>/dev/null); echo "     $l"; set -- $(recv "$l"); [ "${1:-0}" -ge "${2:-1}" ]; }

big_yaml() { python3 -c "print('{data: [' + ', '.join(['1.5'] * 250000) + ']}')"; }

if has large; then
  ok echo_100k_100hz complete 100k 100 $SECS
  ok echo_1m_30hz complete 1m 30 $SECS

  # rost2 publishes 1 MB messages -> Python echo (prints only the small layout field).
  # Explicit RELIABLE, depth 50: with echo's default sensor_data depth of 5, the
  # Python reader overwrites samples whose fragments are still being repaired
  # (54/60 on Fast DDS; 60/60 with depth 50).
  big_yaml >/tmp/big.yaml
  timeout 90 $ROST2 topic pub -w 1 -t 60 -r 30 --stdin /big std_msgs/msg/Float32MultiArray </tmp/big.yaml >/dev/null 2>"$OUT/big_pub.err" &
  p=$!
  for _ in $(seq 100); do ros2 topic info /big 2>/dev/null | grep -q "^Publisher count: [1-9]" && break; sleep 0.2; done
  timeout 90 ros2 topic echo /big std_msgs/msg/Float32MultiArray --field layout \
    --qos-reliability reliable --qos-depth 50 >"$OUT/big_echo" 2>/dev/null &
  e=$!
  wait $p; sleep 1; kill $e 2>/dev/null; wait $e 2>/dev/null
  n=$(grep -c '^---' "$OUT/big_echo")
  echo "     rost2 pub 1 MB x60 -> ros2 echo: $n/60"
  ok pub_1m_to_python "[ $n -ge 60 ]"

  # rclpy publisher at 1 MB / 30 Hz -> rost2 bag record: the bag holds every message.
  rm -rf /tmp/bigbag
  env --default-signal=INT $ROST2 bag record -o /tmp/bigbag --topics /bench >/dev/null 2>"$OUT/bigbag.err" &
  r=$!
  for _ in $(seq 100); do ls /tmp/bigbag/*.mcap >/dev/null 2>&1 && break; sleep 0.1; done
  python3 "$bench/pub.py" 1m 30 5 >/tmp/bigbag_pub.out 2>&1
  kill -INT $r; for _ in $(seq 100); do kill -0 $r 2>/dev/null || break; sleep 0.1; done; wait $r 2>/dev/null
  sent=$(sed -n 's/PUB sent=\([0-9]*\).*/\1/p' /tmp/bigbag_pub.out)
  got=$(ros2 bag info /tmp/bigbag 2>/dev/null | sed -n 's/^Messages: *//p')
  echo "     rclpy 1 MB x${sent:-?} -> rost2 bag record: ${got:-0}"
  ok record_1m "[ ${got:-0} -ge ${sent:-1} ]"
fi

if has small; then
  ok echo_small_1000hz complete small 1000 $SECS
fi

if has race; then
  pids=(); for _ in $(seq $HOGS); do (while :; do :; done) & pids+=($!); done
  # Long-lived peers. Each rost2 command is a new participant whose writer the
  # peer's reader has to match before the first sample can be delivered.
  ros2 run demo_nodes_cpp add_two_ints_server >/dev/null 2>&1 &
  ros2 run action_tutorials_cpp fibonacci_action_server >/dev/null 2>&1 &
  ros2 topic echo /race std_msgs/msg/String >"$OUT/race_echo" 2>/dev/null &
  ros2 topic echo /replay example_interfaces/msg/String >"$OUT/replay_echo" 2>/dev/null &
  wait_sub /race; wait_sub /replay

  # Bag for the player: ~1 s of a 10 Hz rclpy talker, recorded by rost2.
  rm -rf /tmp/racebag
  ros2 run demo_nodes_cpp talker --ros-args -r chatter:=/racesrc >/dev/null 2>&1 &
  p=$!
  env --default-signal=INT $ROST2 bag record -o /tmp/racebag --topics /racesrc >/dev/null 2>&1 &
  r=$!
  for _ in $(seq 300); do ls /tmp/racebag/*.mcap >/dev/null 2>&1 && break; sleep 0.1; done
  # Recording starts once the recorder has seen the talker; give it 2 s more.
  for _ in $(seq 100); do $ROST2 topic info /racesrc 2>/dev/null | grep -q "^Publisher count: [1-9]" && break; sleep 0.2; done
  sleep 2; kill -INT $r; wait $r 2>/dev/null; kill $p; wait $p 2>/dev/null
  per_play=$(ros2 bag info /tmp/racebag | sed -n 's/^Messages: *//p')

  pub_ok=0; play_ok=0; srv_ok=0; goal_ok=0
  for i in $(seq $REPS); do
    t0=$(date +%s%N)
    timeout 30 $ROST2 topic pub -1 /race std_msgs/msg/String "{data: race-$i}" >/dev/null 2>"$OUT/race_pub_$i.err"
    echo "race-$i pub took $((($(date +%s%N) - t0) / 1000000)) ms" >>"$OUT/race_pub.log"
    timeout 30 $ROST2 bag play /tmp/racebag --remap /racesrc:=/replay >/dev/null 2>&1
    timeout 30 $ROST2 service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: $i, b: 1}" >"$OUT/race_srv_$i" 2>&1
    if grep -q "sum=$((i + 1))" "$OUT/race_srv_$i"; then srv_ok=$((srv_ok + 1)); else echo "     service #$i: $(tail -2 "$OUT/race_srv_$i" | tr '\n' ' ')"; fi
    timeout 60 $ROST2 action send_goal /fibonacci example_interfaces/action/Fibonacci "{order: 2}" >"$OUT/race_goal_$i" 2>&1
    if grep -q "^Goal finished with status: SUCCEEDED" "$OUT/race_goal_$i"; then goal_ok=$((goal_ok + 1)); else echo "     send_goal #$i: $(tail -2 "$OUT/race_goal_$i" | tr '\n' ' ')"; fi
  done
  sleep 2
  for i in $(seq $REPS); do
    if grep -q "^data: race-$i\$" "$OUT/race_echo"; then pub_ok=$((pub_ok + 1)); else echo "     lost: $(grep "^race-$i " "$OUT/race_pub.log")"; fi
  done
  play_ok=$(grep -c '^data: .Hello World: ' "$OUT/replay_echo")
  # Which of each play's messages went missing (first, middle, last)?
  grep -o 'World: [0-9]*' "$OUT/replay_echo" | grep -o '[0-9]*$' | sort -n | uniq -c \
    | awk -v r=$REPS '$1 != r {print "     message #" $2 " delivered " $1 "/" r " times"}'
  kill "${pids[@]}" 2>/dev/null
  echo "     under $HOGS CPU hogs: pub -1 $pub_ok/$REPS, bag play $play_ok/$((REPS * per_play)), service $srv_ok/$REPS, send_goal $goal_ok/$REPS"
  ok race_pub_once "[ $pub_ok = $REPS ]"
  ok race_bag_play "[ ${per_play:-0} -gt 0 ] && [ $play_ok = $((REPS * per_play)) ]"
  ok race_service_call "[ $srv_ok = $REPS ]"
  ok race_send_goal "[ $goal_ok = $REPS ]"
fi

if has exit; then
  # gone <name> <command...>: after "${rost2_cmd[@]}" exits, a run of the
  # Python command started within 2 s must print nothing beyond its baseline
  # (rost2 disposes its endpoints and participant on exit; without that they
  # linger until the participant lease expires). Lines missing from a run do
  # not count: a --no-daemon run can miss peers it has not discovered yet, so
  # its baseline comes from the daemon; its own /_ros2cli_<pid> node is ignored.
  own='^/_ros2cli_[0-9]*$'
  gone() {
    local name=$1; shift
    local want extra t0 ms res=1 a base=()
    for a in "$@"; do [ "$a" = --no-daemon ] || base+=("$a"); done
    want=$("${base[@]}" 2>/dev/null | grep -v "$own" | sort)
    timeout 30 "${rost2_cmd[@]}" >/dev/null 2>&1
    t0=$(date +%s%N)
    while :; do
      ms=$(( ($(date +%s%N) - t0) / 1000000 ))
      [ $ms -gt 2000 ] && break
      extra=$(comm -13 <(echo "$want") <("$@" 2>/dev/null | grep -v "$own" | sort))
      if [ -z "$extra" ]; then res=0; break; fi
      sleep 0.1
    done
    echo "     $name: clean in a run started ${ms} ms after exit${extra:+ (still: $(echo $extra))}"
    ok "$name" "[ $res = 0 ]"
  }
  ros2 run demo_nodes_cpp listener >/dev/null 2>&1 &
  ros2 run demo_nodes_cpp add_two_ints_server >/dev/null 2>&1 &
  sleep 3; ros2 daemon start >/dev/null 2>&1; sleep 2
  rost2_cmd=($ROST2 topic pub -1 /chatter std_msgs/msg/String "{data: bye}")
  gone exit_pub_topic_info ros2 topic info -v /chatter
  gone exit_pub_node_list ros2 node list -a
  gone exit_pub_topic_info_no_daemon ros2 topic info -v --no-daemon /chatter
  rost2_cmd=($ROST2 service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 1, b: 2}")
  gone exit_call_service_info ros2 service info /add_two_ints
  gone exit_call_node_list ros2 node list -a
  gone exit_call_node_list_no_daemon ros2 node list -a --no-daemon
fi

summary
