#!/bin/bash
# Every planted fault must be named by `rost2 diagnose`, and a healthy robot must have none.
# tools/agent/faults.sh ROST2_BINARY [IMAGE]; one container per robot, all at the same time.
set -u
BIN=$(realpath "$1"); HERE=$(cd "$(dirname "$0")" && pwd); IMG=${2:-rost2-test:lyrical-full}; OUT=$(mktemp -d)
declare -A WANT=( [healthy]="" [crowd]="" [qos]=qos_incompatible [topic_name]=topic_name_mismatch [dead_sensor]=no_messages
  [frozen_node]=node_not_responding [tf_split]=tf_split [wrong_frame]=unknown_frame [old_clock]=old_stamps
  [sim_time]=sim_time_without_clock [nan]=invalid_numbers [type]=type_mismatch [slow_param]=rate_changed )
one() { # fault, middleware: a network of its own, so the robots cannot see each other
  docker run --rm --network none -e RMW_IMPLEMENTATION=$2 -v "$BIN":/usr/local/bin/rost2:ro -v "$HERE":/t:ro $IMG bash -c '
    source /opt/ros/$ROS_DISTRO/setup.bash; [ $RMW_IMPLEMENTATION = rmw_zenoh_cpp ] && { ros2 run rmw_zenoh_cpp rmw_zenohd >/dev/null 2>&1 & sleep 2; }
    up() { python3 /t/robot.py $1 >/tmp/log 2>&1 & for i in $(seq 40); do [ $(rost2 node list 2>/dev/null | wc -l) -ge 9 ] && { sleep 2; return; }; sleep 0.3; done; echo "robot did not start"; tail -3 /tmp/log; exit 9; }
    if [ $0 = slow_param ] || [ $0 = crowd ]; then up healthy; rost2 snapshot --save /tmp/ok >/dev/null; pkill -f robot.py; sleep 1; up $0; S="--since /tmp/ok"; else up $0; fi
    # the same rates and no new problem, however long it takes to ask all the nodes
    if [ $0 = crowd ]; then for i in $(seq 80); do n=$(rost2 node list 2>/dev/null | wc -l); [ $n -ge 69 ] && break; sleep 0.3; done; [ $n -ge 69 ] || { echo "the crowd did not start"; exit 9; }; fi
    s=$(date +%s%N); rost2 diagnose $S; echo "rc=$? ms=$((($(date +%s%N)-s)/1000000))"' "$1" > "$OUT/$1.$2" 2>&1
}
for rmw in ${RMWS:-rmw_fastrtps_cpp rmw_cyclonedds_cpp rmw_zenoh_cpp}; do
  for f in "${!WANT[@]}"; do one $f $rmw & done; wait
done
pass=0; fail=0
for file in "$OUT"/*; do
  f=$(basename "$file"); w=${WANT[${f%%.*}]}; rmw=${f#*.}
  # Zenoh connects publishers and subscribers whatever their QoS is
  [ "$rmw" = rmw_zenoh_cpp ] && [ "${f%%.*}" = qos ] && w=""
  got=$(grep -oP '^(ERROR|WARN ) .*?\[\K[a-z_]+' "$file" | sort -u | tr '\n' ' ')
  if [ -z "$w" ]; then [ -z "$got" ] && grep -q '^rc=0' "$file"; else [[ " $got" == *" $w "* ]]; fi
  if [ $? = 0 ]; then pass=$((pass+1)); echo "PASS $f: ${got:-nothing} $(tail -1 "$file")"; else fail=$((fail+1)); echo "FAIL $f: wanted '$w', got '$got'"; sed 's/^/     /' "$file" | head -30; fi
done
echo "SUMMARY: $pass passed, $fail failed"; rm -rf "$OUT"; [ $fail = 0 ]
