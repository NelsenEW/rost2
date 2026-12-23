#!/bin/bash
# Read-only comparison of Python ros2 and rost2 on a live robot.
#
# Copy the arm64 binary and this script to /tmp on the robot (nothing is
# installed), then, in the shell environment the robot's own ROS CLI probes
# use (ROS sourced, RMW_IMPLEMENTATION, CYCLONEDDS_URI, ROS_DOMAIN_ID):
#
#   bash /tmp/readonly_compare.sh /tmp/rost2 [topic-for-echo]
#
# Only graph queries, one `topic echo --once` and `param list` (read-only
# parameter service calls) are run. Nothing is published, no parameter is set,
# no service/action is called, nothing is launched. rost2's daemon (a
# background DDS participant, like Python's `ros2 daemon`) is stopped at the
# end; all output stays in /tmp/rost2-compare. Remove with:
#   rm -rf /tmp/rost2 /tmp/readonly_compare.sh /tmp/rost2-compare
set -u
R=${1:?usage: readonly_compare.sh /tmp/rost2 [topic]}
TOPIC=${2:-}
OUT=/tmp/rost2-compare; mkdir -p "$OUT"
T=${CMD_TIMEOUT:-30}
pass=0; fail=0
echo "env: RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-} ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-} CYCLONEDDS_URI=${CYCLONEDDS_URI:-}"
# the network plan rost2 derives from the environment (and vendor settings it does not reproduce)
ROST2_DEBUG=1 timeout $T "$R" topic list --no-daemon >/dev/null 2>"$OUT/plan.txt"; grep -i "network plan\|not reproduced" "$OUT/plan.txt" | cut -c1-600

cmp_cmd() { # name filter args...
  local name=$1 filter=$2; shift 2
  local t0 t1 t2
  t0=$(date +%s%N); timeout $T ros2 "$@" > "$OUT/$name.ros2" 2> "$OUT/$name.ros2.err"; local c1=$?
  t1=$(date +%s%N); timeout $T "$R" "$@" > "$OUT/$name.rost2" 2> "$OUT/$name.rost2.err"; local c2=$?
  t2=$(date +%s%N)
  for f in "$OUT/$name.ros2" "$OUT/$name.rost2"; do sed -i -e "$filter" "$f"; sort -o "$f" "$f"; done
  local ms="ros2 $(( (t1-t0)/1000000 )) ms, rost2 $(( (t2-t1)/1000000 )) ms"
  if cmp -s "$OUT/$name.ros2" "$OUT/$name.rost2" && [ $c1 = $c2 ]; then
    pass=$((pass+1)); echo "SAME $name ($(wc -l < "$OUT/$name.ros2") lines; $ms)"
  else
    fail=$((fail+1)); echo "DIFF $name (exit ros2=$c1 rost2=$c2; $ms)"
    diff "$OUT/$name.ros2" "$OUT/$name.rost2" | head -20 | sed 's/^/     /'
  fi
}

# Warm both daemons on the same graph first (the robot's Python daemon may
# already be running; this only starts rost2's).
ros2 daemon start >/dev/null 2>&1; "$R" daemon start >/dev/null 2>&1; sleep 5

cmp_cmd node_list '' node list
cmp_cmd topic_list_t '' topic list -t
cmp_cmd service_list '' service list
# param list of the first few nodes (read-only list_parameters calls)
for n in $(head -5 "$OUT/node_list.ros2"); do
  cmp_cmd "param_list_$(echo "$n" | tr '/' '_')" '' param list "$n"
done
# one sample of a topic (values masked: only the message shape is compared)
if [ -z "$TOPIC" ]; then
  for t in /tf /odom /joint_states /rosout; do
    grep -q "^$t " "$OUT/topic_list_t.ros2" && { TOPIC=$t; break; }
  done
fi
[ -n "$TOPIC" ] && cmp_cmd echo_once 's/: .*/: V/' topic echo --once "$TOPIC"

"$R" daemon stop >/dev/null 2>&1
echo "SUMMARY: $pass same, $fail different (outputs in $OUT)"
