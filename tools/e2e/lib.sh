# Shared helpers for rost2 e2e scripts. Source it from a script that runs inside
# rost2-test:lyrical-full with the rost2 binary mounted at $ROST2 (default /rost2).
#
#   source "$(dirname "$0")/lib.sh"
#   start_demo_graph            # optional: talker/listener/add_two_ints/parameter_blackboard
#   check my_case topic list    # runs `ros2 <args>` and `rost2 <args>`, diffs stdout + exit code
#   summary                     # prints "SUMMARY: N passed, M failed", non-zero exit on failure
#
# rost2 must never hand a command to the Python ros2: ROST2_PYTHON_ROS2 points at
# a stub that fails loudly, so any leftover delegation shows up as a FAIL.
ROST2=${ROST2:-/rost2}
OUT=${OUT:-/tmp/e2e}
mkdir -p "$OUT"
source /opt/ros/${ROS_DISTRO:-lyrical}/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((RANDOM % 100 + 100))}
cat > /tmp/no-python-ros2 <<'X'
#!/bin/sh
echo "rost2 delegated to Python ros2: $*" >&2
exit 97
X
chmod +x /tmp/no-python-ros2
export ROST2_PYTHON_ROS2=/tmp/no-python-ros2
pass=0; fail=0

# check <name> <args...>: compare stdout + exit code of ros2 and rost2.
# Env knobs: FILTER (sed program applied to both), SORT=1, UNIQ=1, CMD_TIMEOUT, DIFF_LINES.
check() {
  local name=$1; shift
  timeout ${CMD_TIMEOUT:-20} ros2 "$@" >"$OUT/$name.ros2" 2>/dev/null; local c1=$?
  timeout ${CMD_TIMEOUT:-20} $ROST2 "$@" >"$OUT/$name.rost2" 2>"$OUT/$name.rost2.err"; local c2=$?
  sed -i -e '/^A message was lost!!!/,/^\ttotal count:/d' "$OUT/$name.ros2"
  if [ -n "${FILTER:-}" ]; then sed -i -e "$FILTER" "$OUT/$name.ros2" "$OUT/$name.rost2"; fi
  if [ -n "${SORT:-}" ]; then sort -o "$OUT/$name.ros2" "$OUT/$name.ros2"; sort -o "$OUT/$name.rost2" "$OUT/$name.rost2"; fi
  if [ -n "${UNIQ:-}" ]; then sort -u -o "$OUT/$name.ros2" "$OUT/$name.ros2"; sort -u -o "$OUT/$name.rost2" "$OUT/$name.rost2"; fi
  if grep -q "delegated to Python ros2" "$OUT/$name.rost2.err"; then
    fail=$((fail+1)); echo "FAIL $name (rost2 delegated to Python)"
  elif cmp -s "$OUT/$name.ros2" "$OUT/$name.rost2" && [ $c1 = $c2 ]; then
    pass=$((pass+1)); echo "PASS $name"
  else
    fail=$((fail+1)); echo "FAIL $name (exit ros2=$c1 rost2=$c2)"
    diff "$OUT/$name.ros2" "$OUT/$name.rost2" | head -${DIFF_LINES:-12} | sed 's/^/     /'
  fi
}

# ok <name> <shell condition>: record a pass/fail for a custom assertion.
ok() { local name=$1; shift; if eval "$*"; then pass=$((pass+1)); echo "PASS $name"; else fail=$((fail+1)); echo "FAIL $name"; fi; }

# wait_sub <topic>: wait (max ~10 s) until a subscription on <topic> is in the graph.
wait_sub() {
  for _ in $(seq 1 50); do
    timeout 5 $ROST2 topic info "$1" 2>/dev/null | grep -q "^Subscription count: [1-9]" && return 0
    sleep 0.2
  done
  return 1
}

start_demo_graph() {
  ros2 run demo_nodes_cpp talker >/dev/null 2>&1 &
  ros2 run demo_nodes_cpp listener >/dev/null 2>&1 &
  ros2 run demo_nodes_cpp add_two_ints_server >/dev/null 2>&1 &
  ros2 run demo_nodes_cpp parameter_blackboard >/dev/null 2>&1 &
  sleep 4
  ros2 daemon start >/dev/null 2>&1
  sleep 2
}

summary() { echo "SUMMARY: $pass passed, $fail failed"; [ $fail = 0 ]; }
