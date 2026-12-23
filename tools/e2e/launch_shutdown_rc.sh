#!/bin/bash
# Repeat the launch cases whose exit code after ctrl-c depends on Python
# launch's shutdown errors, and tabulate exit code + launch's error line per
# run for both tools (ONLY=<regex> picks cases):
#
#   docker run --rm -e ROS_DOMAIN_ID=70 -v /tmp/rost2:/rost2:ro -v $PWD/tools:/tools:ro \
#     rost2-test:lyrical-full bash /tools/e2e/launch_shutdown_rc.sh [runs]
source "$(dirname "$0")/lib.sh"
RUNS=${1:-8}
TOOLS=${TOOLS:-ros2 $ROST2}
cases=(
  "5|lifecycle lifecycle_demo_launch.py"
  "6|nav2_bringup navigation_launch.py use_composition:=True"
  "6|nav2_bringup localization_launch.py use_composition:=True map:=/opt/ros/$ROS_DISTRO/share/nav2_bringup/maps/tb3_sandbox.yaml"
  "6|nav2_bringup navigation_launch.py use_composition:=False"
)
for c in "${cases[@]}"; do
  [[ "$c" =~ ${ONLY:-.} ]] || continue
  secs=${c%%|*}; args=${c#*|}
  for tool in $TOOLS; do
    rcs=(); errs=()
    for i in $(seq 1 $RUNS); do
      f=/tmp/lsr.out
      setsid perl -e '$SIG{INT}=$SIG{QUIT}="DEFAULT"; exec @ARGV' $tool launch $args > $f 2>&1 < /dev/null &
      pid=$!
      sleep $secs
      kill -INT -$pid 2>/dev/null
      for _ in $(seq 1 400); do kill -0 $pid 2>/dev/null || break; sleep 0.05; done
      kill -KILL -$pid 2>/dev/null
      wait $pid; rcs+=($?)
      e=$(grep -o 'Caught exception in launch.*' $f | sed 's/.*traceback): //' | head -1)
      errs+=("${e:-none}")
      sleep 1
    done
    echo "CASE $args | $(basename $tool) | rc: ${rcs[*]}"
    printf '%s\n' "${errs[@]}" | sort | uniq -c | sed "s/^/    launch error: /"
  done
done
