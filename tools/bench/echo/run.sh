#!/usr/bin/env bash
# Echo throughput/CPU/RSS for one tool and workload; run inside rost2-test:lyrical-full.
#   run.sh <ros2|rost2> <small|100k|1m> <rate_hz> <seconds>
# Prints: tool kind rate recv got/sent cpu (publishing window only) peakRSS.
source /opt/ros/$ROS_DISTRO/setup.bash
tool=$1 kind=$2 rate=$3 secs=$4
here=$(cd "$(dirname "$0")" && pwd)
type=std_msgs/msg/String; [ "$kind" != small ] && type=std_msgs/msg/Float32MultiArray
bin=ros2; [ "$tool" = rost2 ] && bin=${ROST2:-/rost2}
# Start the publisher first (it waits for a subscriber) so that both tools see
# it when echo picks its QoS: with no publisher yet, echo falls back to the
# sensor_data profile (BEST_EFFORT), and whether that happens would depend on
# how fast each tool starts. Ask the tool under test, as its graph is what echo uses.
python3 "$here/pub.py" $kind $rate $secs > /tmp/pub.out 2>&1 &
ppid=$!
until $bin topic info /bench 2>/dev/null | grep -q "^Publisher count: [1-9]" || ! kill -0 $ppid 2>/dev/null; do sleep 0.2; done
$bin topic echo /bench $type > /tmp/echo.out 2>/tmp/echo.err &
pid=$!
cpu() { awk '{print $14+$15}' /proc/$pid/stat; }
until grep -q "PUB start" /tmp/pub.out 2>/dev/null || ! kill -0 $ppid 2>/dev/null; do sleep 0.02; done
c0=$(cpu)
wait $ppid
c1=$(cpu); hwm=$(awk '/VmHWM/{print $2}' /proc/$pid/status)
kill -TERM $pid 2>/dev/null; sleep 0.3; kill -9 $pid 2>/dev/null; wait $pid 2>/dev/null
got=$(grep -c '^---' /tmp/echo.out)
sent=$(sed -n 's/PUB sent=\([0-9]*\).*/\1/p' /tmp/pub.out)
lost=""
if [ "$kind" = small ] && [ "$got" -lt "${sent:-0}" ]; then  # where did the numbered messages go missing?
  lost="  lost $(grep -o "^data: [0-9]*" /tmp/echo.out | awk -v n="$sent" '{seen[$2+0]=1} END {for (i=0;i<n;i++) if (!seen[i]) {if (f=="") f=i; l=i; c++} print c " in #" f "-#" l}')"
fi
printf "%-6s %-5s %5sHz  recv %6s/%-6s  cpu %6.2fs  peakRSS %4d MB%s\n" $tool $kind $rate "$got" "$sent" "$(awk "BEGIN{print ($c1-$c0)/100}")" $((hwm/1024)) "$lost"
