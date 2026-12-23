#!/usr/bin/env bash
# Regression check: rost2 topic echo must receive every message, for every workload.
#   docker run --rm -e ROS_DOMAIN_ID=<id> [-e RMW_IMPLEMENTATION=...] [-e FASTDDS_BUILTIN_TRANSPORTS=UDPv4] \
#     -v $PWD/target/release/rost2:/rost2:ro -v $PWD/tools:/tools:ro rost2-test:lyrical-full \
#     bash /tools/bench/echo/check.sh
here=$(cd "$(dirname "$0")" && pwd); fail=0
for w in "small 1000 10" "100k 100 10" "1m 30 10"; do
  for t in ${TOOLS:-ros2 rost2}; do
    line=$(bash "$here/run.sh" $t $w 2>/dev/null); echo "$line"
    if [ $t = rost2 ]; then
      set -- $(echo "$line" | sed -n 's/.*recv *\([0-9]*\)\/\([0-9]*\).*/\1 \2/p')
      [ "${1:-0}" -ge "${2:-1}" ] || { echo "FAIL rost2 dropped messages: $line"; fail=1; }
    fi
  done
done
[ $fail = 0 ] && echo "PASS echo regression" || { echo "FAIL echo regression"; exit 1; }
