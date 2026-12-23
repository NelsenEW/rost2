#!/bin/bash
# rost2 on a machine without ROS and Python: `topic echo` must print what the
# real `ros2` prints, with the message definitions fetched from the publisher.
#   tools/e2e/no_ros.sh ROST2_BINARY      (needs docker)
set -u
BIN=$(realpath "${1:?usage: no_ros.sh <rost2 binary>}")
IMG=${IMG:-rost2-test:lyrical-full}; CLEAN=${CLEAN:-ubuntu:24.04}; DOMAIN=${DOMAIN:-71}
TOOLS=$(cd "$(dirname "$0")/.." && pwd); TAG=rost2-noros-$$; pass=0; fail=0
trap 'docker rm -f $TAG-robot $TAG-clean >/dev/null 2>&1; docker network rm $TAG >/dev/null 2>&1' EXIT
docker network create $TAG >/dev/null
check() { if [ "$2" = "$3" ] && [ -n "$2" ]; then pass=$((pass+1)); echo "PASS $1"; else fail=$((fail+1)); echo "FAIL $1"; diff <(echo "$2") <(echo "$3") | head -${LINES_SHOWN:-8}; fi; }
for rmw in ${RMWS:-rmw_fastrtps_cpp rmw_cyclonedds_cpp rmw_zenoh_cpp}; do
  echo "===== $rmw"
  docker rm -f $TAG-robot $TAG-clean >/dev/null 2>&1
  docker run -d --name $TAG-robot --network $TAG -e ROS_DOMAIN_ID=$DOMAIN -e RMW_IMPLEMENTATION=$rmw -v "$TOOLS":/tools:ro "$IMG" bash -c '
    source /opt/ros/$ROS_DISTRO/setup.bash
    [ $RMW_IMPLEMENTATION != rmw_zenoh_cpp ] || { ros2 run rmw_zenoh_cpp rmw_zenohd >/dev/null 2>&1 & sleep 2; }
    exec python3 /tools/e2e/no_ros_pub.py' >/dev/null
  docker run -d --name $TAG-clean --network $TAG -e ROS_DOMAIN_ID=$DOMAIN -e RMW_IMPLEMENTATION=$rmw \
    -e ZENOH_CONFIG_OVERRIDE="connect/endpoints=[\"tcp/$TAG-robot:7447\"]" -v "$BIN":/usr/local/bin/rost2:ro --entrypoint sleep "$CLEAN" infinity >/dev/null
  docker exec $TAG-clean bash -c '[ ! -e /opt/ros ] && ! command -v python3 >/dev/null' && echo "PASS machine_has_no_ros_and_no_python" || { echo "FAIL machine_has_no_ros_and_no_python"; fail=$((fail+1)); }
  robot() { docker exec $TAG-robot bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash; exec timeout 20 ros2 "$@"' _ "$@" 2>&1; }
  clean() { docker exec $TAG-clean timeout 20 rost2 "$@" 2>&1; }
  until robot topic list | grep -q /transforms; do sleep 0.5; done
  clean topic list >/dev/null; sleep 2   # both daemons know the graph
  check ${rmw}_topic_list "$(robot topic list)" "$(clean topic list)"
  for t in text odom scan imu image transforms diagnostics; do
    check ${rmw}_echo_$t "$(robot topic echo --once /$t)" "$(clean topic echo --once /$t)"
  done
  check ${rmw}_echo_field "$(robot topic echo --once /odom --field pose.pose.position)" "$(clean topic echo --once /odom --field pose.pose.position)"
  # a recording made here must be a normal bag for the real tools
  docker exec $TAG-clean timeout -s INT 5 rost2 bag record -o /tmp/bag --topics /image /odom >/tmp/$TAG.log 2>&1
  docker exec $TAG-clean tar c -C /tmp bag | docker exec -i $TAG-robot tar x -C /tmp
  check ${rmw}_bag_topics "$(printf '/image sensor_msgs/msg/Image\n/odom nav_msgs/msg/Odometry')" \
    "$(robot bag info /tmp/bag | sed -n 's/.*Topic: \([^ ]*\) | Type: \([^ ]*\) | Count: [1-9].*/\1 \2/p' | sort)"
  check ${rmw}_bag_warnings "none" "$(grep -E 'WARN|ERROR' /tmp/$TAG.log | grep -v 'No input serialization format' || echo none)"
  rm -f /tmp/$TAG.log
done
echo "SUMMARY: $pass passed, $fail failed"
[ $fail = 0 ]
