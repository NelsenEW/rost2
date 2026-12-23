#!/bin/bash
# Discovery-range, static-peer and Fast DDS discovery-server checks across two
# containers on a private docker network. Run on the host:
#
#   cp target/debug/rost2 /tmp/rost2-disc && tools/e2e/discovery.sh /tmp/rost2-disc
#
# Container A ("remote host") runs talker + add_two_ints_server; container B
# runs a listener and, for each setting, the same commands through the Python
# ros2 and rost2 (stdout + exit code compared by lib.sh's `check`).
#   RMWS     rmws to test (default: rmw_fastrtps_cpp rmw_cyclonedds_cpp)
#   DOMAIN   ROS_DOMAIN_ID (default 31; DOMAIN+1 is used for discovery server)
#   IMG      test image (default rost2-test:lyrical-full)

if [ "${1:-}" = "--inside" ]; then
  # ---- runs in container B ---------------------------------------------------
  shift
  source /tools/e2e/lib.sh
  SETTLE=${SETTLE:-5}
  VARS="ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT"
  # scenario NAME [VAR=VALUE...] -- with fresh daemons on both sides.
  scenario() {
    local name=$1; shift
    for v in $VARS; do unset $v; done
    for kv in "$@"; do export "$kv"; done
    ros2 daemon stop >/dev/null 2>&1; $ROST2 daemon stop >/dev/null 2>&1
    ros2 daemon start >/dev/null 2>&1; sleep $SETTLE
    echo "--- $name: $*"
    check ${name}_topic_list topic list
    check ${name}_node_list node list
    check ${name}_service_list service list
  }
  # echo_check NAME: one /chatter sample (counter masked).
  echo_check() { FILTER='s/[0-9]\+/N/g' check $1_echo topic echo --once /chatter; }

  if [ "$MODE" = range ]; then
    scenario subnet_default
    echo_check subnet_default
    scenario subnet ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
    scenario system_default ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
    scenario localhost ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    scenario localhost_only ROS_LOCALHOST_ONLY=1
    scenario localhost_only_beats_peers ROS_LOCALHOST_ONLY=1 ROS_STATIC_PEERS=$A_IP
    scenario invalid_range ROS_AUTOMATIC_DISCOVERY_RANGE=BOGUS
    scenario off ROS_AUTOMATIC_DISCOVERY_RANGE=OFF
    scenario off_ignores_peers ROS_AUTOMATIC_DISCOVERY_RANGE=OFF ROS_STATIC_PEERS=$A_IP
    scenario localhost_static_peer ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST "ROS_STATIC_PEERS=$A_IP"
    echo_check localhost_static_peer
    # A fresh Python node may need more than its 1 s first wait for a remote
    # server and print "waiting for service..."; rost2 may not.
    FILTER='s/[0-9]\+/N/g;/^waiting for service/d' check localhost_static_peer_call service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 1, b: 2}"
    scenario localhost_peer_list ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST "ROS_STATIC_PEERS=192.0.2.1;$A_IP"
  else
    # Fast DDS discovery server on A; every DS node is a client. A fresh
    # Python super-client daemon needs a few seconds for the relayed data.
    SETTLE=${DS_SETTLE:-12}
    scenario ds_super_client ROS_DISCOVERY_SERVER=$A_IP:11811 ROS_SUPER_CLIENT=true
    echo_check ds_super_client
    # A fresh Python client participant needs a server round trip before it
    # sees the service and prints "waiting for service..."; rost2 may not.
    FILTER='s/[0-9]\+/N/g;/^waiting for service/d' check ds_super_client_call service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 1, b: 2}"
    check ds_super_client_node_info node info /talker
    scenario ds_super_client_positional "ROS_DISCOVERY_SERVER=$A_IP" ROS_SUPER_CLIENT=TRUE
    # Without the server nothing of the DS graph is visible (no multicast).
    scenario ds_not_a_client
    scenario ds_unreachable_server ROS_DISCOVERY_SERVER=192.0.2.1:11811 ROS_SUPER_CLIENT=true
  fi
  ros2 daemon stop >/dev/null 2>&1; $ROST2 daemon stop >/dev/null 2>&1
  summary
  exit $?
fi

# ---- host driver -------------------------------------------------------------
set -u
BIN=$(realpath "${1:?usage: discovery.sh <rost2 binary>}")
IMG=${IMG:-rost2-test:lyrical-full}
TOOLS=$(cd "$(dirname "$0")/.." && pwd)
DOMAIN=${DOMAIN:-31}
RMWS=${RMWS:-rmw_fastrtps_cpp rmw_cyclonedds_cpp}
TAG=rost2-discovery-$$
NET=$TAG-net
A=$TAG-a; B=$TAG-b
total_fail=0

cleanup() { docker rm -f $A $B >/dev/null 2>&1; docker network rm $NET >/dev/null 2>&1; }
trap cleanup EXIT
docker network create $NET >/dev/null

# pair RMW DOMAIN A_CMD B_CMD: (re)start both containers and their nodes.
pair() {
  docker rm -f $A $B >/dev/null 2>&1
  for c in $A $B; do
    docker run -d --name $c --network $NET -e ROS_DOMAIN_ID=$2 -e RMW_IMPLEMENTATION=$1 \
      -v "$BIN":/rost2:ro -v "$TOOLS":/tools:ro "$IMG" sleep infinity >/dev/null
  done
  docker exec -d $A bash -c "source /opt/ros/\$ROS_DISTRO/setup.bash; $3"
  docker exec -d $B bash -c "source /opt/ros/\$ROS_DISTRO/setup.bash; $4"
  sleep 4
}
run_b() { # MODE
  local a_ip; a_ip=$(docker inspect -f "{{(index .NetworkSettings.Networks \"$NET\").IPAddress}}" $A)
  docker exec -e MODE=$1 -e A_IP=$a_ip $B bash /tools/e2e/discovery.sh --inside || total_fail=$((total_fail+1))
}

for rmw in $RMWS; do
  echo "===== $rmw: discovery range / static peers"
  pair $rmw $DOMAIN \
    "ros2 run demo_nodes_cpp talker & ros2 run demo_nodes_cpp add_two_ints_server & wait" \
    "ros2 run demo_nodes_cpp listener"
  run_b range
done

if [[ " $RMWS " == *" rmw_fastrtps_cpp "* ]]; then
  echo "===== rmw_fastrtps_cpp: discovery server"
  pair rmw_fastrtps_cpp $((DOMAIN+1)) \
    "fastdds discovery -i 0 -l 0.0.0.0 -p 11811 & sleep 1; export ROS_DISCOVERY_SERVER=127.0.0.1:11811; ros2 run demo_nodes_cpp talker & ros2 run demo_nodes_cpp add_two_ints_server & wait" \
    "sleep 1; export ROS_DISCOVERY_SERVER=\$(getent hosts $A | cut -d' ' -f1):11811; ros2 run demo_nodes_cpp listener"
  run_b ds
fi
echo "TOTAL: $total_fail failing run(s)"
[ $total_fail = 0 ]
