#!/bin/bash
# DDS vendor configuration checks (CYCLONEDDS_URI, Fast DDS XML profiles) on a
# two-computer "robot" network: two containers on a private 10.42.0.0/24 LAN
# (A = 10.42.0.1, B = 10.42.0.2), both also on a second "wifi" network, and
# multicast between them blocked (tc egress drop of 224.0.0.0/4 on every
# interface; multicast inside one container still works). Run on the host:
#
#   tools/e2e/vendor_config.sh /tmp/rost2-bin
#
# A runs talker, add_two_ints_server and parameter_blackboard, B a listener,
# all with the robot profile (tools/e2e/vendor_fixtures/). Each scenario sets
# a configuration for the command-line tools on B and compares Python ros2 and
# rost2 (lib.sh `check`), with assertions that the scenario really reaches (or
# really does not reach) the nodes on A.
#   DOMAIN  ROS_DOMAIN_ID (default 41; DOMAIN+1 for Fast DDS). Keep it <= 100:
#           higher domains' well-known ports lie in the ephemeral port range,
#           which makes the ParticipantIndex=none scenarios racy.
#   RMWS    default: rmw_cyclonedds_cpp rmw_fastrtps_cpp
#   IMG     default rost2-test:lyrical-full

FIX=/tools/e2e/vendor_fixtures
if [ "${1:-}" = "--inside" ]; then
  # ---- runs in container B ---------------------------------------------------
  shift
  source /tools/e2e/lib.sh
  SETTLE=${SETTLE:-4}
  VARS="CYCLONEDDS_URI FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE SKIP_DEFAULT_XML_FILE PEER_IP"
  sees() { grep -q '^/talker$' "$OUT/$1_node_list.ros2" && grep -q '^/talker$' "$OUT/$1_node_list.rost2"; }
  sees_none() { ! grep -q '^/talker$' "$OUT/$1_node_list.ros2" && ! grep -q '^/talker$' "$OUT/$1_node_list.rost2"; }
  # scenario NAME expect(remote|local|any) [VAR=VALUE...]
  scenario() {
    local name=$1 expect=$2; shift 2
    for v in $VARS; do unset $v; done
    cd /
    for kv in "$@"; do
      case "$kv" in CWD=*) cd "${kv#CWD=}" ;; *) export "$kv" ;; esac
    done
    ros2 daemon stop >/dev/null 2>&1; $ROST2 daemon stop >/dev/null 2>&1
    # both daemons warm for the same time (same live graph)
    ros2 daemon start >/dev/null 2>&1; $ROST2 daemon start >/dev/null 2>&1; sleep $SETTLE
    echo "--- $name: $*"
    SORT=1 check ${name}_node_list node list
    SORT=1 check ${name}_topic_list topic list -t
    SORT=1 check ${name}_service_list service list
    case $expect in
      remote)
        ok ${name}_sees_remote_nodes "sees $name"
        FILTER='s/[0-9]\+/N/g' check ${name}_echo topic echo --once /chatter
        SORT=1 check ${name}_param_list param list /parameter_blackboard
        ;;
      local) ok ${name}_isolated_from_remote "sees_none $name" ;;
      # reached only through A's periodic SPDP to B's well-known ports: the
      # long-lived daemons get it within a few announcement periods; fresh
      # per-command participants race it, so only daemon-backed lists count.
      remote-daemon) ok ${name}_sees_remote_nodes "sees $name" ;;
    esac
  }

  if [ "$MODE" = cyclone ]; then
    INLINE_B=$(sed -e '/^<?xml/d' -e '/<!--/,/-->/d' $FIX/cyclone_robot_b.xml | tr -d '\n')
    PEERS='<Peers><Peer address="10.42.0.1"/></Peers><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>'
    LAN_IF=$(ip -o -4 addr show | awk '$4 ~ /^10\.42\.0\.2\// {print $2}')
    scenario robot_file remote CYCLONEDDS_URI=$FIX/cyclone_robot_b.xml
    FILTER='s/[0-9]\+/N/g;/^waiting for service/d' check robot_file_service_call service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 1, b: 2}"
    check robot_file_param_get param get /parameter_blackboard use_sim_time
    check robot_file_node_info node info /talker
    scenario robot_file_uri remote CYCLONEDDS_URI=file://$FIX/cyclone_robot_b.xml
    scenario robot_inline remote "CYCLONEDDS_URI=$INLINE_B"
    scenario multi_source remote "CYCLONEDDS_URI=file://$FIX/cyclone_base_b.xml, <Discovery>$PEERS</Discovery>"
    scenario multi_source_override local "CYCLONEDDS_URI=$FIX/cyclone_robot_b.xml,<Disc><Tag>not_the_robot</Tag></Disc>"
    scenario abbreviated_deprecated remote "CYCLONEDDS_URI=<General><NetworkInterfaceAddress>10.42.0.2</NetworkInterfaceAddress><AllowMulticast>spdp</AllowMulticast></General><Discovery><Peers><Peer address=\"10.42.0.1\"/></Peers><ParticipantIndex>auto</ParticipantIndex></Discovery>"
    scenario iface_by_name_unicast remote "CYCLONEDDS_URI=<Gen><Interfaces><NetworkInterface name=\"$LAN_IF\"/></></Gen><Gen><AllowMulticast>false</></><Disc>$PEERS</>"
    scenario env_expansion remote PEER_IP=10.42.0.1 "CYCLONEDDS_URI=<Discovery><Peers><Peer address=\"\${PEER_IP}\"/></Peers><ParticipantIndex>auto</ParticipantIndex></Discovery>"
    scenario peer_with_port remote "CYCLONEDDS_URI=<Discovery><Peers><Peer address=\"10.42.0.1:$((7410 + 250 * ROS_DOMAIN_ID))\"/><Peer address=\"10.42.0.1:$((7412 + 250 * ROS_DOMAIN_ID))\"/><Peer address=\"10.42.0.1:$((7414 + 250 * ROS_DOMAIN_ID))\"/></Peers><ParticipantIndex>auto</ParticipantIndex></Discovery>"
    scenario domain_matching remote "CYCLONEDDS_URI=<CycloneDDS><Domain id=\"$ROS_DOMAIN_ID\"><Discovery>$PEERS</Discovery></Domain></CycloneDDS>"
    # Scenarios without peers of their own must also leave the well-known
    # ports (ParticipantIndex none): A's peer list probes B's well-known
    # ports every ~2 s, so whether a tool on such a port has heard from A yet
    # is a race (between the two tools as much as between runs).
    NONE='<Discovery><ParticipantIndex>none</ParticipantIndex></Discovery>'
    # A Domain for another id is skipped (its peers would reach A) ...
    scenario domain_other local "CYCLONEDDS_URI=$NONE,<CycloneDDS><Domain id=\"99\"><Discovery>$PEERS</Discovery></Domain></CycloneDDS>"
    # ... and one for this id applies (its Tag isolates the tools even from B's listener).
    scenario domain_matching_tag local "CYCLONEDDS_URI=<CycloneDDS><Domain id=\"$ROS_DOMAIN_ID\"><Discovery><Tag>isolated</Tag></Discovery></Domain></CycloneDDS>"
    scenario pinned_no_peers local "CYCLONEDDS_URI=<General><Interfaces><NetworkInterface address=\"10.42.0.2\"/></Interfaces><AllowMulticast>spdp</AllowMulticast></General>$NONE"
    scenario index_none_no_peers local "CYCLONEDDS_URI=$NONE"
    # No configuration: the rmw default (ParticipantIndex auto) puts both
    # daemons on well-known ports, which A's peer list probes every ~2 s.
    # Cyclone 11 (Lyrical) stops probing a peer that has not answered for 30 s,
    # so there both tools stay alone; the lists must agree either way.
    SETTLE=9 scenario no_config any
    scenario ros_static_peers remote ROS_STATIC_PEERS=10.42.0.1
    unset ROS_STATIC_PEERS
    scenario missing_file any CYCLONEDDS_URI=/no/such/cyclonedds.xml
  else
    # Fast DDS 3 (Kilted and later) says FASTDDS where version 2 said FASTRTPS.
    FAST=FASTDDS OTHER=FASTRTPS; [ -e /opt/ros/$ROS_DISTRO/lib/libfastdds.so ] || { FAST=FASTRTPS OTHER=FASTDDS; }
    # Fast DDS: B's profile pins 10.42.0.2 and lists A as initial peer; A's
    # profile pins 10.42.0.1 and has no peers.
    scenario fast_xml remote ${FAST}_DEFAULT_PROFILES_FILE=/tmp/fastdds_b.xml
    FILTER='s/[0-9]\+/N/g;/^waiting for service/d' check fast_xml_service_call service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 1, b: 2}"
    mkdir -p /tmp/cwd && cp /tmp/fastdds_b.xml /tmp/cwd/DEFAULT_${FAST}_PROFILES.xml
    scenario fast_cwd_default_file remote CWD=/tmp/cwd
    scenario fast_cwd_skipped local CWD=/tmp/cwd SKIP_DEFAULT_XML_FILE=1
    scenario fast_no_profile local
    # rmw_fastrtps on version 3 still reads the old name; version 2 does not know the new one
    [ $OTHER = FASTRTPS ] && other=remote || other=local
    scenario fast_other_name $other ${OTHER}_DEFAULT_PROFILES_FILE=/tmp/fastdds_b.xml
  fi
  ros2 daemon stop >/dev/null 2>&1; $ROST2 daemon stop >/dev/null 2>&1
  summary
  exit $?
fi

# ---- host driver -------------------------------------------------------------
set -u
BIN=$(realpath "${1:?usage: vendor_config.sh <rost2 binary>}")
IMG=${IMG:-rost2-test:lyrical-full}
TOOLS=$(cd "$(dirname "$0")/.." && pwd)
DOMAIN=${DOMAIN:-41}
RMWS=${RMWS:-rmw_cyclonedds_cpp rmw_fastrtps_cpp}
TAG=rost2-vendor-$$
LAN=$TAG-lan; WIFI=$TAG-wifi
A=$TAG-a; B=$TAG-b
total_fail=0

cleanup() { docker rm -f $A $B >/dev/null 2>&1; docker network rm $LAN $WIFI >/dev/null 2>&1; }
trap cleanup EXIT
# Pick free /24s for the two networks (another run may hold 10.42.0.0/24).
# The robot LAN: 10.42.0.1 and .2 are the two computers (the docker gateway
# moves out of the way to .254).
docker network create --subnet 10.42.0.0/24 --gateway 10.42.0.254 $LAN >/dev/null || { echo "cannot create 10.42.0.0/24 network"; exit 1; }
for _ in 1 2 3 4 5 6 7 8; do
  docker network create --subnet 10.$((RANDOM % 50 + 200)).$((RANDOM % 250)).0/24 $WIFI >/dev/null 2>&1 && break
done
OUTDIR=${OUTDIR:-/tmp/$TAG-out}; mkdir -p "$OUTDIR"

block_multicast() { # container: drop multicast leaving any interface (other hosts)
  docker exec $1 bash -c 'for i in $(ls /sys/class/net | grep -v "^lo$"); do
      tc qdisc add dev $i clsact && tc filter add dev $i egress protocol ip prio 1 u32 match ip dst 224.0.0.0/4 action drop || exit 1
    done'
}

fastdds_xml() { # me [peer]
  cat <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<dds xmlns="http://www.eprosima.com">
  <profiles>
    <transport_descriptors>
      <transport_descriptor>
        <transport_id>robot_lan</transport_id>
        <type>UDPv4</type>
        <interfaceWhiteList><address>$1</address></interfaceWhiteList>
      </transport_descriptor>
    </transport_descriptors>
    <participant profile_name="robot" is_default_profile="true">
      <rtps>
        <useBuiltinTransports>false</useBuiltinTransports>
        <userTransports><transport_id>robot_lan</transport_id></userTransports>
${2:+        <builtin>
          <initialPeersList>
            <locator><udpv4><address>$2</address></udpv4></locator>
          </initialPeersList>
        </builtin>}
      </rtps>
    </participant>
  </profiles>
</dds>
EOF
}

# pair RMW DOMAIN ENV_A ENV_B
pair() {
  docker rm -f $A $B >/dev/null 2>&1
  docker run -d --name $A --cap-add NET_ADMIN --network $LAN --ip 10.42.0.1 -e ROS_DOMAIN_ID=$2 -e RMW_IMPLEMENTATION=$1 \
    -v "$BIN":/rost2:ro -v "$TOOLS":/tools:ro "$IMG" sleep infinity >/dev/null
  docker run -d --name $B --cap-add NET_ADMIN --network $LAN --ip 10.42.0.2 -e ROS_DOMAIN_ID=$2 -e RMW_IMPLEMENTATION=$1 \
    -v "$OUTDIR/$1":/tmp/e2e -v "$BIN":/rost2:ro -v "$TOOLS":/tools:ro "$IMG" sleep infinity >/dev/null
  mkdir -p "$OUTDIR/$1"
  docker network connect $WIFI $A && docker network connect $WIFI $B || { echo "FAIL second network"; total_fail=$((total_fail+1)); }
  block_multicast $A && block_multicast $B || { echo "FAIL could not block multicast"; total_fail=$((total_fail+1)); }
  # A has no initial peers: it only learns of participants on B that
  # contact it first (multicast is blocked), so the tools on B reach A only
  # through their own profile.
  fastdds_xml 10.42.0.1 | docker exec -i $A tee /tmp/fastdds_a.xml >/dev/null
  fastdds_xml 10.42.0.2 10.42.0.1 | docker exec -i $B tee /tmp/fastdds_b.xml >/dev/null
  docker exec -d $B bash -c "source /opt/ros/\$ROS_DISTRO/setup.bash; export $4; ros2 run demo_nodes_cpp listener"
  sleep 1
  docker exec -d $A bash -c "source /opt/ros/\$ROS_DISTRO/setup.bash; export $3; ros2 run demo_nodes_cpp talker & ros2 run demo_nodes_cpp add_two_ints_server & ros2 run demo_nodes_cpp parameter_blackboard & wait"
  sleep 4
}

# Multicast really is blocked between the two computers (and works inside one).
multicast_probe() {
  local p=0 f=0
  docker exec $A bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash; timeout 6 ros2 multicast receive' > /tmp/$TAG-mc-a.txt 2>&1 &
  docker exec $B bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash; sleep 1; timeout 6 ros2 multicast receive' > /tmp/$TAG-mc-b.txt 2>&1 &
  sleep 2; docker exec $B bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash; ros2 multicast send' >/dev/null 2>&1; wait
  if grep -q "Received from" /tmp/$TAG-mc-a.txt; then echo "FAIL multicast_blocked_between_computers"; f=1; else echo "PASS multicast_blocked_between_computers"; fi
  if grep -q "Received from" /tmp/$TAG-mc-b.txt; then echo "PASS multicast_works_inside_one_computer"; else echo "FAIL multicast_works_inside_one_computer"; f=1; fi
  rm -f /tmp/$TAG-mc-*.txt
  [ $f = 0 ] || total_fail=$((total_fail+1))
}

run_b() {
  if [ -n "${KEEP:-}" ]; then  # leave the pair running for manual checks
    echo "KEEP: containers $A $B (docker rm -f $A $B; docker network rm $LAN $WIFI)"; trap - EXIT; exit 0
  fi
  docker exec -e MODE=$1 $B bash /tools/e2e/vendor_config.sh --inside || total_fail=$((total_fail+1))
}

for rmw in $RMWS; do
  case $rmw in
    rmw_cyclonedds_cpp)
      echo "===== rmw_cyclonedds_cpp: CYCLONEDDS_URI (robot profile, multicast blocked)"
      pair $rmw $DOMAIN CYCLONEDDS_URI=file://$FIX/cyclone_robot_a.xml CYCLONEDDS_URI=file://$FIX/cyclone_robot_b.xml
      multicast_probe
      run_b cyclone ;;
    rmw_fastrtps_cpp)
      echo "===== rmw_fastrtps_cpp: XML profiles (multicast blocked)"
      pair $rmw $((DOMAIN+1)) "FASTDDS_DEFAULT_PROFILES_FILE=/tmp/fastdds_a.xml FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_a.xml" "FASTDDS_DEFAULT_PROFILES_FILE=/tmp/fastdds_b.xml FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_b.xml"
      run_b fastdds ;;
  esac
done
echo "TOTAL: $total_fail failing run(s)"
[ $total_fail = 0 ]
