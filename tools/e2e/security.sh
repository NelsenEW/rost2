#!/bin/bash
# SROS2 checks: a secured talker/listener/add_two_ints graph (keystore and
# enclaves made by the Python `ros2 security`), queried by the Python ros2 and
# rost2 with the same ROS_SECURITY_* settings. Runs inside rost2-test:lyrical-full:
#
#   docker run --rm -e ROS_DOMAIN_ID=35 -v /tmp/rost2-e2e:/rost2:ro -v $PWD/tools:/tools:ro \
#     rost2-test:lyrical-full bash /tools/e2e/security.sh
#
# RMW_IMPLEMENTATION=rmw_cyclonedds_cpp runs the secured nodes on Cyclone.
source "$(dirname "$0")/lib.sh"
SETTLE=${SETTLE:-4}
KS=/tmp/sros2_keystore
DIGITS='s/[0-9]\+/N/g'

ros2 security create_keystore $KS >/dev/null
for e in /talker_listener/talker /talker_listener/listener /add_two_ints /cli /blackboard; do
  ros2 security create_enclave $KS $e >/dev/null
done

export ROS_SECURITY_KEYSTORE=$KS ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce
ros2 run demo_nodes_cpp talker --ros-args --enclave /talker_listener/talker >/dev/null 2>&1 &
ros2 run demo_nodes_cpp listener --ros-args --enclave /talker_listener/listener >/dev/null 2>&1 &
ros2 run demo_nodes_cpp add_two_ints_server --ros-args --enclave /add_two_ints >/dev/null 2>&1 &
ros2 run demo_nodes_cpp parameter_blackboard --ros-args --enclave /blackboard >/dev/null 2>&1 &
sleep $SETTLE

# setting [VAR=VALUE...]: security environment for the next checks, fresh daemons.
setting() {
  unset ROS_SECURITY_ENABLE ROS_SECURITY_STRATEGY ROS_SECURITY_ENCLAVE_OVERRIDE ROS_SECURITY_KEYSTORE
  for kv in "$@"; do export "$kv"; done
  echo "--- $*"
  ros2 daemon stop >/dev/null 2>&1; $ROST2 daemon stop >/dev/null 2>&1
  ros2 daemon start >/dev/null 2>&1; sleep $SETTLE
}

# Secured CLI with its own enclave: full access.
setting ROS_SECURITY_KEYSTORE=$KS ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_ENCLAVE_OVERRIDE=/cli
check enforce_topic_list topic list
check enforce_topic_list_t topic list -t
check enforce_node_list node list
check enforce_service_list service list
check enforce_topic_info topic info /chatter
check enforce_node_info node info /talker
FILTER=$DIGITS check enforce_echo topic echo --once /chatter
# A fresh secured Python node may need more than its 1 s first wait for the
# server (PKI-DH handshakes) and print "waiting for service..."; rost2 may not.
FILTER="$DIGITS;/^waiting for service/d" check enforce_call service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 1, b: 2}"
check enforce_param_list param list /talker
check enforce_param_get param get /talker use_sim_time
check enforce_param_set param set /blackboard foo 42
check enforce_param_get_set param get /blackboard foo
# rost2 publishes, the secured listener's log shows nothing to compare; a
# secured Python echo receives it instead.
( timeout 30 ros2 topic echo --once /sec_pub std_msgs/msg/String > $OUT/sec_pub.echo 2>/dev/null & )
sleep 3
ROST2_DEBUG=1 timeout 25 $ROST2 topic pub -1 -w 1 /sec_pub std_msgs/msg/String "{data: secret}" >/dev/null 2>$OUT/sec_pub.rost2.err
sleep 2
for _ in $(seq 1 20); do grep -q "data: secret" $OUT/sec_pub.echo && break; sleep 0.5; done
ok enforce_pub_reaches_python 'grep -q "data: secret" $OUT/sec_pub.echo'
grep -q "data: secret" $OUT/sec_pub.echo || grep -v "ros_discovery_info\|sample writer" $OUT/sec_pub.rost2.err | tail -5 | sed 's/^/     /'

# generate_policy groups nodes by their context's enclave (participant
# USER_DATA "enclave=...;"): the talker must land under /talker_listener/talker.
rm -f $OUT/policy.ros2.xml $OUT/policy.rost2.xml
timeout 30 ros2 security generate_policy $OUT/policy.ros2.xml >/dev/null 2>&1
timeout 30 $ROST2 security generate_policy $OUT/policy.rost2.xml >/dev/null 2>$OUT/generate_policy.err
ok generate_policy_enclaves 'cmp -s $OUT/policy.ros2.xml $OUT/policy.rost2.xml && grep -q "enclave path=\"/talker_listener/talker\"" $OUT/policy.rost2.xml'
diff $OUT/policy.ros2.xml $OUT/policy.rost2.xml | head -${DIFF_LINES:-12} | sed 's/^/     /'

# Permissive with an enclave that does not exist: unsecured participant, which
# sees the secured participants but none of their (protected) endpoints.
setting ROS_SECURITY_KEYSTORE=$KS ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Permissive ROS_SECURITY_ENCLAVE_OVERRIDE=/nope
check permissive_missing_topic_list topic list
check permissive_missing_node_list node list
check permissive_missing_service_list service list

# Security not enabled at all: same view.
setting
check plain_topic_list topic list
check plain_node_list node list

# Enforce without a valid enclave / keystore: rcl init fails, nothing printed, exit 1.
setting ROS_SECURITY_KEYSTORE=$KS ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce ROS_SECURITY_ENCLAVE_OVERRIDE=/nope
check enforce_missing_enclave_topic_list topic list
check enforce_missing_enclave_node_list node list --no-daemon
check enforce_missing_enclave_echo topic echo --once /chatter
setting ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce
check enforce_no_keystore_topic_list topic list --no-daemon

ros2 daemon stop >/dev/null 2>&1; $ROST2 daemon stop >/dev/null 2>&1
summary
