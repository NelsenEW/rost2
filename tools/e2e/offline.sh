#!/usr/bin/env bash
# A computer without any network (docker --network none): both tools see the same graph.
#   docker run --rm --network none -e ROS_DOMAIN_ID=43 -v $PWD/target/release/rost2:/rost2:ro \
#     -v $PWD/tools:/tools:ro rost2-test:lyrical-full bash /tools/e2e/offline.sh
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
source "$(dirname "$0")/lib.sh"
start_demo_graph
sleep 5
ros2 daemon start >/dev/null 2>&1; $ROST2 daemon start >/dev/null 2>&1; sleep 5
ok graph_not_empty 'ros2 node list | grep -q /talker'
SORT=1 check node_list node list
SORT=1 check topic_list_t topic list -t
SORT=1 check service_list_t service list -t
SORT=1 check node_info node info /talker
SORT=1 check param_list param list /talker
check param_get param get /talker use_sim_time
FILTER='s/[0-9][0-9]*/N/g' check echo_once topic echo --once /chatter
FILTER='s/0x[0-9a-f]*/X/g' check service_call service call /add_two_ints example_interfaces/srv/AddTwoInts '{a: 1, b: 2}'
SORT=1 check node_list_no_daemon node list --no-daemon --spin-time 3
ros2 daemon stop >/dev/null 2>&1; $ROST2 daemon stop >/dev/null 2>&1
summary
