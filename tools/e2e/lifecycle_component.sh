#!/bin/bash
# `ros2 lifecycle`, `ros2 component` and `ros2 service info`: Python ros2 vs rost2
# on a live graph (lifecycle demo + component containers), including state changes
# and component load/unload done by one tool and verified by the other.
# Runs inside rost2-test:lyrical-full (see README.md); any RMW, Zenoh starts its router.
source "$(dirname "$0")/lib.sh"
R=$ROST2

if [ "${RMW_IMPLEMENTATION:-}" = rmw_zenoh_cpp ]; then
  # zenoh's WARN logs ("Received ResponseFinal for unknown Request") go to stdout.
  export RUST_LOG=error
  ros2 run rmw_zenoh_cpp rmw_zenohd >/dev/null 2>&1 & sleep 3
fi

# check_err <name> <args...>: like check, and stderr must match too.
check_err() {
  local name=$1; shift
  check "$name" "$@"
  timeout ${CMD_TIMEOUT:-20} ros2 "$@" >/dev/null 2>"$OUT/$name.ros2.err"
  if cmp -s "$OUT/$name.ros2.err" "$OUT/$name.rost2.err"; then pass=$((pass+1)); echo "PASS $name.stderr"
  else fail=$((fail+1)); echo "FAIL $name.stderr"; diff "$OUT/$name.ros2.err" "$OUT/$name.rost2.err" | head -${DIFF_LINES:-12} | sed 's/^/     /'; fi
}
# same <name> <expected stdout> <tool> <args...>: run one tool, compare stdout exactly.
same() {
  local name=$1 want=$2; shift 2
  local got; got=$(timeout ${CMD_TIMEOUT:-20} "$@" 2>"$OUT/$name.err"); local c=$?
  if [ "$got" = "$want" ] && [ $c = 0 ]; then pass=$((pass+1)); echo "PASS $name"
  else fail=$((fail+1)); echo "FAIL $name (exit $c)"; diff <(echo "$want") <(echo "$got") | sed 's/^/     /'; sed 's/^/     err: /' "$OUT/$name.err" | head -5; fi
}

# ---- graph ------------------------------------------------------------------
ros2 run lifecycle lifecycle_talker >/dev/null 2>&1 &
ros2 run lifecycle lifecycle_talker --ros-args -r __node:=lc_two >/dev/null 2>&1 &
ros2 run lifecycle lifecycle_talker --ros-args -r __node:=_lc_hidden >/dev/null 2>&1 &
ros2 run lifecycle lifecycle_listener >/dev/null 2>&1 &
ros2 run rclcpp_components component_container >/dev/null 2>&1 &
ros2 run demo_nodes_cpp add_two_ints_server >/dev/null 2>&1 &
# A client with no server (Python service call waits forever for it).
ros2 service call /no_server std_srvs/srv/Empty >/dev/null 2>&1 &
sleep 4
[ "${RMW_IMPLEMENTATION:-}" = rmw_zenoh_cpp ] || ros2 daemon start >/dev/null 2>&1
sleep 2

# ---- service info ---------------------------------------------------------------
# First, before any service calls: the client counts would otherwise include
# endpoints of exited rost2 processes that Fast DDS peers keep until the lease
# expires (~50 s).
check svc_info service info /add_two_ints
check svc_info_lifecycle service info /lc_talker/get_state
check svc_info_client_only service info /no_server
check_err svc_info_missing service info /nope
check_err svc_info_relative service info add_two_ints
check_err svc_info_hidden service info /ComponentManager/_container/load_node
check svc_info_hidden_flag service --include-hidden-services info /ComponentManager/_container/load_node
check svc_info_noarg service info

# ---- lifecycle: read-only ----------------------------------------------------
check lc_nodes lifecycle nodes
check lc_nodes_a lifecycle nodes -a
check lc_nodes_c lifecycle nodes -c
check lc_nodes_ac lifecycle nodes --all --count-nodes
check lc_get_all lifecycle get
check lc_get_all_hidden lifecycle get --include-hidden-nodes
check lc_get_one lifecycle get /lc_talker
check lc_get_relative lifecycle get lc_two
check lc_get_hidden_flag lifecycle get /_lc_hidden --include-hidden-nodes
check_err lc_get_hidden_noflag lifecycle get /_lc_hidden
check_err lc_get_missing lifecycle get /nope
check_err lc_get_not_lifecycle lifecycle get /lc_listener
check lc_list lifecycle list /lc_talker
check lc_list_a lifecycle list /lc_talker -a
check lc_list_relative lifecycle list lc_talker --all
check lc_list_hidden lifecycle list /_lc_hidden --include-hidden-nodes
check_err lc_list_hidden_noflag lifecycle list /_lc_hidden
check_err lc_list_missing lifecycle list /nope
check lc_list_noarg lifecycle list
check_err lc_set_missing lifecycle set /nope configure
check_err lc_set_unknown lifecycle set /lc_talker bogus
check_err lc_set_unknown_id lifecycle set /lc_talker 42
check lc_set_noarg lifecycle set /lc_talker

# ---- lifecycle: transitions, each tool verified by the other ------------------
same lc_set_configure_rost2 "Transitioning successful" $R lifecycle set /lc_talker configure
check lc_get_inactive lifecycle get /lc_talker
check lc_list_inactive lifecycle list /lc_talker
same lc_set_activate_python_by_id "Transitioning successful" ros2 lifecycle set /lc_talker 3
same lc_get_active_rost2 "active [3]" $R lifecycle get /lc_talker
same lc_set_deactivate_rost2_by_id "Transitioning successful" $R lifecycle set /lc_talker 4
same lc_get_inactive_python "inactive [2]" ros2 lifecycle get /lc_talker
same lc_set_cleanup_rost2 "Transitioning successful" $R lifecycle set lc_talker cleanup
check lc_get_all_mixed lifecycle get
same lc_set_hidden_rost2 "Transitioning successful" $R lifecycle set /_lc_hidden configure --include-hidden-nodes
same lc_get_hidden_python "inactive [2]" ros2 lifecycle get /_lc_hidden --include-hidden-nodes
same lc_set_shutdown_rost2 "Transitioning successful" $R lifecycle set /lc_two shutdown
check lc_get_finalized lifecycle get /lc_two
check lc_list_finalized lifecycle list /lc_two
check_err lc_set_finalized lifecycle set /lc_two configure

# ---- component types (ament index, no graph) ------------------------------------
check comp_types component types
check comp_types_pkg component types composition
check comp_types_pkg2 component types demo_nodes_cpp
check comp_types_none component types std_msgs
check_err comp_types_missing component types no_such_pkg

# ---- component list / load / unload -----------------------------------------------
check comp_list_empty component list
check comp_list_containers component list --containers-only
check comp_list_one_empty component list /ComponentManager
check_err comp_list_missing component list /nope
check_err comp_list_relative component list ComponentManager
check_err comp_load_missing component load /nope composition composition::Talker
check_err comp_load_bad_plugin component load /ComponentManager composition composition::Nope
check comp_load_noarg component load /ComponentManager composition

# Python loads uid 1, rost2 loads uid 2 (with every option), then each unloads the other's.
same comp_load_python "Loaded component 1 into '/ComponentManager' container node as '/talker'" \
  ros2 component load /ComponentManager composition composition::Talker
same comp_load_rost2 "Loaded component 2 into '/ComponentManager' container node as '/ns/my_listener'" \
  $R component load /ComponentManager composition composition::Listener -n my_listener --node-namespace /ns \
  -r chatter:=chat -p use_sim_time:=true --extra-argument use_intra_process_comms:=true
same comp_load_rost2_q "3  /Server" $R component load -q /ComponentManager composition composition::Server
sleep 1
check comp_list_loaded component list
check comp_list_loaded_one component list /ComponentManager
check comp_list_loaded_containers component list --containers-only
check comp_list_loaded_one_co component list /ComponentManager --containers-only
# Let both graphs catch up with the new nodes (slow under load on Cyclone).
for _ in $(seq 1 20); do
  $R node list 2>/dev/null | grep -qx /ns/my_listener && ros2 node list 2>/dev/null | grep -qx /ns/my_listener && break
  sleep 0.5
done
same comp_param_from_rost2_load "Boolean value is: True" ros2 param get /ns/my_listener use_sim_time
FILTER='/Node:/d' check comp_remap_from_rost2_load node info /ns/my_listener
ok comp_remap_applied "grep -q '/ns/chat: example_interfaces/msg/String' $OUT/comp_remap_from_rost2_load.rost2"
same comp_unload_rost2 "Unloaded component 1 from '/ComponentManager' container node" $R component unload /ComponentManager 1
same comp_unload_python "Unloaded component 2 from '/ComponentManager' container node" ros2 component unload /ComponentManager 2
check comp_list_after_unload component list
check_err comp_unload_unknown component unload /ComponentManager 999
check_err comp_unload_missing component unload /nope 1
check comp_unload_badint component unload /ComponentManager x
check comp_unload_negative component unload /ComponentManager -1
check comp_unload_noarg component unload /ComponentManager
same comp_load_python_q "4  /talker" ros2 component load -q /ComponentManager composition composition::Talker
same comp_unload_rost2_multi "$(printf '3\n4')" $R component unload -q /ComponentManager 3 +4
check comp_list_drained component list

ok comp_load_log_level '$R component load /ComponentManager composition composition::Talker --log-level debug | grep -q "^Loaded component"'
# ---- component standalone ---------------------------------------------------------
# Each tool runs its own container; the other lists it, then Ctrl-C (SIGINT to
# the process group) shuts it down and both exit codes must match.
setsid $R component standalone composition composition::Talker -c sa_rost2 -n sa_talker >"$OUT/sa_rost2.out" 2>&1 &
sa_r=$!
setsid ros2 component standalone composition composition::Talker -c sa_py -n sa_talker >"$OUT/sa_py.out" 2>&1 &
sa_p=$!
for _ in $(seq 1 30); do
  timeout 10 ros2 component list /sa_rost2 2>/dev/null | grep -q sa_talker &&
    timeout 10 $R component list /sa_py 2>/dev/null | grep -q sa_talker && break
  sleep 0.5
done
same comp_standalone_rost2_listed_by_python "1  /sa_talker" ros2 component list /sa_rost2
same comp_standalone_python_listed_by_rost2 "1  /sa_talker" $R component list /sa_py
kill -INT -- -$sa_r -$sa_p 2>/dev/null
# Watchdog: a tool that hangs after SIGINT gets SIGKILL (and its exit code differs).
(sleep 20; kill -KILL -- -$sa_r -$sa_p) 2>/dev/null & wd=$!
wait $sa_r; c_r=$?; wait $sa_p; c_p=$?
kill $wd 2>/dev/null
ok "comp_standalone_exit ($c_p vs $c_r)" "[ $c_p = $c_r ]"
# Python needs >20 s here when the host is loaded (its load_node wait loop); give both 45 s.
CMD_TIMEOUT=45 check comp_standalone_bad_plugin component standalone composition composition::Nope -c sa_bad
check comp_standalone_noarg component standalone composition

summary
