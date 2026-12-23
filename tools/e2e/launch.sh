#!/bin/bash
# ros2 launch: Python launch vs native rost2 launch, side by side.
#
#   docker run --rm -e ROS_DOMAIN_ID=60 -v /tmp/rost2-e2e:/rost2:ro -v $PWD/tools:/tools:ro \
#     rost2-test:lyrical-full bash /tools/e2e/launch.sh [case-regex]
#
# Every case runs the same launch file with `ros2 launch` and `rost2 launch`
# (one after the other, each in its own process group, stdin not a tty) and
# compares:
#   * the spawned processes: full argv (temporary parameter files are replaced
#     by a hash of their content, which is compared too) and selected env vars
#   * the node graph (`ros2 node list`) when NODES=1
#   * stdout lines (pids, timestamps, log dirs and addresses normalized; the
#     order of lines from concurrent processes is not significant)
#   * exit code after SIGINT to the process group (or after exiting by itself),
#     and that no child process is left behind
# Also: --print / --show-args output, CLI error handling, startup time and the
# resident memory of the launch supervisor (BENCH=1, default on).
source "$(dirname "$0")/lib.sh"
FIX=$(cd "$(dirname "$0")/launch_fixtures" && pwd)
ONLY=${1:-.}
BENCH=${BENCH:-1}
mkdir -p "$OUT/launch"

want() { [[ "$1" =~ $ONLY ]]; }

# normalize <file>: pids, times, temp files, addresses, log dirs
normalize() {
  sed -E \
    -e 's/(pid \[)[0-9]+(\])/\1PID\2/g' \
    -e 's/(\[pid )[0-9]+/\1PID/g' \
    -e 's#/root/\.ros/log/[^ ]+#LOGDIR#g' \
    -e 's#/tmp/launch_params_[a-z0-9_]+#PARAMFILE#g' \
    -e 's/0x[0-9a-f]+/ADDR/g' \
    -e 's/\[[0-9]{9,}\.[0-9]+\]/[TS]/g' \
    -e 's/(Hello World: )[0-9]+/\1N/g' \
    -e 's/(Publishing: .Hello World: )[0-9]+/\1N/g' \
    -e "s/(I heard: \[Hello World: )[0-9]+/\1N/g" \
    -e 's/(launch_ros_)[0-9]+/\1PID/g' \
    -e 's/_[0-9a-f]{8,}_[0-9]+_[0-9]+/_ANON/g' \
    "$1"
}

# snapshot_procs <pgid> <out>: argv of every process in the group but the leader,
# temporary parameter files replaced by PARAMS<n> and their contents appended
snapshot_procs() {
  local pg=$1 out=$2 pid argv f
  : > "$out"
  local files=()
  while read -r pid; do
    [ "$pid" = "$pg" ] && continue
    [ -r /proc/$pid/cmdline ] || continue
    local argv
    argv=$(tr '\0' '\n' < /proc/$pid/cmdline | sed -e 's/^$/<empty>/' | paste -sd' ')
    case "$argv" in *"ps -o"*|"") continue ;; esac
    # skip the python launch helpers (ros2 daemon) and our own probes
    case "$argv" in *_ros2_daemon*) continue ;; esac
    for f in $(grep -o '/tmp/launch_params_[a-z0-9_]*' <<<"$argv"); do files+=("$f"); done
    echo "$argv" >> "$out"
  done < <(ps -o pid= -g "$pg" | tr -d ' ')
  sed -E -i 's#/tmp/launch_params_[a-z0-9_]+#PARAMFILE#g' "$out"
  sort -o "$out" "$out"
  for f in $(printf '%s\n' "${files[@]}" | sort -u); do
    { echo "--- params"; cat "$f"; } >> "$out.params"
  done
  # one block per file, blocks sorted (the order of files is not significant)
  [ -f "$out.params" ] && python3 -c 'import sys; b=open(sys.argv[1]).read().split("--- params\n"); open(sys.argv[1],"w").write("".join("--- params\n"+x for x in sorted(x for x in b if x)))' "$out.params"
  return 0
}

# env_of <pgid> <var...>: values of selected env vars of the group's processes
env_of() {
  local pg=$1 pid v name; shift
  while read -r pid; do
    [ "$pid" = "$pg" ] && continue
    [ -r /proc/$pid/environ ] || continue
    local name; name=$(tr '\0' ' ' < /proc/$pid/cmdline | cut -c1-60)
    for v in "$@"; do
      printf '%s %s=%s\n' "$(basename "${name%% *}")" "$v" "$(tr '\0' '\n' < /proc/$pid/environ | sed -n "s/^$v=//p")"
    done
  done < <(ps -o pid= -g "$pg" | tr -d ' ') | sort
}

# run_one <tool> <dir> <secs> <launch args...>
#   secs > 0: SIGINT the group after secs; secs = 0: wait (max 30 s) for it to exit by itself
run_one() {
  local tool=$1 dir=$2 secs=$3; shift 3
  rm -rf "$dir"; mkdir -p "$dir"
  rm -f /tmp/launch_params_*
  # background jobs of a script start with SIGINT/SIGQUIT ignored; undo that like a terminal would
  setsid perl -e '$SIG{INT}=$SIG{QUIT}="DEFAULT"; exec @ARGV' $tool launch "$@" > "$dir/stdout" 2> "$dir/stderr" < /dev/null &
  local pid=$!
  local limit start
  if [ "$secs" = 0 ]; then limit=30000; else limit=$(awk "BEGIN{print int($secs*1000)}"); fi
  start=$(date +%s%3N)
  while kill -0 $pid 2>/dev/null && [ $(( $(date +%s%3N) - start )) -lt $limit ]; do sleep 0.05; done
  if [ "$secs" != 0 ] && kill -0 $pid 2>/dev/null; then
    snapshot_procs $pid "$dir/procs"
    env_of $pid ${ENV_VARS:-LISTENER_ENV FEATURE_ENV OVERRIDE_LAUNCH_PROCESS_OUTPUT} > "$dir/env"
    if [ -n "${NODES:-}" ]; then
      for try in 1 2 3; do
        timeout 15 ros2 node list --no-daemon --spin-time 3 2>/dev/null | sed -E 's/(launch_ros_)[0-9]+/\1PID/' | sort > "$dir/nodes"
        # one 3 s look can miss a topic on a loaded host: until two agree
        for look in 1 2 3 4; do
          mv "$dir/topics" "$dir/topics.last" 2>/dev/null
          timeout 15 ros2 topic list --no-daemon --spin-time 3 2>/dev/null | sort > "$dir/topics"
          cmp -s "$dir/topics" "$dir/topics.last" && break
        done
        [ "$(wc -l < "$dir/nodes")" -ge "${NODES}" ] && break
      done
    fi
    echo rss=$(ps -o rss= -p $pid | tr -d ' ') > "$dir/rss"
    kill -INT -$pid 2>/dev/null
  fi
  local t=0
  while kill -0 $pid 2>/dev/null && [ $t -lt 400 ]; do sleep 0.05; t=$((t+1)); done
  if kill -0 $pid 2>/dev/null; then echo "launch did not exit" >> "$dir/stderr"; kill -KILL -$pid 2>/dev/null; fi
  wait $pid; echo $? > "$dir/rc"
  sleep 0.3
  ps -o pid=,args= -g $pid > "$dir/leftover" 2>/dev/null
  if [ -s "$dir/leftover" ]; then kill -KILL -$pid 2>/dev/null; fi
  # After ctrl-c (SIGINT to the whole group) a node exits 0 or, if launch's own
  # SIGINT lands after rclcpp restored SIG_DFL mid-shutdown, -2; and launch
  # only logs "sending signal 'SIGINT'" if it gets there before the node has
  # exited. Python launch hits every variant, so for runs ended by SIGINT
  # they are one outcome.
  local sigint_sed=
  [ "$secs" != 0 ] && sigint_sed='s/^\[(INFO|ERROR)\] (\[[^]]+\]): process has (died \[pid PID, exit code -2, cmd .*|finished cleanly \[pid PID\])$/\2: process ended after SIGINT/;/^\[INFO\] \[[^]]+\]: sending signal .SIGINT. to process\[[^]]+\]$/d'
  # line multiset is timing dependent for periodic node output: compare the set
  normalize "$dir/stdout" | sed -E "$sigint_sed" | { if [ -n "${STDOUT_IGNORE:-}" ]; then grep -vE "$STDOUT_IGNORE"; else cat; fi; } | sort -u > "$dir/stdout.norm"
  normalize "$dir/stderr" > "$dir/stderr.norm"
  return 0
}

# compare_case <name> <secs> <launch args...>
compare_case() {
  local name=$1 secs=$2; shift 2
  want "$name" || return 0
  local a="$OUT/launch/$name/ros2" b="$OUT/launch/$name/rost2"
  run_one ros2 "$a" "$secs" "$@"
  run_one "$ROST2" "$b" "$secs" "$@"
  # RACE=n: Python launch itself ends one way or the other from run to run;
  # rost2's exit code must be one that Python also produces within n more runs
  local r
  for ((r = 0; r < ${RACE:-0}; r++)); do
    cmp -s "$a/rc" "$b/rc" && break
    run_one ros2 "$a" "$secs" "$@"
  done
  local bad=()
  if grep -q "delegated to Python ros2" "$b/stderr"; then bad+=("delegated"); fi
  cmp -s "$a/rc" "$b/rc" || bad+=("rc $(cat $a/rc)/$(cat $b/rc)")
  for f in procs procs.params env nodes topics; do
    [ -f "$a/$f" ] || [ -f "$b/$f" ] || continue
    cmp -s "$a/$f" "$b/$f" 2>/dev/null || bad+=("$f")
  done
  # NOSTDOUT: shutdown output of these nodes is racy in Python launch itself
  [ -n "${NOSTDOUT:-}" ] || cmp -s "$a/stdout.norm" "$b/stdout.norm" || bad+=("stdout")
  [ -n "${CHECK_STDERR:-}" ] && { cmp -s "$a/stderr.norm" "$b/stderr.norm" || bad+=("stderr"); }
  [ -s "$b/leftover" ] && bad+=("leftover-children")
  if [ ${#bad[@]} = 0 ]; then
    pass=$((pass+1)); echo "PASS launch:$name"
  else
    fail=$((fail+1)); echo "FAIL launch:$name (${bad[*]})"
    for f in procs procs.params env nodes topics stdout.norm stderr.norm; do
      [ "$f" = stdout.norm ] && [ -n "${NOSTDOUT:-}" ] && continue
      if [ -f "$a/$f" ] && ! cmp -s "$a/$f" "$b/$f" 2>/dev/null; then
        diff "$a/$f" "$b/$f" | head -${DIFF_LINES:-12} | sed "s/^/     $f: /"
      fi
    done
  fi
}

# compare_cli <name> <launch args...>: print/show-args/errors, stdout+stderr+rc
compare_cli() {
  local name=$1; shift
  want "$name" || return 0
  local d="$OUT/launch/cli_$name"; mkdir -p "$d"
  (cd /tmp && timeout 60 ros2 launch "$@" > "$d/ros2.out" 2> "$d/ros2.err" < /dev/null); echo $? > "$d/ros2.rc"
  (cd /tmp && timeout 60 $ROST2 launch "$@" > "$d/rost2.out" 2> "$d/rost2.err" < /dev/null); echo $? > "$d/rost2.rc"
  for t in ros2 rost2; do
    normalize "$d/$t.out" > "$d/$t.out.n"
    # Python tracebacks: keep only the final exception (its whole message, without the class's module)
    if grep -q '^Traceback' "$d/$t.err"; then awk '/^[A-Za-z_.]+(Error|Exception)?: /{m=""} {m=m $0 "\n"} END{printf "%s", m}' "$d/$t.err" | sed -E '1s/^([a-z_]+\.)+//' > "$d/$t.err.n"; else normalize "$d/$t.err" > "$d/$t.err.n"; fi
  done
  if cmp -s "$d/ros2.out.n" "$d/rost2.out.n" && cmp -s "$d/ros2.err.n" "$d/rost2.err.n" && cmp -s "$d/ros2.rc" "$d/rost2.rc"; then
    pass=$((pass+1)); echo "PASS launch-cli:$name"
  else
    fail=$((fail+1)); echo "FAIL launch-cli:$name (rc $(cat $d/ros2.rc)/$(cat $d/rost2.rc))"
    diff "$d/ros2.out.n" "$d/rost2.out.n" | head -${DIFF_LINES:-12} | sed 's/^/     out: /'
    diff "$d/ros2.err.n" "$d/rost2.err.n" | head -${DIFF_LINES:-12} | sed 's/^/     err: /'
  fi
}

# compare_logs <name> <launch args...>: the files of the run's log directory
# (names, and their lines without times) plus stdout, stderr and exit code
compare_logs() {
  local name=$1; shift
  want "$name" || return 0
  local d="$OUT/launch/log_$name" t tool f; rm -rf "$d"; mkdir -p "$d"
  for t in ros2 rost2; do
    [ $t = ros2 ] && tool=ros2 || tool=$ROST2
    ROS_LOG_DIR="$d/$t.logs" timeout 60 $tool launch "$@" > "$d/$t.out" 2> "$d/$t.err" < /dev/null; echo "rc $?" > "$d/$t.all"
    for f in "$d/$t.out" "$d/$t.err" $(find "$d/$t.logs/latest/" -type f 2>/dev/null | sort); do
      echo "== $(basename "$f" | sed "s/^$t\.//")"
      # asyncio's debug mode reports slow callbacks, whichever they are
      normalize "$f" | grep -v '^Executing <\(Task\|Handle\|TimerHandle\) ' | sed -E -e "s#$d/$t.logs/[^ ]+#LOGDIR#" -e 's/^[0-9]{9,}\.[0-9]+ /TS /' | sort
    done >> "$d/$t.all"
  done
  if cmp -s "$d/ros2.all" "$d/rost2.all"; then pass=$((pass+1)); echo "PASS launch-log:$name"
  else fail=$((fail+1)); echo "FAIL launch-log:$name"; diff "$d/ros2.all" "$d/rost2.all" | head -${DIFF_LINES:-12} | sed 's/^/     /'; fi
}

# bench <tool> <launch file>: time until a listener hears the first message, and supervisor RSS
bench() {
  local tool=$1 file=${2:-talker_listener_launch.xml} f="$OUT/launch/bench.$(basename $tool)"
  local best=999999 spawn_best=999999 rss=0
  for i in 1 2 3 4 5; do
    rm -f "$f"
    local t0; t0=$(date +%s%N)
    setsid perl -e '$SIG{INT}=$SIG{QUIT}="DEFAULT"; exec @ARGV' $tool launch demo_nodes_cpp $file > "$f" 2>&1 < /dev/null &
    local pid=$!
    local ts=0
    while ! grep -q "I heard" "$f" 2>/dev/null; do
      [ $ts = 0 ] && grep -q "listener-2\]: process started" "$f" 2>/dev/null && ts=$(date +%s%N)
      sleep 0.005; [ $(( $(date +%s%N) - t0 )) -gt 20000000000 ] && break
    done
    local t1; t1=$(date +%s%N)
    [ $ts = 0 ] && ts=$t1
    sleep 1
    rss=$(ps -o rss= -p $pid | tr -d ' ')
    kill -INT -$pid; wait $pid 2>/dev/null
    local ms=$(( (t1 - t0) / 1000000 )) sms=$(( (ts - t0) / 1000000 ))
    [ $ms -lt $best ] && best=$ms
    [ $sms -lt $spawn_best ] && spawn_best=$sms
  done
  echo "BENCH launch $(basename $tool) $file: both nodes started after ${spawn_best} ms, first message after ${best} ms, supervisor RSS ${rss} kB"
}

S=demo_nodes_cpp
# ---- own fixtures
compare_case features_xml 0 "$FIX/features.launch.xml"
compare_case features_xml_args 0 "$FIX/features.launch.xml" mode:=b name:=args count:=10
compare_case features_yaml 5 "$FIX/features.launch.yaml"
NODES=3 compare_case nodes_xml 4 "$FIX/nodes.launch.xml"
NODES=2 compare_case nodes_xml_args 4 "$FIX/nodes.launch.xml" ns:=other use_listener:=false rate:=5
compare_case required 0 "$FIX/required.launch.xml"
compare_case respawn 0 "$FIX/respawn.launch.xml"
compare_case stubborn 3 "$FIX/stubborn.launch.xml"
compare_case errors 0 "$FIX/errors.launch.xml"
CHECK_STDERR=1 compare_case lyrical_xml 0 "$FIX/lyrical.launch.xml"
CHECK_STDERR=1 compare_case lyrical_xml_args 0 "$FIX/lyrical.launch.xml" num:=0 level:=error flag:=FALSE
CHECK_STDERR=1 compare_case lyrical_yaml 0 "$FIX/lyrical.launch.yaml"
CHECK_STDERR=1 compare_case lyrical_bad_level 0 "$FIX/bad_level.launch.xml"
CHECK_STDERR=1 compare_case lyrical_bad_bool 0 "$FIX/lyrical.launch.xml" flag:=maybe
CHECK_STDERR=1 compare_case lyrical_bad_len 0 "$FIX/lyrical.launch.xml" num:=two
# composable_lifecycle_node; the container's own output is not launch's
for v in true false; do
  NODES=3 STDOUT_IGNORE='^\[component_container' CHECK_STDERR=1 compare_case "lifecycle_components_$v" 6 "$FIX/lifecycle_components.launch.xml" autostart:=$v
done
STDOUT_IGNORE='^\[component_container' CHECK_STDERR=1 compare_case lifecycle_components_no_ns 0 "$FIX/lifecycle_components.launch.xml" ns:=
compare_cli no_components -p "$FIX/no_components.launch.xml"
compare_logs log_file_default "$FIX/logfile.launch.xml"
compare_logs log_file_name --log-file-name custom "$FIX/logfile.launch.xml"
compare_logs log_file_short -f custom.log "$FIX/logfile.launch.xml"
compare_logs log_file_attached -fcustom "$FIX/logfile.launch.xml"
compare_logs log_file_abbrev --log=custom "$FIX/logfile.launch.xml"
compare_logs log_file_empty -f '' "$FIX/logfile.launch.xml"
compare_logs debug_log -d -f dbg "$FIX/logfile.launch.xml"
compare_logs debug_lyrical -d "$FIX/lyrical.launch.yaml"
compare_cli log_file_no_value "$FIX/logfile.launch.xml" -f
compare_case launch_prefix 0 --launch-prefix 'env PREFIXED=1' --launch-prefix-filter 'ech.*' "$FIX/features.launch.xml"
compare_case show_all 0 -a "$FIX/features.launch.xml"
for f in features.launch.xml features.launch.yaml nodes.launch.xml included.launch.xml errors.launch.xml lyrical.launch.xml lyrical.launch.yaml; do
  compare_cli "print_$f" -p "$FIX/$f"
  compare_cli "args_$f" -s "$FIX/$f"
done
compare_cli no_args
compare_cli missing_pkg nopkg x.launch.py
compare_cli missing_file $S nofile.py
compare_cli malformed_arg $S talker_listener_launch.xml bad
compare_cli prefix_filter_only --launch-prefix-filter x $S talker_listener_launch.xml
compare_cli help -h
compare_cli exclusive -p -s $S talker_listener_launch.xml

# ---- real launch files from the image
NODES=2 compare_case dnc_talker_listener_xml 3 $S talker_listener_launch.xml
NODES=2 compare_case dnc_talker_listener_yaml 3 $S talker_listener_launch.yaml
NODES=2 compare_case dnc_talker_listener_be_xml 3 $S talker_listener_best_effort_launch.xml
NODES=2 compare_case dnc_talker_listener_be_yaml 3 $S talker_listener_best_effort_launch.yaml
NODES=1 compare_case dnc_add_two_ints_xml 3 $S add_two_ints_launch.xml
NODES=1 compare_case dnc_add_two_ints_async_xml 6 $S add_two_ints_async_launch.xml
for f in talker_listener_launch.xml talker_listener_launch.yaml add_two_ints_launch.xml; do
  compare_cli "print_$f" -p $S $f
  compare_cli "args_$f" -s $S $f
done
if [ -z "${NO_PY:-}" ]; then
  NODES=2 compare_case dnc_talker_listener_py 3 $S talker_listener_launch.py
  NODES=2 compare_case dnc_talker_listener_be_py 3 $S talker_listener_best_effort_launch.py
  NODES=1 compare_case dnc_add_two_ints_py 3 $S add_two_ints_launch.py
  NODES=1 compare_case dnc_add_two_ints_async_py 6 $S add_two_ints_async_launch.py
  NODES=2 compare_case dnc_introspect_services_py 3 $S introspect_services_launch.py
  compare_case features_py 0 "$FIX/features.launch.py"
  NODES=1 compare_case features_py_nodes 2.2 "$FIX/features.launch.py" who:=nodes
  NODES=2 compare_case turtlesim_multisim 4 turtlesim multisim.launch.py
  NODES=3 compare_case composition_demo 5 composition composition_demo_launch.py
  # lc_listener only sees the first transitions if it matched /lc_talker/transition_event before
  # lifecycle_service_client (a node, not launch) configures lc_talker: a race between the three
  # child processes that Python launch loses too (2 of 5 runs), so those lines are not compared
  STDOUT_IGNORE="notify callback: Transition from state (unconfigured to configuring|configuring to inactive)" \
    compare_case lifecycle_demo 0 lifecycle lifecycle_demo_launch.py
  NODES=2 NOSTDOUT=1 compare_case lifecycle_demo_nodes 5 lifecycle lifecycle_demo_launch.py
  NODES=1 compare_case rsp_xacro 3 robot_state_publisher rsp-launch-xacro-popen.py
  # With use_composition:=True nobody serves /nav2_container: at ctrl-c the load
  # calls wait for a service on a node that launch_ros is destroying. Python
  # trips over the destroyed node (exit 1, what rost2 does) or, if the wait
  # times out first, abandons it (exit 0). On Lyrical: exit 1 in 14 of 24 runs
  # of localization and 30 of 30 of navigation.
  for comp in False True; do
    RACE=$([ $comp = True ] && echo 8) NOSTDOUT=1 compare_case "nav2_bringup_$comp" 6 nav2_bringup bringup_launch.py use_composition:=$comp map:=/opt/ros/$ROS_DISTRO/share/nav2_bringup/maps/tb3_sandbox.yaml
    RACE=$([ $comp = True ] && echo 8) NOSTDOUT=1 compare_case "nav2_navigation_$comp" 6 nav2_bringup navigation_launch.py use_composition:=$comp
    RACE=$([ $comp = True ] && echo 8) NOSTDOUT=1 compare_case "nav2_localization_$comp" 6 nav2_bringup localization_launch.py use_composition:=$comp map:=/opt/ros/$ROS_DISTRO/share/nav2_bringup/maps/tb3_sandbox.yaml
  done
  for spec in "turtlesim multisim.launch.py" "composition composition_demo_launch.py" "lifecycle lifecycle_demo_launch.py" \
              "nav2_bringup bringup_launch.py" "nav2_bringup navigation_launch.py" "nav2_bringup localization_launch.py" \
              "$S talker_listener_launch.py"; do
    set -- $spec
    compare_cli "print_$1_$2" -p $1 $2
    compare_cli "args_$1_$2" -s $1 $2
  done
  CHECK_STDERR=1 compare_case lyrical_py 0 "$FIX/lyrical.launch.py"
  compare_cli "print_lyrical_py" -p "$FIX/lyrical.launch.py"
  compare_cli "args_lyrical_py" -s "$FIX/lyrical.launch.py"
  compare_cli "print_features_py" -p "$FIX/features.launch.py"
  compare_cli "args_features_py" -s "$FIX/features.launch.py"
fi

if [ "$BENCH" = 1 ] && want bench; then
  for file in talker_listener_launch.xml talker_listener_launch.py; do
    bench ros2 $file
    bench "$ROST2" $file
  done
fi
summary
