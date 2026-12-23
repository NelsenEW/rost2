#!/usr/bin/env bash
# CLI parity between Python ros2 and rost2 (no Python fallback allowed):
#   * -h/--help of every command and verb (list generated from the installed ros2cli)
#   * argparse usage errors (stderr + exit code 2) generated per option from the
#     parser dump: missing values, bad types, bad choices, mutually exclusive
#     pairs, ambiguous abbreviations, unknown commands/verbs, missing positionals
#   * terminal-width dependent wrapping (COLUMNS)
#   * ros2 run: --prefix (shlex), exit-code and signal reporting
#   * fragments in tools/e2e/parity/*.sh (doctor, multicast, --filter, extensions, ...)
#
#   docker run --rm --cap-add SYS_ADMIN -e ROS_DOMAIN_ID=70 -v /tmp/rost2-e2e:/rost2:ro -v $PWD/tools:/tools:ro \
#     rost2-test:lyrical-full bash /tools/e2e/cli_parity.sh
#
# Knobs: ONLY=<regex> restricts generated cases by name; SKIP_GENERATED=1; SKIP_GRAPH=1;
# SKIP_FRAGMENTS=1. The graph section uses ROS_DOMAIN_ID+1 (keep both in your range).
HERE=$(cd "$(dirname "$0")" && pwd)
source "$HERE/lib.sh"

# check_err <name> <args...>: compare stdout, stderr and exit code.
check_err() {
  local name=$1; shift
  if [ -n "${ONLY:-}" ] && ! [[ $name =~ $ONLY ]]; then return; fi
  timeout ${CMD_TIMEOUT:-20} ros2 "$@" >"$OUT/$name.ros2" 2>"$OUT/$name.ros2.err" </dev/null; local c1=$?
  timeout ${CMD_TIMEOUT:-20} $ROST2 "$@" >"$OUT/$name.rost2" 2>"$OUT/$name.rost2.err" </dev/null; local c2=$?
  if [ -n "${FILTER:-}" ]; then
    sed -i -e "$FILTER" "$OUT/$name.ros2" "$OUT/$name.rost2" "$OUT/$name.ros2.err" "$OUT/$name.rost2.err"
  fi
  # Python prints set-valued choices in hash-randomized order: compare sorted.
  perl -pi -e 's/\{([^{}\s]+,[^{}\s]+)\}/"{".join(",",sort split(",",$1))."}"/ge; s/\(choose from ([^)]*)\)/"(choose from ".join(", ",sort split(", ",$1)).")"/ge; s/(options are: )([a-z0-9_]+(?:, [a-z0-9_]+)+)\./$1.join(", ",sort split(", ",$2))."."/ge' \
    "$OUT/$name.ros2" "$OUT/$name.rost2" "$OUT/$name.ros2.err" "$OUT/$name.rost2.err"
  # Uncaught Python exceptions: compare the exception line, not the traceback.
  if grep -q '^Traceback' "$OUT/$name.ros2.err"; then
    tail -n1 "$OUT/$name.ros2.err" >"$OUT/$name.ros2.err.t"; mv "$OUT/$name.ros2.err.t" "$OUT/$name.ros2.err"
    tail -n1 "$OUT/$name.rost2.err" >"$OUT/$name.rost2.err.t"; mv "$OUT/$name.rost2.err.t" "$OUT/$name.rost2.err"
  fi
  if grep -q "delegated to Python ros2" "$OUT/$name.rost2.err"; then
    fail=$((fail+1)); echo "FAIL $name (rost2 delegated to Python)"
  elif cmp -s "$OUT/$name.ros2" "$OUT/$name.rost2" && cmp -s "$OUT/$name.ros2.err" "$OUT/$name.rost2.err" && [ $c1 = $c2 ]; then
    pass=$((pass+1)); echo "PASS $name"
  else
    fail=$((fail+1)); echo "FAIL $name (exit ros2=$c1 rost2=$c2) [ros2 $*]"
    diff "$OUT/$name.ros2" "$OUT/$name.rost2" | head -${DIFF_LINES:-12} | sed 's/^/     out /'
    diff "$OUT/$name.ros2.err" "$OUT/$name.rost2.err" | head -${DIFF_LINES:-12} | sed 's/^/     err /'
  fi
}

# ---- generated: help + argparse errors for every command/verb ---------------
if [ -z "${SKIP_GENERATED:-}" ]; then
  python3 /tools/gen_cli_spec.py --json >"$OUT/spec.json" 2>"$OUT/spec.err" || { echo "spec dump failed"; cat "$OUT/spec.err"; }
  python3 "$HERE/parity/cases.py" "$OUT/spec.json" >"$OUT/cases.sh"
  echo "# $(grep -c . "$OUT/cases.sh") generated cases over $(python3 -c "import json,sys; print(len(json.load(open(sys.argv[1]))))" "$OUT/spec.json") parsers"
  source "$OUT/cases.sh"
fi

# ---- fragments owned by sub-packages (doctor/multicast, --filter, extensions) ------
# Run first, on a clean graph: endpoints of short-lived processes started below
# stay in Python's daemon cache until their lease expires and would show up in
# `doctor -r`.
if [ -z "${SKIP_FRAGMENTS:-}" ]; then
  for f in "$HERE"/parity/*.sh; do [ -f "$f" ] && source "$f"; done
  for fn in $(declare -F | awk '{print $3}' | grep '^parity_'); do "$fn"; done
fi

# ---- hand-written argparse cases --------------------------------------------
check_err root_noargs
check_err cmd_noverb_topic topic
check_err cmd_noverb_daemon daemon
check_err unknown_cmd foo
check_err unknown_cmd_h -h foo
check_err unknown_verb topic bogus
check_err root_opt_then_cmd --use-python-default-buffering topic -h
check_err root_opt_abbrev --use-py topic -h
check_err help_after_verb_args topic echo /x --qos-depth 3 -h
check_err error_before_help topic echo --qos-depth zz -h
check_err help_before_error topic echo -h --qos-depth zz
check_err unrecognized_multi topic list --a --b x
check_err sub_unrecognized_then_required param get --zz
check_err doctor_mutex_short doctor -r -rf
check_err doctor_mutex_combined doctor -rrf
check_err hello_ep_short doctor hello -ep zz
check_err hello_ep_attached doctor hello -ep0
check_err pub_neg_number topic pub -r -1 /t std_msgs/msg/String
check_err pub_once_combined topic pub -1x /t std_msgs/msg/String
check_err interface_show_stdin_empty interface show -
check_err interface_show_empty interface show ''
check_err double_dash_verb topic -- list
check_err run_missing run
# bag record pre-parses -s/--storage with its own parser; the plugin picks options
check_err bag_record_storage_sqlite3_h bag record -s sqlite3 -h
check_err bag_record_storage_mcap_h bag record --storage mcap -h
check_err bag_record_storage_novalue bag record -s
check_err bag_record_storage_bad bag record --stor zz -h
check_err bag_record_preset_sqlite3 bag record -s sqlite3 --storage-preset-profile zstd_fast
check_err run_missing_exe run demo_nodes_cpp
for cols in 40 60 100 160; do
  for path in "" "topic" "topic echo" "topic pub" "doctor" "bag record" "param dump" "launch"; do
    COLUMNS=$cols check_err "cols${cols}_${path// /_}" $path -h
  done
done
COLUMNS=60 check_err cols60_error topic echo --qos-reliability zz

# interface show reads the type from stdin when given '-'
check_stdin() {
  local name=$1 input=$2; shift 2
  printf '%s' "$input" | ros2 "$@" >"$OUT/$name.ros2" 2>"$OUT/$name.ros2.err"; local c1=$?
  printf '%s' "$input" | $ROST2 "$@" >"$OUT/$name.rost2" 2>"$OUT/$name.rost2.err"; local c2=$?
  ok "$name" 'cmp -s "$OUT/$name.ros2" "$OUT/$name.rost2" && cmp -s "$OUT/$name.ros2.err" "$OUT/$name.rost2.err" && [ $c1 = $c2 ]'
}
check_stdin interface_show_pipe 'std_msgs/msg/String' interface show -
check_stdin interface_show_pipe_blank $'\n' interface show -

# ---- ros2 run -----------------------------------------------------------------
check_err run_no_pkg run no_such_pkg foo
check_err run_no_exe run demo_nodes_cpp no_such_exe
check_err run_prefix_args run --prefix "sh -c 'echo \"prefix:\$0:\$#\"' pre" demo_nodes_cpp talker a 'b c' --flag -- -x
check_err run_prefix_quotes run --prefix "env 'FOO=a b' sh -c 'echo \"\$FOO\"' --" demo_nodes_cpp talker
check_err run_exit_3 run --prefix "sh -c 'exit 3' --" demo_nodes_cpp talker
check_err run_exit_255 run --prefix "sh -c 'exit 255' --" demo_nodes_cpp talker
check_err run_segv run --prefix "sh -c 'kill -SEGV \$\$' --" demo_nodes_cpp talker
check_err run_abrt run --prefix "sh -c 'kill -ABRT \$\$' --" demo_nodes_cpp talker
check_err run_term run --prefix "sh -c 'kill -TERM \$\$' --" demo_nodes_cpp talker
check_err run_prefix_unclosed run --prefix "sh -c 'x" demo_nodes_cpp talker
check_err run_ok run --prefix "true" demo_nodes_cpp talker
# SIGINT to the whole process group: the child dies, ros2 run reports it
sigint_case() {
  local tool=$1 out=$2 pid
  # new session + default SIGINT disposition (background jobs inherit SIG_IGN)
  python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.setsid(); os.execvp(sys.argv[1], sys.argv[1:])' \
    $tool run demo_nodes_cpp talker >"$out" 2>&1 &
  pid=$!
  sleep 3
  kill -INT -- -$pid
  wait $pid
  echo "rc=$?" >>"$out"
}
sigint_case ros2 "$OUT/run_sigint.ros2"
sigint_case "$ROST2" "$OUT/run_sigint.rost2"
ok run_sigint_report '[ "$(grep -E "^\[ros2run\]|^rc=" "$OUT/run_sigint.ros2")" = "$(grep -E "^\[ros2run\]|^rc=" "$OUT/run_sigint.rost2")" ]'

# ---- graph-backed spellings (abbreviations, combined flags, canonical forms) -----
if [ -z "${SKIP_GRAPH:-}" ]; then
  # own domain: endpoints the fragments left behind linger in Python's daemon
  # cache until their DDS lease expires and would show up in `topic list`
  export ROS_DOMAIN_ID=$((ROS_DOMAIN_ID + 1))
  start_demo_graph
  check abbrev_hidden topic list --include-hidden -t
  check combined_tv topic list -tv
  check combined_ct topic list -c
  check node_info_abbrev node info --inc /talker
  check param_get_eq param get /talker use_sim_time
  check param_list_filter param list /talker --filter 'use_.*'
  check topic_type_eq topic type /chatter
  check service_type_abbrev service list --show
  check iface_show_abbrev interface show --no-c std_msgs/msg/Header
  check iface_list_combined interface list -m
  check pkg_exec_abbrev pkg executables demo_nodes_cpp --full
  FILTER='s/[0-9][0-9]*/N/g' check echo_once_eq topic echo --once --qos-reliability=reliable /chatter
  check echo_unknown_topic topic echo /no_such_topic
  FILTER='s/[0-9][0-9]*/N/g' check echo_field_short topic echo -f data --once /chatter
fi


summary
