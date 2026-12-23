# ros2 doctor / wtf / doctor hello / multicast parity checks.
# Sourced by tools/e2e/cli_parity.sh (after lib.sh); call `parity_doctor`.
# The hello interop part needs a second UTS namespace (`unshare -u`, i.e. a
# container started with --cap-add SYS_ADMIN); it is skipped otherwise.

# Normalize host/run specific bits of doctor output:
#  - QoS pairs of Python's own CLI nodes (_ros2cli_*: the Python daemon, or
#    the DirectNode it spins up) do not exist for rost2
#  - "Failed modules:" is printed from a Python set
#  - TOPIC LIST counts and TopicCheck warnings: Python counts endpoints with a
#    fresh node after a fixed 0.5 s spin, which under load misses endpoints
#    (rost2's view is asserted separately against the known graph)
_doctor_norm() {
  # entries of Python's own CLI nodes first (they span several lines)
  sed -e '/^topic \[type\]/{N;N;N;/_ros2cli/d}' \
      -e '/^service  *: /{N;N;/_ros2cli/d}' |
  sed -e 's/^\(\(publisher\|subscriber\|service\|client\) count *: \)[0-9]*$/\1N/' |
  awk '/^Failed modules:/{n=split($0,a," "); m=0; for(i=3;i<=n;i++) w[++m]=a[i];
         for(i=1;i<=m;i++) for(j=i+1;j<=m;j++) if (w[j]<w[i]) {t=w[i]; w[i]=w[j]; w[j]=t}
         s=""; for(i=1;i<=m;i++) s=s" "w[i]; print "Failed modules:" s; delete w; next} {print}'
}

# dcheck <name> <args...>: like `check`, but normalizes with _doctor_norm and
# also compares stderr (ros2doctor's warnings, sorted) as <name>.stderr.
dcheck() {
  local name=$1; shift
  local c1 c2 try
  # Python's TopicCheck can miss endpoints (0.5 s DirectNode spin), which
  # flips "N/M check(s) failed" under -iw: retry a mismatch a few times.
  for try in 1 2 3; do
    timeout ${CMD_TIMEOUT:-60} ros2 "$@" >"$OUT/$name.ros2.raw" 2>"$OUT/$name.ros2.err.raw"; c1=$?
    timeout ${CMD_TIMEOUT:-60} $ROST2 "$@" >"$OUT/$name.rost2.raw" 2>"$OUT/$name.rost2.err.raw"; c2=$?
    _doctor_norm <"$OUT/$name.ros2.raw" >"$OUT/$name.ros2"; _doctor_norm <"$OUT/$name.rost2.raw" >"$OUT/$name.rost2"
    cmp -s "$OUT/$name.ros2" "$OUT/$name.rost2" && break
  done
  grep -v '/topic.py: ' "$OUT/$name.ros2.err.raw" | sort >"$OUT/$name.ros2.err"
  grep -v '/topic.py: ' "$OUT/$name.rost2.err.raw" | sort >"$OUT/$name.rost2.err"
  if grep -q "delegated to Python ros2" "$OUT/$name.rost2.err"; then
    fail=$((fail+1)); echo "FAIL $name (rost2 delegated to Python)"
  elif cmp -s "$OUT/$name.ros2" "$OUT/$name.rost2" && [ $c1 = $c2 ]; then
    pass=$((pass+1)); echo "PASS $name"
  else
    fail=$((fail+1)); echo "FAIL $name (exit ros2=$c1 rost2=$c2)"
    diff "$OUT/$name.ros2" "$OUT/$name.rost2" | head -${DIFF_LINES:-12} | sed 's/^/     /'
  fi
  if cmp -s "$OUT/$name.ros2.err" "$OUT/$name.rost2.err"; then
    pass=$((pass+1)); echo "PASS $name.stderr"
  else
    fail=$((fail+1)); echo "FAIL $name.stderr"
    diff "$OUT/$name.ros2.err" "$OUT/$name.rost2.err" | head -${DIFF_LINES:-12} | sed 's/^/     /'
  fi
}

# _mc_pair <receiver> <sender> <out>: receive one multicast datagram with one
# tool while the other sends it; the sender's ephemeral port is masked.
_mc_pair() {
  local rx=$1 tx=$2 out=$3
  timeout 10 $rx multicast receive >"$out" 2>&1 &
  local pid=$!
  sleep 1.5
  $tx multicast send >/dev/null 2>&1
  wait $pid
  sed -i -e 's/^\(Received from [0-9.]*\):[0-9]*:/\1:PORT:/' "$out"
}

parity_doctor() {
  local pids=()
  # Extra graph: a publisher without subscriber (TopicCheck warning) and an
  # incompatible best-effort publisher -> reliable subscription (QoS error).
  ros2 topic pub -r 2 -n lonely_pub /lonely std_msgs/msg/String "{data: x}" >/dev/null 2>&1 & pids+=($!)
  ros2 run demo_nodes_cpp listener --ros-args -r __node:=be_listener -r chatter:=/be_topic >/dev/null 2>&1 & pids+=($!)
  ros2 topic pub -r 2 -n be_pub --qos-reliability best_effort /be_topic std_msgs/msg/String "{data: y}" >/dev/null 2>&1 & pids+=($!)
  sleep 5

  dcheck doctor doctor
  dcheck wtf wtf
  dcheck doctor_r doctor -r
  dcheck doctor_report doctor --report
  dcheck doctor_rf doctor -rf
  dcheck doctor_iw doctor -iw
  dcheck doctor_rf_iw doctor -rf -iw
  dcheck doctor_ep doctor -ep
  dcheck doctor_r_ep doctor -r -ep
  dcheck doctor_rf_iw_ep doctor --report-failed --include-warnings --exclude-packages
  dcheck wtf_r_ep wtf -r -ep
  # TopicCheck / TopicReport of rost2 against the known graph
  $ROST2 doctor >/dev/null 2>"$OUT/rs_topics.err"
  # (counts settle once discovery of every endpoint completed; retry a few times)
  for _ in 1 2 3 4 5; do
    $ROST2 doctor -r >"$OUT/rs_topics" 2>/dev/null
    [ "$(grep -A2 "^topic *: /be_topic$" "$OUT/rs_topics" | tr -s " " | tr "\n" "|")" = "topic : /be_topic|publisher count : 1|subscriber count : 1|" ] && break
    grep -A2 "^topic *: /be_topic$" "$OUT/rs_topics" | sed 's/^/     retry: /'
    sleep 2
  done
  ok doctor_topic_warnings '[ "$(grep -o "UserWarning: [PS][a-z]* without .*" "$OUT/rs_topics.err" | sort | tr "\n" "|")" = "UserWarning: Publisher without subscriber detected on /lonely.|" ]'
  ok doctor_topic_report '[ "$(grep -A2 "^topic *: /be_topic$" "$OUT/rs_topics" | tr -s " " | tr "\n" "|")" = "topic : /be_topic|publisher count : 1|subscriber count : 1|" ]'
  # rosdistro index unavailable / empty URL / unset or unknown distro
  ROSDISTRO_INDEX_URL=file:///nonexistent/index.yaml dcheck doctor_noindex doctor -rf -iw
  ROSDISTRO_INDEX_URL= dcheck doctor_emptyindex doctor -iw -rf
  ROS_DISTRO= dcheck doctor_nodistro doctor -r
  ROS_DISTRO=nosuchdistro dcheck doctor_unknowndistro doctor -rf -iw

  kill "${pids[@]}" 2>/dev/null; wait "${pids[@]}" 2>/dev/null

  # hello with no other host around: identical tables
  check doctor_hello_once doctor hello -1
  check doctor_hello_once_opts doctor hello --once -t chat_hello -pp 0.5 -ep 0.2
  check wtf_hello_once wtf hello -1 --ttl 2

  # multicast
  check multicast_send multicast send
  check multicast_send_opts multicast send --ttl 3 --port 49151
  _mc_pair ros2 ros2 "$OUT/mc_py_py"
  _mc_pair "$ROST2" ros2 "$OUT/mc_rs_py"
  _mc_pair ros2 "$ROST2" "$OUT/mc_py_rs"
  _mc_pair "$ROST2" "$ROST2" "$OUT/mc_rs_rs"
  ok multicast_rx_rost2_from_ros2 'grep -q "Hello World" "$OUT/mc_rs_py" && cmp -s "$OUT/mc_py_py" "$OUT/mc_rs_py"'
  ok multicast_rx_ros2_from_rost2 'grep -q "Hello World" "$OUT/mc_py_rs" && cmp -s "$OUT/mc_py_py" "$OUT/mc_py_rs"'
  ok multicast_rx_rost2_from_rost2 'cmp -s "$OUT/mc_py_py" "$OUT/mc_rs_rs"'

  # hello across "hosts": the peer runs in its own UTS namespace with another
  # hostname; each side must count the other's topic messages and datagrams.
  if unshare -u true 2>/dev/null; then
    local pair local_tool peer_tool tag ppid
    for pair in "ros2:$ROST2" "$ROST2:ros2"; do
      local_tool=${pair%%:*}; peer_tool=${pair#*:}
      if [ "$local_tool" = ros2 ]; then tag=py_hears_rs; else tag=rs_hears_py; fi
      # /proc/sys is read-only in containers: use sethostname(2) directly.
      # Python's hello ignores SIGTERM-driven shutdown here, hence KILL.
      unshare -u sh -c "python3 -c 'import socket; socket.sethostname(\"peerhost\")' && exec timeout -s KILL 15 $peer_tool doctor hello -ep 0.1 -pp 100" >/dev/null 2>&1 &
      ppid=$!
      sleep 4
      timeout -s KILL 20 $local_tool doctor hello -1 -ep 3 >"$OUT/hello_$tag" 2>&1
      kill $ppid 2>/dev/null; wait $ppid 2>/dev/null
      ok "doctor_hello_$tag" "awk '/^Subscribed from:/{s=1} /^Multicast/{s=0} s && \$1==\"peerhost\"{a=1} /^Received from:/{r=1} r && \$1==\"peerhost\"{b=1} END{exit !(a&&b)}' '$OUT/hello_$tag'"
    done
  else
    echo "SKIP doctor_hello interop (needs unshare -u: run the container with --cap-add SYS_ADMIN)"
  fi
}
