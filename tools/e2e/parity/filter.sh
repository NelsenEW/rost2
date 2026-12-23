# Sourced by tools/e2e/cli_parity.sh (needs lib.sh): `--filter` Python
# expressions on `topic echo` / `topic hz`, and `extensions`,
# `extension_points`, `plugin list`.

# Fixed-content publishers, two per topic so filters have something to pick.
_filter_graph() {
  _FILTER_PIDS=()
  _fpub() { ros2 topic pub -r 10 "$@" >/dev/null 2>&1 & _FILTER_PIDS+=($!); }
  _fpub /flt_str std_msgs/msg/String "{data: hello}"
  _fpub /flt_str std_msgs/msg/String "{data: world}"
  _fpub /flt_pose geometry_msgs/msg/PoseStamped \
    "{header: {frame_id: map}, pose: {position: {x: 1.5, y: -2.0, z: 0.25}, orientation: {w: 1.0}}}"
  _fpub /flt_pose geometry_msgs/msg/PoseStamped \
    "{header: {frame_id: odom}, pose: {position: {x: -2.5, y: 3.0}, orientation: {z: 1.0}}}"
  _fpub /flt_arr std_msgs/msg/Float32MultiArray \
    "{layout: {dim: [{label: rows, size: 3, stride: 3}]}, data: [0.1, 2.5, -3.0]}"
  _fpub /flt_arr std_msgs/msg/Float32MultiArray "{data: [1.0, 2.0]}"
  _fpub /flt_cam sensor_msgs/msg/CameraInfo \
    "{header: {frame_id: cam}, height: 480, width: 640, distortion_model: plumb_bob, d: [0.1, -0.2, 0.0, 0.0, 0.0], k: [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]}"
  _fpub /flt_cam sensor_msgs/msg/CameraInfo "{header: {frame_id: cam2}, height: 240, width: 320}"
  # (`ros2 topic pub` cannot publish byte[] fields: rclpy asserts PyBytes_Check)
  _fpub /flt_u8 std_msgs/msg/UInt8MultiArray "{data: [7, 255]}"
  _fpub /flt_u8 std_msgs/msg/UInt8MultiArray "{data: [1]}"
  _fpub /flt_char std_msgs/msg/Char "{data: 65}"
  _fpub /flt_char std_msgs/msg/Char "{data: 66}"
  ros2 daemon start >/dev/null 2>&1
  local t
  for t in /flt_str /flt_pose /flt_arr /flt_cam /flt_u8 /flt_char; do
    # both tools (and the Python daemon) must see both publishers
    for _ in $(seq 1 50); do
      [ "$(timeout 5 $ROST2 topic info $t 2>/dev/null | sed -n 's/^Publisher count: //p')" = 2 ] &&
        [ "$(timeout 10 ros2 topic info $t 2>/dev/null | sed -n 's/^Publisher count: //p')" = 2 ] && break
      sleep 0.2
    done
  done
  sleep 1
}

# echo_f <name> <topic> <filter> [extra echo args...]: `echo --once` with a filter.
echo_f() {
  local name=$1 topic=$2 expr=$3; shift 3
  check "filter_echo_$name" topic echo --once "$topic" --filter "$expr" "$@"
}

parity_filter() {
  _filter_graph
  # strings
  echo_f str_eq         /flt_str "m.data == 'world'"
  echo_f str_startswith /flt_str "m.data.startswith('hel')"
  echo_f str_in_len     /flt_str "'orl' in m.data and len(m.data) == 5"
  echo_f str_method     /flt_str "m.data.upper() == 'WORLD' or m.data[::-1] == 'olleh' and False"
  echo_f str_slice      /flt_str "m.data[-3:] == 'llo'"
  echo_f str_ternary    /flt_str "(m.data if m.data != 'hello' else '') == 'world'"
  echo_f str_notin      /flt_str "'h' not in m.data"
  echo_f str_format     /flt_str "'%s!' % m.data == 'hello!' and '{}-'.format(m.data) == 'hello-'"
  # nested messages, numbers, chained comparisons
  echo_f pose_frame     /flt_pose "m.header.frame_id == 'odom'"
  echo_f pose_num       /flt_pose "m.pose.position.x > 0"
  echo_f pose_chain     /flt_pose "-3 < m.pose.position.x < 0 < m.pose.position.y"
  echo_f pose_arith     /flt_pose "abs(m.pose.position.x) * 2 >= 5 and m.pose.orientation.z ** 2 == 1"
  echo_f pose_round     /flt_pose "round(m.pose.position.z, 1) == 0.2 or int(m.pose.position.x) == 1"
  echo_f pose_field     /flt_pose "m.x > 0" --field pose.position
  echo_f pose_field_str /flt_pose "m == 'odom'" --field header.frame_id
  echo_f pose_csv       /flt_pose "m.header.frame_id.endswith('dom')" --csv
  echo_f pose_flow      /flt_pose "m.header.frame_id in ('map', 'base')" --flow-style
  echo_f pose_isinst    /flt_pose "isinstance(m.pose.position.x, float) and m.header.stamp.sec == 0 and m.header.frame_id == 'map'"
  # array.array sequences
  echo_f arr_len        /flt_arr "len(m.data) == 2"
  echo_f arr_max        /flt_arr "max(m.data) > 2"
  echo_f arr_genexp     /flt_arr "any(x < 0 for x in m.data)"
  echo_f arr_listcomp   /flt_arr "[x for x in m.data if x > 0.5] == [2.5]"
  echo_f arr_dims       /flt_arr "len(m.layout.dim) > 0 and m.layout.dim[0].label == 'rows'"
  echo_f arr_tolist     /flt_arr "list(m.data) == [1.0, 2.0]"
  echo_f arr_vs_list    /flt_arr "m.data == [1.0, 2.0] or m.data[-1] < 0"
  echo_f arr_sum        /flt_arr "sum(m.data) == 3 and 2.0 in m.data"
  echo_f arr_field      /flt_arr "len(m) == 3" --field data
  # numpy fixed-size arrays, bytes
  echo_f np_any         /flt_cam "(m.k > 400).any()"
  echo_f np_sum         /flt_cam "m.k.sum() == 0 and m.height == 240"
  echo_f np_index       /flt_cam "m.k[0] == 500 and m.k[-1] == 1 and len(m.d) == 5"
  echo_f np_mask        /flt_cam "list(m.k[m.k > 300]) == [500.0, 320.0, 500.0]"
  echo_f np_strs        /flt_cam "m.distortion_model == 'plumb_bob' and m.width > m.height"
  echo_f u8_array       /flt_u8 "m.data[-1] == 255 and m.data.typecode == 'B'"
  echo_f u8_bytes       /flt_u8 "bytes(m.data) == b'\\x01'"
  echo_f char_int       /flt_char "m.data == 66 and chr(m.data) == 'B'"
  echo_f raw_bytes      /flt_str "b'world' in m" --raw
  # filters that never match: no output, timeout exit 0
  echo_f never          /flt_str "m.data == 'nope'" --timeout 3
  echo_f never_falsy    /flt_str "m.data.find('x') + 1" --timeout 3
  # errors raised on the first message (Python: traceback, exit 1)
  echo_f err_name       /flt_str "foo == 1"
  echo_f err_syntax     /flt_str "m.data =="
  echo_f err_attr       /flt_str "m.nope"
  echo_f err_zero       /flt_str "1 / 0"
  echo_f err_np_truth   /flt_cam "m.k > 400"
  echo_f err_type       /flt_str "m.data + 1"
  # hz: rates vary, compare the set of line shapes. Python hz uses a fresh
  # direct node, so whether it warns before discovery completes is timing.
  local nowarn='/^WARNING: topic .* does not appear to be published yet$/d'
  FILTER="$nowarn;s/[0-9][0-9.]*/N/g" UNIQ=1 CMD_TIMEOUT=5 check filter_hz_match topic hz /flt_str --filter "m.data == 'hello'"
  FILTER="$nowarn" CMD_TIMEOUT=5 check filter_hz_never topic hz /flt_str --filter "m.data == 'nope'"
  FILTER="$nowarn" CMD_TIMEOUT=8 check filter_hz_err topic hz /flt_str --filter "m.missing"
  FILTER="$nowarn" CMD_TIMEOUT=8 check filter_hz_syntax topic hz /flt_str --filter "m.data ="
  FILTER="$nowarn" CMD_TIMEOUT=8 check filter_hz_hyphen topic hz /flt_str --filter "-1 > len(m.data)"
  kill "${_FILTER_PIDS[@]}" 2>/dev/null
}

parity_extensions() {
  check ext_extensions extensions
  check ext_extensions_a extensions -a
  check ext_extensions_v extensions -v
  check ext_extensions_av extensions --all --verbose
  check ext_points extension_points
  check ext_points_a extension_points --all
  check ext_points_v extension_points -v
  # a package registering in several plugin resource types lists its manifests
  # in Python set order (random per process): compare the lines as a set
  SORT=1 check ext_plugin_list plugin list
  check ext_plugin_packages plugin list --packages
  check ext_plugin_package plugin list --package rosbag2_storage_mcap
  check ext_plugin_package_none plugin list --package no_such_pkg
}
