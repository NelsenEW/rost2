#!/bin/bash
# `ros2 pkg create` and `ros2 security`: rost2 against the Python tools.
# Runs inside rost2-test:lyrical-full (sros2, colcon, build-essential):
#
#   docker run --rm -e ROS_DOMAIN_ID=81 -v /tmp/rost2-f2:/rost2:ro \
#     -v $PWD/tools:/tools:ro rost2-test:lyrical-full bash /tools/e2e/pkg_security.sh
source "$(dirname "$0")/lib.sh"
W=/tmp/f2
rm -rf $W && mkdir -p $W/work $W/py $W/rs
export USER=tester LOGNAME=tester
export HOME=$W/home && mkdir -p $HOME

# PART=pkg | sec runs one half (they are independent); default both.
if [ "${PART:-pkg}" = pkg ]; then
# ---------------------------------------------------------------- pkg create
# pc <case> <args...>: run `pkg create` with both tools from the same working
# directory (so printed paths match), move each tree aside, then compare
# stdout + exit code and the generated trees byte for byte.
pc() {
  local name=$1; shift
  for t in py rs; do
    rm -rf $W/work && mkdir -p $W/work/pre && cd $W/work
    [ -n "${PRE:-}" ] && eval "$PRE"
    if [ $t = py ]; then cmd=ros2; else cmd=$ROST2; fi
    timeout 20 $cmd pkg create "$@" >$OUT/pc_$name.$t 2>$OUT/pc_$name.$t.err; echo $? >$OUT/pc_$name.$t.rc
    rm -rf $W/$t/$name && mv $W/work $W/$t/$name
  done
  cd /
  if grep -q "delegated to Python ros2" $OUT/pc_$name.rs.err; then
    fail=$((fail+1)); echo "FAIL pc_$name (rost2 delegated to Python)"; return
  fi
  if cmp -s $OUT/pc_$name.py $OUT/pc_$name.rs && cmp -s $OUT/pc_$name.py.rc $OUT/pc_$name.rs.rc \
     && diff -r --no-dereference $W/py/$name $W/rs/$name >$OUT/pc_$name.diff 2>&1; then
    pass=$((pass+1)); echo "PASS pc_$name"
  else
    fail=$((fail+1)); echo "FAIL pc_$name (exit ros2=$(cat $OUT/pc_$name.py.rc) rost2=$(cat $OUT/pc_$name.rs.rc))"
    { diff $OUT/pc_$name.py $OUT/pc_$name.rs; cat $OUT/pc_$name.diff; } | head -${DIFF_LINES:-12} | sed 's/^/     /'
  fi
}

pc cmake_default    a_default
pc cmake_full       a_full --build-type ament_cmake --node-name my_node --library-name my_lib \
                    --dependencies rclcpp std_msgs --license Apache-2.0 --description "Full pkg" \
                    --maintainer-name "Ann O'Neil" --maintainer-email ann@example.com
pc cmake_lib        a_lib --library-name lib2x_util --dependencies rclcpp
pc cmake_node_deps  a_node --node-name talker --dependencies rclcpp std_msgs --license BSD-3-Clause
pc cmake_nodeps_lib a_nodeps --node-name n1 --library-name l1
pc cmake_same_name  a_same --node-name foo --library-name foo
pc fmt2             a_fmt2 --package-format 2 --package_format 2 --license MIT
pc plain_cmake      c_default --build-type cmake
pc plain_cmake_full c_full --build-type cmake --node-name main_node --library-name core_lib --dependencies rclcpp std_msgs
pc plain_cmake_lib  c_lib --build-type cmake --library-name only_lib
pc plain_cmake_node c_node --build-type cmake --node-name only_node
pc python_default   p_default --build-type ament_python
pc python_full      p_full --build-type ament_python --node-name my_node --library-name my_lib \
                    --dependencies rclpy std_msgs --license MIT-0 --description 'Quotes "and" <xml> & stuff'
pc python_test      test --build-type ament_python
pc cargo_default    r_default --build-type ament_cargo
pc cargo_full       r_full --build-type ament_cargo --node-name rnode --dependencies std_msgs --license GPL-3.0-only
pc license_list     x_list --license '?'
pc license_unknown  x_unknown --license "Proprietary"
pc dest_dir         d_pkg --destination-directory out/nested/ --node-name n
PRE='mkdir exists' pc exists exists
pc abbrev           a_abbrev --build ament_cmake --node x --lib y --desc short
for lic in Apache-2.0 BSL-1.0 BSD-2.0 BSD-2-Clause BSD-3-Clause GPL-3.0-only LGPL-3.0-only MIT MIT-0; do
  l=${lic//[-.]/_}; pc "lic_$lic" "l_${l,,}" --license $lic --build-type ament_python
done
if command -v git >/dev/null; then
  git config --global user.email from.git@example.com
  pc git_email g_pkg
  git config --global user.name "Git  Person"
  pc git_name g_name
  git config --global --unset user.email
  pc git_name_only g_name_only --maintainer-name ""
  rm -f $HOME/.gitconfig
fi

# colcon build every rost2-generated package. Skipped: ament_cargo (needs
# rclrs) and c_full, whose upstream plain-cmake template links a shared
# library against ${rclcpp_LIBRARIES} and hangs in the linker (the
# Python-generated tree is byte-identical and hangs the same way).
ws=$W/ws && rm -rf $ws && mkdir -p $ws/src
for d in $W/rs/*/; do
  for p in $d*/ $d*/*/*/; do
    [ -f $p/package.xml ] || continue
    grep -q ament_cargo $p/package.xml && continue
    [ "$(basename $p)" = c_full ] && continue
    n=$(basename $p); [ -e $ws/src/$n ] || cp -r $p $ws/src/$n
  done
done
(cd $ws && timeout 900 colcon build --event-handlers console_direct- >$OUT/colcon.log 2>&1)
ok colcon_build_rost2_packages "grep -q 'Summary: .* packages finished' $OUT/colcon.log && ! grep -q 'Failed' $OUT/colcon.log"
ok colcon_built_count "[ \$(ls $ws/install | grep -vc -e setup -e local_setup -e _local_setup -e COLCON_IGNORE) -ge 25 ]"
grep -E "Summary|Failed|failed" $OUT/colcon.log | head -5

fi
if [ "${PART:-sec}" = sec ]; then
# ---------------------------------------------------------------- security
S=$W/sec && rm -rf $S && mkdir -p $S && cd $S
POL=$S/policy.xml
mkdir -p $S/common
cat >$S/common/node.xml <<'X'
<?xml version="1.0" encoding="UTF-8"?>
<profile xmlns:xi="http://www.w3.org/2001/XInclude">
  <topics publish="ALLOW" subscribe="ALLOW">
    <topic>rosout</topic>
    <topic>parameter_events</topic>
  </topics>
  <services reply="ALLOW">
    <service>~/describe_parameters</service>
    <service>~/get_parameters</service>
  </services>
</profile>
X
cat >$POL <<'X'
<?xml version="1.0" encoding="UTF-8"?>
<policy version="0.2.0" xmlns:xi="http://www.w3.org/2001/XInclude">
  <enclaves>
    <enclave path="/talker_listener/talker">
      <profiles>
        <profile ns="/" node="talker">
          <xi:include href="common/node.xml" xpointer="xpointer(/profile/*)"/>
          <topics publish="ALLOW">
            <topic>chatter</topic>
            <topic>/abs/zeta</topic>
            <topic>chatter</topic>
          </topics>
          <topics subscribe="DENY">
            <topic>secret</topic>
          </topics>
          <actions call="ALLOW" execute="DENY">
            <action>fibonacci</action>
          </actions>
        </profile>
        <profile ns="/ns" node="helper">
          <services request="ALLOW" reply="DENY">
            <service>add_two_ints</service>
            <service>~priv</service>
          </services>
        </profile>
      </profiles>
    </enclave>
    <enclave path="/talker_listener/listener">
      <profiles>
        <profile ns="/" node="listener">
          <topics subscribe="ALLOW">
            <topic>chatter</topic>
          </topics>
        </profile>
      </profiles>
    </enclave>
  </enclaves>
</policy>
X

for t in py rs; do
  if [ $t = py ]; then cmd=ros2; else cmd=$ROST2; fi
  $cmd security create_keystore ks_$t >$OUT/sec_ks.$t 2>&1; echo "rc=$?" >>$OUT/sec_ks.$t
  for e in /talker_listener/talker /talker_listener/listener /; do
    $cmd security create_enclave ks_$t $e >>$OUT/sec_ks.$t 2>&1; echo "rc=$?" >>$OUT/sec_ks.$t
  done
  $cmd security create_key ks_$t /deprecated/key >>$OUT/sec_ks.$t 2>/dev/null; echo "rc=$?" >>$OUT/sec_ks.$t
  $cmd security create_permission ks_$t /talker_listener/talker $POL >>$OUT/sec_ks.$t 2>&1; echo "rc=$?" >>$OUT/sec_ks.$t
  $cmd security generate_artifacts -k art_$t -e /a/b /c -p $POL >>$OUT/sec_ks.$t 2>&1; echo "rc=$?" >>$OUT/sec_ks.$t
  (cd ks_$t && find . -printf '%p %y %l\n' | sort) >$OUT/sec_tree.$t
  (cd art_$t && find . -printf '%p %y %l\n' | sort) >$OUT/sec_arttree.$t
done
sed -i 's/art_py/art_X/' $OUT/sec_ks.py; sed -i 's/art_rs/art_X/' $OUT/sec_ks.rs
ok sec_verb_output_and_codes "cmp -s $OUT/sec_ks.py $OUT/sec_ks.rs || { diff $OUT/sec_ks.py $OUT/sec_ks.rs | head; false; }"
ok sec_keystore_layout "cmp -s $OUT/sec_tree.py $OUT/sec_tree.rs || { diff $OUT/sec_tree.py $OUT/sec_tree.rs | head; false; }"
ok sec_artifacts_layout "cmp -s $OUT/sec_arttree.py $OUT/sec_arttree.rs || { diff $OUT/sec_arttree.py $OUT/sec_arttree.rs | head; false; }"
ok sec_governance_xml_identical "cmp -s ks_py/enclaves/governance.xml ks_rs/enclaves/governance.xml"

# permissions.xml: identical apart from the per-certificate validity dates
nodates() { sed -E 's#(<not_(before|after)>)[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9]{2}:[0-9]{2}:[0-9]{2}#\1DATE#' "$1"; }
for f in $(cd ks_py && find . -name permissions.xml | sort) $(cd art_py && find . -name permissions.xml | sed 's#^#ART#' | sort); do
  case $f in ART*) a=art_py/${f#ART}; b=art_rs/${f#ART};; *) a=ks_py/$f; b=ks_rs/$f;; esac
  ok "sec_permissions_${f//\//_}" "diff <(nodates $a) <(nodates $b) >/dev/null && [ \$(grep -c '>DATE+00:00<' <(nodates $b)) -ge 2 ]"
done
# validity in permissions.xml must be the enclave certificate's
d=ks_rs/enclaves/talker_listener/talker
nb=$(openssl x509 -in $d/cert.pem -noout -startdate | cut -d= -f2)
ok sec_permissions_validity_matches_cert "[ \"\$(date -u -d \"$nb\" +%Y-%m-%dT%H:%M:%S+00:00)\" = \"\$(grep -o '<not_before>[^<]*' $d/permissions.xml | head -1 | cut -d'>' -f2)\" ]"

# every .p7s verifies against the keystore CA and carries the unsigned XML
for ks in ks_rs art_rs ks_py; do
  for p7 in $(find $ks -name '*.p7s' -type f); do
    ok "sec_smime_verify_${p7//\//_}" "openssl smime -verify -text -in $p7 -CAfile $ks/public/permissions_ca.cert.pem -out $S/content.txt 2>/dev/null && diff <(tr -d '\\r' <$S/content.txt) ${p7%.p7s}.xml >/dev/null"
  done
done
# S/MIME structure: MIME headers + PKCS7 ASN.1 shape (values stripped)
mime() { tr -d '\r' <"$1" | sed -E 's/[0-9]{19}/B/; /^[A-Za-z0-9+\/=]{4,}$/d'; }
asn() { openssl asn1parse -i -in "$1" 2>/dev/null | sed -E 's/^ *[0-9]+:d=([0-9]+) +hl= *[0-9]+ l= *[0-9]+ (prim|cons): */\1 /; s/^([0-9]+ )(INTEGER|UTCTIME|GENERALIZEDTIME) *:.*/\1\2/; s/ +$//'; }
p7asn() { openssl smime -pk7out -in "$1" 2>/dev/null | openssl asn1parse -i 2>/dev/null | sed -E 's/^ *[0-9]+:d=([0-9]+) +hl= *[0-9]+ l= *[0-9]+ (prim|cons): */\1 /; s/^([0-9]+ )(INTEGER|UTCTIME) *:.*/\1\2/; s/\[HEX DUMP\].*//; s/ +$//'; }
ok sec_smime_mime_structure "diff <(mime ks_py/enclaves/governance.p7s) <(mime ks_rs/enclaves/governance.p7s) >/dev/null"
ok sec_smime_pkcs7_structure "diff <(p7asn ks_py/enclaves/governance.p7s) <(p7asn ks_rs/enclaves/governance.p7s)"
ok sec_smime_pkcs7_structure_perm "diff <(p7asn ks_py/enclaves/talker_listener/talker/permissions.p7s) <(p7asn ks_rs/enclaves/talker_listener/talker/permissions.p7s)"
# certificates: same fields/extensions (keys, serials, signatures, dates differ)
xtext() { openssl x509 -in "$1" -noout -text | sed -E '/^ +([0-9a-f]{2}:)+[0-9a-f]{0,2}$/d; s/(Not (Before|After) *:).*/\1/'; }
for c in public/ca.cert.pem enclaves/talker_listener/talker/cert.pem enclaves/cert.pem; do
  ok "sec_cert_text_${c//\//_}" "diff <(xtext ks_py/$c) <(xtext ks_rs/$c)"
  ok "sec_cert_asn1_${c//\//_}" "diff <(asn ks_py/$c) <(asn ks_rs/$c)"
  ok "sec_cert_chain_${c//\//_}" "openssl verify -CAfile ks_rs/public/identity_ca.cert.pem ks_rs/$c >/dev/null"
done
certdate() { date -d "$(openssl x509 -in $1/public/ca.cert.pem -noout -$2 | cut -d= -f2)" +%s; }
certspan() { echo $(( $(certdate $1 enddate) - $(certdate $1 startdate) )); }
# valid from now on (no backdating) for as long as sros2's
ok sec_cert_validity_10y "[ \$(certspan ks_rs) = \$(certspan ks_py) ] && [ \$(( \$(certdate ks_rs startdate) - \$(certdate ks_py startdate) )) -ge 0 ]"
ok sec_key_pkcs8_ec "head -1 ks_rs/private/ca.key.pem | grep -q 'BEGIN PRIVATE KEY' && openssl pkey -in ks_rs/private/ca.key.pem -noout -text 2>/dev/null | grep -q 'ASN1 OID: prime256v1'"
ok sec_key_matches_cert "[ \"\$(openssl pkey -in ks_rs/enclaves/talker_listener/talker/key.pem -pubout)\" = \"\$(openssl x509 -in ks_rs/enclaves/talker_listener/talker/cert.pem -noout -pubkey)\" ]"

# rost2 can extend a Python keystore and vice versa
$ROST2 security create_enclave ks_py /mixed/by_rost2 >/dev/null 2>&1
ros2 security create_enclave ks_rs /mixed/by_python >/dev/null 2>&1
ok sec_rost2_on_python_keystore "openssl verify -CAfile ks_py/public/ca.cert.pem ks_py/enclaves/mixed/by_rost2/cert.pem >/dev/null && openssl smime -verify -in ks_py/enclaves/mixed/by_rost2/permissions.p7s -CAfile ks_py/public/ca.cert.pem -out /dev/null 2>/dev/null"
ok sec_python_on_rost2_keystore "openssl verify -CAfile ks_rs/public/ca.cert.pem ks_rs/enclaves/mixed/by_python/cert.pem >/dev/null"

# list / error / help paths (stdout + exit code)
check sec_list_py security list_enclaves $S/ks_py
check sec_list_rs security list_enclaves $S/ks_rs
check sec_list_keys security list_keys $S/ks_rs
check sec_list_art security list_enclaves $S/art_rs
check sec_list_invalid security list_enclaves $S/nope
check sec_help security
check sec_help_h security -h
for v in create_enclave create_key create_keystore create_permission generate_artifacts generate_policy list_enclaves list_keys; do
  check sec_help_$v security $v -h
done
check pkg_create_help pkg create --help
check sec_ks_exists security create_keystore $S/ks_rs
check sec_enclave_bad_name security create_enclave $S/ks_rs /bad-name
check sec_enclave_bad_name2 security create_enclave $S/ks_rs relative/name
check sec_enclave_bad_name3 security create_enclave $S/ks_rs /a//b
check sec_enclave_bad_name4 security create_enclave $S/ks_rs /a/9b
check sec_enclave_no_ks security create_enclave $S/nope /x
check sec_perm_missing_enclave security create_permission $S/ks_rs /not/in/policy $POL
check sec_perm_missing_file security create_permission $S/ks_rs /talker_listener/talker $S/missing.xml
FILTER= check sec_artifacts_no_ks security generate_artifacts
cp -r ks_rs ks_env && ROS_SECURITY_KEYSTORE=$S/ks_env check sec_artifacts_env security generate_artifacts -e /from/env

# a secured Python talker/listener using the rost2 keystore must communicate
# (fresh enclaves: they get sros2's default allow-all permissions)
$ROST2 security create_enclave $S/ks_rs /secure/talker >/dev/null 2>&1
$ROST2 security create_enclave $S/ks_rs /secure/listener >/dev/null 2>&1
export ROS_SECURITY_KEYSTORE=$S/ks_rs ROS_SECURITY_ENABLE=true ROS_SECURITY_STRATEGY=Enforce
ros2 run demo_nodes_py listener --ros-args --enclave /secure/listener >$OUT/sec_listener.log 2>&1 &
lpid=$!
# a listener with an identity from another CA (the Python keystore) must not authenticate
ROS_SECURITY_KEYSTORE=$S/ks_py ros2 run demo_nodes_py listener --ros-args --enclave /talker_listener/listener >$OUT/sec_foreign.log 2>&1 &
fpid=$!
ros2 run demo_nodes_py talker --ros-args --enclave /secure/talker >$OUT/sec_talker.log 2>&1 &
tpid=$!
for _ in $(seq 1 40); do grep -q "I heard" $OUT/sec_listener.log && break; sleep 0.5; done
sleep 3
kill $lpid $tpid $fpid 2>/dev/null; wait $lpid $tpid $fpid 2>/dev/null
ok sec_enforced_talker_listener_rost2_keystore "grep -q 'I heard' $OUT/sec_listener.log"
ok sec_enforce_rejects_foreign_ca "grep -q 'Found security directory' $OUT/sec_foreign.log && ! grep -q 'I heard' $OUT/sec_foreign.log"
# ...and an enclave that is not in the keystore is refused outright
timeout 5 ros2 run demo_nodes_py listener --ros-args --enclave /not/an/enclave >$OUT/sec_bad.log 2>&1
ok sec_enforce_rejects_unknown_enclave "! grep -q 'I heard' $OUT/sec_bad.log && grep -qi 'security' $OUT/sec_bad.log"
unset ROS_SECURITY_KEYSTORE ROS_SECURITY_ENABLE ROS_SECURITY_STRATEGY

# generate_policy from a live graph: fresh file and merge into an existing one
start_demo_graph
# Under load Python's graph can still be empty here ("No nodes detected in the
# ROS graph"): wait until both tools see the demo nodes.
for _ in $(seq 1 20); do
  ros2 node list 2>/dev/null | grep -q '^/talker$' && $ROST2 node list 2>/dev/null | grep -q '^/talker$' && break
  sleep 0.5
done
ros2 security generate_policy $S/gen_py.xml >$OUT/gen_py.out 2>&1; c1=$?
$ROST2 security generate_policy $S/gen_rs.xml >$OUT/gen_rs.out 2>&1; c2=$?
ok sec_generate_policy "[ $c1 = 0 ] && [ $c2 = 0 ] && diff $S/gen_py.xml $S/gen_rs.xml"
if ! { [ $c1 = 0 ] && [ $c2 = 0 ] && cmp -s $S/gen_py.xml $S/gen_rs.xml; }; then
  echo "     exit ros2=$c1 rost2=$c2"; sed 's/^/     ros2: /' $OUT/gen_py.out | head -5; sed 's/^/     rost2: /' $OUT/gen_rs.out | head -5
fi
cp $POL $S/merge_py.xml; cp $POL $S/merge_rs.xml
ros2 security generate_policy $S/merge_py.xml >/dev/null 2>&1; c1=$?
$ROST2 security generate_policy $S/merge_rs.xml >/dev/null 2>&1; c2=$?
ok sec_generate_policy_merge "[ $c1 = $c2 ] && diff $S/merge_py.xml $S/merge_rs.xml"
# the generated policy feeds generate_artifacts identically
ros2 security generate_artifacts -k $S/gpa_py -p $S/gen_py.xml >/dev/null 2>&1
$ROST2 security generate_artifacts -k $S/gpa_rs -p $S/gen_py.xml >/dev/null 2>&1
ok sec_generated_policy_artifacts "diff <(cd $S/gpa_py && find . | sort) <(cd $S/gpa_rs && find . | sort) && for f in \$(cd $S/gpa_py && find . -name permissions.xml); do diff <(nodates $S/gpa_py/\$f) <(nodates $S/gpa_rs/\$f) || exit 1; done"

fi

summary
