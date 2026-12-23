#!/usr/bin/env bash
# Commands that are not built in: Python ros2cli extensions must work as they do in `ros2`,
# and `rost2-<command>` / `rost2-<command>-<verb>` programs on PATH become commands.
# Runs inside rost2-test:lyrical-full:
#   docker run --rm -e ROS_DOMAIN_ID=123 -v $PWD/target/release/rost2:/rost2:ro \
#     -v $PWD/tools:/tools:ro rost2-test:lyrical-full bash /tools/e2e/extend.sh
source "$(dirname "$0")/lib.sh"

# ---- a Python extension: `ros2 hello` and `ros2 topic wave` ------------------
P=/tmp/ext; mkdir -p $P/hello_ext-1.0.dist-info $P/bin
printf 'Metadata-Version: 2.1\nName: hello-ext\nVersion: 1.0\n' > $P/hello_ext-1.0.dist-info/METADATA
printf '[ros2cli.command]\nhello = hello_ext:Hello\n[ros2topic.verb]\nwave_twice = hello_ext:Wave\nlist2 = hello_ext:Wave\n' > $P/hello_ext-1.0.dist-info/entry_points.txt
cat > $P/hello_ext.py <<'X'
import sys
from ros2cli.command import CommandExtension
from ros2topic.verb import VerbExtension


class Hello(CommandExtension):
    """Say hello."""

    def add_arguments(self, parser, cli_name):
        parser.add_argument('name', nargs='*')
        parser.add_argument('--code', type=int, default=0)

    def main(self, *, parser, args):
        print('hello', args.name)
        return args.code


class Wave(VerbExtension):
    """Wave twice."""

    def add_arguments(self, parser, cli_name):
        parser.add_argument('--stdin', action='store_true')

    def main(self, *, args):
        print('wave', args.include_hidden_topics, sys.stdin.read() if args.stdin else '')
X
check no_plugin_command hello
check no_plugin_verb topic wave_twice
export PYTHONPATH=$P:$PYTHONPATH
# lib.sh's stub proves that nothing built in reaches the Python ros2, also with an extension installed
check builtin_command pkg prefix ros2cli
check builtin_verb topic list
check help_root -h
check help_command topic -h
check help_other_command node -h
check help_before_command -h topic
check help_before_verb topic -h list
ok stub_is_reached '$ROST2 hello 2>&1 | grep -q "delegated to Python ros2: hello"'
unset ROST2_PYTHON_ROS2
check command hello
check command_args hello "a b" "" c --code 3
check command_help hello -h
check command_bad_option hello --nope
check verb topic wave_twice
check verb_command_option topic --include-hidden-topics wave_twice
check verb_help topic wave_twice -h
check root_help_wins -h hello
check command_help_wins topic -h wave_twice
err() { "$@" 2>&1 >/dev/null; echo "rc=$?"; }
same() { local n=$1; shift; ok "$n" '[ "$(err ros2 '"$*"')" = "$(err $ROST2 '"$*"')" ]'; }
same error_lists_added_command nope
same error_lists_added_verb topic nope
same error_other_command node nope
ok stdin '[ "$(echo hi | ros2 topic wave_twice --stdin)" = "$(echo hi | $ROST2 topic wave_twice --stdin)" ]'

# ---- programs on PATH --------------------------------------------------------
prog() { cat > "$P/bin/$1"; chmod +x "$P/bin/$1"; }
export PATH=$P/bin:$PATH
prog rost2-hey <<'X'
#!/bin/sh
echo "hey $#:$1:$2"; exit 5
X
prog rost2-topic-count <<'X'
#!/bin/sh
"$ROST2" topic list | wc -l
X
printf 'echo no shebang "$@"\n' | prog rost2-plain
printf '#!/bin/sh\necho program\n' | prog rost2-hello
printf '#!/bin/sh\necho replaced\n' | tee >(prog rost2-topic) | prog rost2-topic-list
printf '#!/bin/sh\necho no\n' > $P/bin/rost2-notexec
printf '#!/bin/sh\ntrap "echo caught; exit 7" INT\necho ready\nwhile :; do sleep 0.1; done\n' | prog rost2-waits
sleep 0.5
ok path_command '[ "$($ROST2 hey "a b" --x; echo $?)" = "$(printf "hey 2:a b:--x\n5")" ]'
ok path_help_is_its_own '[ "$($ROST2 hey -h)" = "hey 1:-h:" ]'
ok path_root_help_wins '[ "$($ROST2 -h hey)" = "$($ROST2 -h)" ]'
ok path_command_help_wins '[ "$($ROST2 topic -h count)" = "$($ROST2 topic -h)" ]'
ok path_verb_calls_back '[ "$($ROST2 topic count)" = "$($ROST2 topic list | wc -l)" ]'
ok path_without_shebang '[ "$($ROST2 plain a b)" = "no shebang a b" ]'
ok path_before_python '[ "$($ROST2 hello)" = program ]'
ok builtin_command_not_replaced '$ROST2 topic -h | grep -q "Various topic related"'
ok builtin_verb_not_replaced '$ROST2 topic list | grep -qx /rosout || ! $ROST2 topic list | grep -q replaced'
ok not_executable_is_unknown '$ROST2 notexec 2>&1 | grep -q "invalid choice"'
ok no_path_tricks '$ROST2 ../../bin/ls 2>&1 | grep -q "invalid choice"'
ok help_lists_command '$ROST2 -h | grep -qE "^  hey +Added by rost2-hey$"'
ok help_lists_verb_there_only '$ROST2 topic -h | grep -qE "^  count +Added by rost2-topic-count$" && ! $ROST2 -h | grep -q topic-count'
ok ctrl_c 'exec 3< <(exec timeout --foreground -s INT 1 $ROST2 waits); [ "$(cat <&3)" = "$(printf "ready\ncaught")" ]'
ok without_ros '[ "$(env -i PATH=$P/bin:/usr/bin:/bin $ROST2 hey)" = "hey 0::" ]'
ln -sf $ROST2 $P/bin/ros2
ok works_as_ros2_link '[ "$($P/bin/ros2 topic wave_twice)" = "wave False " ]'
ok version '$ROST2 --version | grep -qE "^rost2 [0-9]+\.[0-9]+\.[0-9]+$"'
summary
