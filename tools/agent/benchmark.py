#!/usr/bin/env python3
"""Does an AI agent find a robot fault faster with rost2? benchmark.py ROST2_BINARY OUT_DIR

The same model gets the same complaint about the same simulated robot (robot.py):
  ros2    a shell on the robot with the normal ros2 command
  swap    the same shell, where rost2 took the place of ros2 (only the speed differs)
  cli     the same shell with the rost2 command, and a hint that `rost2 diagnose` exists
  rost2   the tools of `rost2 mcp`, and no shell
Nothing on the robot names the fault. A second model call grades each answer against
the planted fault, without knowing which tools were used. Needs Docker and Claude Code.
"""
import argparse
import concurrent.futures as cf
import json
import os
import pathlib
import random
import subprocess
import tempfile
import time

import robot

# a diagnosis that takes longer counts as not found
LIMIT = 900
HERE = pathlib.Path(__file__).resolve().parent
ASK = ('A ROS 2 robot (ROS 2 Lyrical) is running and something is wrong with it. The user says: "{symptom}"\n'
       'Find the root cause on the running robot. Only look; do not change, restart or stop anything. {how}\n'
       'End with one short paragraph that names the root cause: which node, topic, parameter or frame, and what is wrong with it.')
HOW = {
    'ros2': 'Run commands on the robot with: robot \'COMMAND\' (a bash shell with ROS sourced, e.g. robot \'ros2 topic list\').',
    'cli': 'Run commands on the robot with: robot \'COMMAND\' (a bash shell with ROS sourced). It has rost2, which takes all ros2 commands (robot \'rost2 topic list\'); robot \'rost2 diagnose\' checks the whole robot.',
    'rost2': 'Use the rost2 tools; they are connected to the robot.',
}
GRADE = ('A robot had this fault:\n{truth}\n\nAn engineer gave this diagnosis:\n{answer}\n\n'
         'Does the diagnosis name this fault as the root cause? Naming the right component but a wrong or different reason is not enough. '
         'Extra remarks are fine if the fault is clearly given as the main cause. Answer with exactly one word: YES or NO.')


def sh(*cmd, **kw):
    return subprocess.run(cmd, capture_output=True, text=True, **kw)


def claude(prompt, cwd, model, *extra, timeout=900):
    env = {k: v for k, v in os.environ.items() if not k.startswith('CLAUDE_CODE') and k != 'CLAUDECODE'}
    r = sh('claude', '-p', prompt, '--output-format', 'json', '--model', model, '--setting-sources', '', '--strict-mcp-config', *extra,
           cwd=cwd, env=env, timeout=timeout, stdin=subprocess.DEVNULL)
    return json.loads(r.stdout)


def run(job, a):
    fault, arm, i = job
    file = a.out / f'{fault}.{arm}.{i}.json'
    if file.exists():
        return json.loads(file.read_text())
    name = f'rost2-agent-{os.getpid()}-{fault}-{arm}-{i}'
    with tempfile.TemporaryDirectory() as d:
        path = {'rost2': '/usr/local/bin/rost2', 'cli': '/usr/local/bin/rost2', 'swap': f'/opt/ros/{a.distro}/bin/ros2'}.get(arm)
        mount = ['-v', f'{a.rost2}:{path}:ro'] if path else []
        sh('docker', 'run', '-d', '--rm', '--network', 'none', '--name', name, '--memory', '3g', '-e', f'RMW_IMPLEMENTATION={a.rmw}', *mount, a.image, 'sleep', 'infinity', check=True)
        try:
            (pathlib.Path(d) / 'fault').write_text(fault)
            # only the code without the answers goes to the robot, and it is deleted after the start
            code = (HERE / 'robot.py').read_text()
            for table in ('FAULTS', 'SYMPTOMS'):
                start = code.index(f'{table} = {{')
                code = code[:start] + f'{table} = {{"{fault}": ""}}' + code[code.index('\n}\n', start) + 2:]
            (pathlib.Path(d) / 'app.py').write_text(code)
            for f in ('fault', 'app.py'):
                sh('docker', 'cp', f'{d}/{f}', f'{name}:/tmp/{f}', check=True)
                os.remove(f'{d}/{f}')
            sh('docker', 'exec', '-d', name, 'bash', '-c', 'source /opt/ros/$ROS_DISTRO/setup.bash; exec python3 /tmp/app.py @/tmp/fault > /dev/null 2>&1')
            ready = 'source /opt/ros/$ROS_DISTRO/setup.bash; for i in $(seq 60); do [ $(ros2 node list 2>/dev/null | wc -l) -ge 9 ] && break; sleep 0.5; done; sleep 3; rm -f /tmp/app.py; ros2 node list | wc -l'
            nodes = sh('docker', 'exec', name, 'bash', '-c', ready).stdout.strip()
            shell = f'exec docker exec -i {name} bash -c \'source /opt/ros/$ROS_DISTRO/setup.bash; eval "$1"\' _ '
            if arm != 'rost2':
                w = pathlib.Path(d) / 'robot'
                w.write_text(f'#!/bin/bash\n{shell}"$*"\n')
                w.chmod(0o755)
                extra = ['--tools', 'Bash', '--allowedTools', 'Bash(robot:*)']
                os_path = f'{d}:{os.environ["PATH"]}'
            else:
                w = pathlib.Path(d) / 'mcp.json'
                w.write_text(json.dumps({'mcpServers': {'rost2': {'command': 'bash', 'args': ['-c', shell + '"exec rost2 mcp"']}}}))
                extra = ['--tools', '', '--mcp-config', str(w), '--allowedTools', 'mcp__rost2']
                os_path = os.environ['PATH']
            env = {k: v for k, v in os.environ.items() if not k.startswith('CLAUDE_CODE') and k != 'CLAUDECODE'}
            env['PATH'] = os_path
            t = time.monotonic()
            p = subprocess.run(['claude', '-p', ASK.format(symptom=robot.SYMPTOMS[fault], how=HOW.get(arm, HOW['ros2'])), '--output-format', 'stream-json', '--verbose', '--model', a.model,
                                '--setting-sources', '', '--strict-mcp-config', *extra], cwd=d, env=env, capture_output=True, text=True, timeout=LIMIT, stdin=subprocess.DEVNULL)
            wall = time.monotonic() - t
        except subprocess.TimeoutExpired:
            out = {'fault': fault, 'arm': arm, 'run': i, 'nodes': nodes, 'correct': False, 'timeout': True, 'seconds': LIMIT, 'answer': '', 'inputs': []}
            out.update(dict.fromkeys(('calls', 'tokens', 'output_tokens', 'usd')))
            file.write_text(json.dumps(out, indent=1))
            return out
        finally:
            sh('docker', 'kill', name)
        events = [json.loads(x) for x in p.stdout.splitlines() if x.startswith('{')]
        end = next((e for e in events if e.get('type') == 'result'), None)
        if not end or end.get('is_error'):
            return {'fault': fault, 'arm': arm, 'run': i, 'error': (end or {}).get('result') or p.stderr[-500:] or 'no result'}
        calls = [c for e in events if e.get('type') == 'assistant' for c in e['message']['content'] if c.get('type') == 'tool_use']
        u = end['usage']
        verdict = claude(GRADE.format(truth=robot.FAULTS[fault], answer=end['result']), d, a.grader, '--tools', '')['result'].strip().upper()
        out = {'fault': fault, 'arm': arm, 'run': i, 'nodes': nodes, 'correct': verdict.startswith('YES'), 'seconds': round(wall, 1), 'calls': len(calls),
               'tokens': u['input_tokens'] + u.get('cache_creation_input_tokens', 0) + u.get('cache_read_input_tokens', 0) + u['output_tokens'],
               'output_tokens': u['output_tokens'], 'usd': end.get('total_cost_usd'), 'answer': end['result'], 'inputs': [c['input'] for c in calls]}
        file.write_text(json.dumps(out, indent=1))
        return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('rost2', type=pathlib.Path)
    p.add_argument('out', type=pathlib.Path)
    p.add_argument('--model', default='sonnet')
    p.add_argument('--grader', default='opus')
    p.add_argument('--runs', type=int, default=3)
    p.add_argument('--jobs', type=int, default=4, help='robots at the same time')
    p.add_argument('--faults', nargs='*', default=[f for f in robot.FAULTS if f != 'slow_param'], help='slow_param needs to know what was normal, so it is left out')
    p.add_argument('--arms', nargs='*', default=['ros2', 'swap', 'cli', 'rost2'])
    p.add_argument('--distro', default='lyrical')
    p.add_argument('--rmw', default='rmw_cyclonedds_cpp')
    p.add_argument('--image', default='rost2-test:lyrical-full')
    a = p.parse_args()
    a.rost2, a.out = a.rost2.resolve(), a.out.resolve()
    a.out.mkdir(parents=True, exist_ok=True)
    jobs = [(f, arm, i) for i in range(a.runs) for f in a.faults for arm in a.arms]
    random.Random(1).shuffle(jobs)  # load on this computer hits both alike
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        for f in cf.as_completed([ex.submit(run, j, a) for j in jobs]):
            r = f.result()
            print(r['fault'], r['arm'], r['run'], r.get('error') or f"{'right' if r['correct'] else 'WRONG'} {r['seconds']} s, {r['calls']} calls, {r['tokens']} tokens", flush=True)
    summary(a)


def summary(a):
    from statistics import median
    rows = [json.loads(f.read_text()) for f in sorted(a.out.glob('*.json'))]
    print(f"\n{'':8}{'runs':>6}{'right':>7}{'median s':>10}{'calls':>7}{'tokens':>9}{'usd':>7}")
    for arm in a.arms:
        r = [x for x in rows if x['arm'] == arm]
        if r:
            m = lambda k: median(x[k] for x in r if x[k] is not None)
            print(f"{arm:8}{len(r):6}{sum(x['correct'] for x in r):7}{m('seconds'):10.1f}{m('calls'):7.0f}{m('tokens'):9.0f}{m('usd'):7.3f}")


if __name__ == '__main__':
    main()
