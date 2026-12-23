#!/usr/bin/env python3
"""Emit data-driven parity checks (bash) from the ros2cli parser dump.

    python3 tools/gen_cli_spec.py --json > /tmp/spec.json
    python3 tools/e2e/parity/cases.py /tmp/spec.json > /tmp/cases.sh; source /tmp/cases.sh

Every parser (command and verb) gets -h/--help checks; every option gets the
argparse error cases that apply to it (missing value, bad type, bad choice,
ignored explicit argument, mutually exclusive pairs, ambiguous abbreviations).
All emitted cases end in argparse errors or help, so they need no ROS graph.
"""
import json
import shlex
import sys

VALUE_FREE = {'StoreTrue', 'StoreFalse', 'StoreConst', 'Count', 'AppendConst', 'Help', 'Version'}
FREE_TYPES = {None, 'builtins.str', 'pathlib.Path'}


def q(args):
    return ' '.join(shlex.quote(a) for a in args)


def name_of(path, suffix):
    base = '_'.join(path) or 'root'
    return ('%s__%s' % (base, suffix)).replace('-', '_').replace('/', '_')


def sample_value(a):
    if a['choices']:
        return a['choices']['str'][0]
    t = (a['type'] or {}).get('qual')
    if t in FREE_TYPES:
        return 'x'
    return '1'


def main():
    spec = json.load(open(sys.argv[1]))
    out = []
    seen = set()

    def emit(kind, path, suffix, args):
        n = name_of(path, suffix)
        i = 2
        while n in seen:
            n = name_of(path, '%s%d' % (suffix, i))
            i += 1
        seen.add(n)
        out.append('%s %s %s' % (kind, n, q(args)))

    for p in spec:
        path = p['path']
        emit('check_err', path, 'h', path + ['-h'])
        emit('check_err', path, 'help', path + ['--help'])
        emit('check_err', path, 'bogus_opt', path + ['--zz-bogus'])
        flags = [a for a in p['actions'] if a['option_strings'] and a['kind'] != 'Help']
        first_flag = next((a for a in flags if a['nargs'] == 0 and a['kind'] in VALUE_FREE), None)
        if first_flag:
            long_ = [o for o in first_flag['option_strings'] if o.startswith('--')]
            if long_:
                emit('check_err', path, 'explicit_' + long_[0][2:], path + [long_[0] + '=1'])
        for a in flags:
            opt = a['option_strings'][0]
            tag = opt.lstrip('-')
            if a['kind'] in VALUE_FREE or a['nargs'] == 0:
                continue
            if a['nargs'] in ('None', 'OneOrMore') or isinstance(a['nargs'], int):
                emit('check_err', path, 'novalue_' + tag, path + [opt])
            t = (a['type'] or {}).get('qual')
            if t not in FREE_TYPES:
                if t and t.startswith('argparse.FileType'):
                    emit('check_err', path, 'badfile_' + tag, path + [opt, '/nonexistent/file'])
                elif t != 'ros2bag.api.check_path_exists':
                    emit('check_err', path, 'badtype_' + tag, path + [opt, 'zz'])
                    if t not in ('builtins.int', 'builtins.float'):
                        # -5 is a valid value for plain int/float (would run the verb)
                        emit('check_err', path, 'negtype_' + tag, path + [opt, '-5'])
            if a['choices'] and a['kind'] != 'SubParsers':
                emit('check_err', path, 'badchoice_' + tag, path + [opt, 'zz_bogus'])
        for g in p['mutex']:
            acts = [p['actions'][i] for i in g['actions']]
            if len(acts) >= 2:
                args = []
                for a in acts[:2]:
                    if a['option_strings']:
                        args.append(a['option_strings'][0])
                    if a['nargs'] != 0:
                        args.append(sample_value(a))
                emit('check_err', path, 'mutex_' + acts[0]['dest'], path + args)
        # ambiguous long-option abbreviations
        longs = sorted(o for a in flags for o in a['option_strings'] if o.startswith('--'))
        done = set()
        for o in longs:
            for k in range(3, len(o)):
                pre = o[:k]
                matches = [x for x in longs if x.startswith(pre)]
                if len(matches) > 1 and pre not in done and pre not in longs:
                    done.add(pre)
                    emit('check_err', path, 'ambiguous_' + pre[2:], path + [pre])
                    break
        # unknown sub-command
        sub = next((a for a in p['actions'] if a['kind'] == 'SubParsers'), None)
        if sub:
            if path and path[0] not in ('doctor', 'wtf'):
                # bare `ros2 <command>`: the command's main prints its help, exit 0
                emit('check_err', path, 'noverb', path)
            emit('check_err', path, 'badsub', path + ['zz_bogus'])
            emit('check_err', path, 'h_badsub', path + ['-h', 'zz_bogus'])
        # missing required positionals: the bare verb
        if any(a['required'] and not a['option_strings'] and a['kind'] != 'SubParsers' for a in p['actions']):
            emit('check_err', path, 'missing', path)
    print('\n'.join(out))


if __name__ == '__main__':
    main()
