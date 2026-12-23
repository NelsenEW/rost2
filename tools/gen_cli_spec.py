#!/usr/bin/env python3
"""Dump the complete ros2cli argparse tree (every command and verb) for rost2.

Run inside a sourced ROS 2 install (the rost2-test image):

    python3 tools/gen_cli_spec.py --rust > crates/rost2/src/argparse/spec.rs
    python3 tools/gen_cli_spec.py --list          # "cmd verb ..." per parser path
    python3 tools/gen_cli_spec.py --json          # raw dump, for inspection

ros2cli builds its parsers on demand (only the selected command/verb gets its
arguments), so every path is built separately with the matching sys.argv and the
fully populated node is taken from each build. Help strings are expanded here
(`%(default)s`, `%(prog)s`, ArgumentDefaultsHelpFormatter suffixes) so the Rust
side only has to lay them out.
"""
import argparse
import json
import sys


class Captured(Exception):
    def __init__(self, parser):
        self.parser = parser


def build(path):
    """Run ros2cli's main() for argv=path and capture the root parser."""
    from ros2cli import cli
    sys.argv = ['ros2'] + list(path)
    orig = argparse.ArgumentParser.parse_args

    def capture(self, args=None, namespace=None):
        raise Captured(self)
    argparse.ArgumentParser.parse_args = capture
    try:
        cli.main(argv=list(path))
    except Captured as c:
        return c.parser
    finally:
        argparse.ArgumentParser.parse_args = orig
    raise RuntimeError('parse_args not reached for %r' % (path,))


def subparsers_action(parser):
    for a in parser._actions:
        if isinstance(a, argparse._SubParsersAction):
            return a
    return None


def node_at(root, path):
    p = root
    for name in path:
        p = subparsers_action(p).choices[name]
    return p


NARGS = {None: 'None', '?': 'Optional', '*': 'ZeroOrMore', '+': 'OneOrMore',
         argparse.REMAINDER: 'Remainder', argparse.PARSER: 'Parser', argparse.SUPPRESS: 'Suppress'}

KINDS = {
    argparse._StoreAction: 'Store', argparse._StoreConstAction: 'StoreConst',
    argparse._StoreTrueAction: 'StoreTrue', argparse._StoreFalseAction: 'StoreFalse',
    argparse._AppendAction: 'Append', argparse._AppendConstAction: 'AppendConst',
    argparse._CountAction: 'Count', argparse._HelpAction: 'Help',
    argparse._VersionAction: 'Version', argparse._SubParsersAction: 'SubParsers',
    argparse._ExtendAction: 'Extend',
}


def kind_of(action):
    for cls in type(action).__mro__:
        if cls in KINDS:
            return KINDS[cls], (None if type(action) in KINDS else type(action).__name__)
    return 'Store', type(action).__name__


def type_info(action):
    t = action.type
    if t is None:
        return None
    name = getattr(t, '__name__', repr(t))
    qual = '%s.%s' % (getattr(t, '__module__', '?'), getattr(t, '__qualname__', name))
    if getattr(t, '__closure__', None):
        qual += '[%s]' % ','.join(getattr(c.cell_contents, '__name__', '?') for c in t.__closure__)
    return {'name': name, 'qual': qual}


def dump_action(parser, action):
    fmt = parser._get_formatter()
    kind, custom = kind_of(action)
    help_ = action.help
    if help_ is argparse.SUPPRESS:
        help_kind, expanded = 'Suppress', None
    elif not help_:
        help_kind, expanded = 'None', None
    else:
        help_kind = 'Text'
        expanded = fmt._expand_help(action) if help_.strip() else ''
    metavar = action.metavar
    if isinstance(metavar, tuple):
        metavar = list(metavar)
    choices = None
    if action.choices is not None:
        cs = list(action.choices)
        if isinstance(action.choices, (set, frozenset)):
            # Python's own order is hash-randomized per process; use a stable one
            cs = sorted(cs, key=str)
        choices = {'str': [str(c) for c in cs], 'repr': [repr(c) for c in cs]}
    nargs = action.nargs
    small_int_default = None
    if isinstance(action.default, int) and not isinstance(action.default, bool) and -5 <= action.default <= 256:
        small_int_default = action.default
    d = {
        'kind': kind, 'custom': custom,
        'option_strings': list(action.option_strings),
        'dest': action.dest,
        'nargs': NARGS[nargs] if nargs in NARGS else int(nargs),
        'choices': choices,
        'required': bool(action.required),
        'help_kind': help_kind, 'help': expanded,
        'metavar': metavar,
        'type': type_info(action),
        'const_is_default': action.const is action.default,
        'default_none': action.default is None,
        'small_int_default': small_int_default,
    }
    if isinstance(action, argparse._SubParsersAction):
        d['sub_choices'] = list(action.choices.keys())
        d['sub_pseudo'] = [dump_action(parser, a) for a in action._choices_actions]
    return d


def dump_parser(parser, path):
    actions = parser._actions
    index = {id(a): i for i, a in enumerate(actions)}
    fc = parser.formatter_class
    formatter = fc.__name__ if fc.__module__ == 'argparse' or fc.__name__ == 'SplitLineFormatter' else \
        [c.__name__ for c in fc.__mro__ if c.__module__ == 'argparse'][0]

    def text(t):
        if t is None or t is argparse.SUPPRESS:
            return None
        t = t.value if type(t).__name__ == 'MutableString' else str(t)
        if '%(prog)' in t:
            t = t % dict(prog=parser.prog)
        return t
    return {
        'path': list(path),
        'prog': parser.prog,
        'usage': None if parser.usage is None else parser.usage % dict(prog=parser.prog),
        'description': text(parser.description),
        'epilog': text(parser.epilog),
        'formatter': formatter,
        'prefix_chars': parser.prefix_chars,
        'allow_abbrev': parser.allow_abbrev,
        'neg_num_opts': bool(parser._has_negative_number_optionals),
        'actions': [dump_action(parser, a) for a in actions],
        'groups': [{'title': g.title, 'description': text(g.description),
                    'actions': [index[id(a)] for a in g._group_actions]}
                   for g in parser._action_groups],
        'mutex': [{'required': bool(g.required), 'actions': [index[id(a)] for a in g._group_actions]}
                  for g in parser._mutually_exclusive_groups],
    }


def collect():
    out = []

    def walk(path):
        root = build(path)
        node = node_at(root, path)
        out.append(dump_parser(node, path))
        sp = subparsers_action(node)
        if sp is not None:
            for name in sp.choices:
                walk(path + [name])
    walk([])
    return out


def rs_str(s):
    if s is None:
        return 'None'
    return 'Some(%s)' % rs_lit(s)


def rs_lit(s):
    r = ['"']
    for ch in s:
        if ch == '\\':
            r.append('\\\\')
        elif ch == '"':
            r.append('\\"')
        elif ch == '\n':
            r.append('\\n')
        elif ch == '\t':
            r.append('\\t')
        elif ord(ch) < 0x20 or ord(ch) > 0x7e:
            r.append('\\u{%x}' % ord(ch))
        else:
            r.append(ch)
    r.append('"')
    return ''.join(r)


def rs_strs(xs):
    return '&[' + ', '.join(rs_lit(x) for x in xs) + ']'


def rs_nargs(n):
    return 'Nargs::Exactly(%d)' % n if isinstance(n, int) else 'Nargs::' + n


def rs_action(a, paths):
    if a['metavar'] is None:
        mv = 'Metavar::None'
    elif isinstance(a['metavar'], list):
        mv = 'Metavar::Tuple(%s)' % rs_strs(a['metavar'])
    else:
        mv = 'Metavar::Str(%s)' % rs_lit(a['metavar'])
    ch = 'None' if a['choices'] is None else 'Some(Choices { str: %s, repr: %s })' % (
        rs_strs(a['choices']['str']), rs_strs(a['choices']['repr']))
    if a['help_kind'] == 'Text':
        hp = 'Help::Text(%s)' % rs_lit(a['help'])
    else:
        hp = 'Help::' + a['help_kind']
    ty = 'None' if a['type'] is None else 'Some(TypeFn { name: %s, qual: %s })' % (
        rs_lit(a['type']['name']), rs_lit(a['type']['qual']))
    sub = '&[]'
    pseudo = '&[]'
    if 'sub_choices' in a:
        sub = '&[' + ', '.join('(%s, %d)' % (rs_lit(n), paths.get(n, 0xffff)) for n in a['sub_choices']) + ']'
        pseudo = '&[' + ', '.join(rs_action(p, {}) for p in a['sub_pseudo']) + ']'
    sid = 'None' if a['small_int_default'] is None else 'Some(%d)' % a['small_int_default']
    return ('A { kind: Kind::%s, custom: %s, opts: %s, dest: %s, nargs: %s, choices: %s, required: %s, '
            'help: %s, metavar: %s, ty: %s, const_is_default: %s, default_none: %s, small_int_default: %s, sub: %s, pseudo: %s }') % (
        a['kind'], rs_str(a['custom']), rs_strs(a['option_strings']), rs_lit(a['dest']), rs_nargs(a['nargs']),
        ch, str(a['required']).lower(), hp, mv, ty, str(a['const_is_default']).lower(), str(a['default_none']).lower(), sid, sub, pseudo)


def emit_rust(parsers):
    idx = {' '.join(p['path']): i for i, p in enumerate(parsers)}
    print('// @generated by tools/gen_cli_spec.py from the installed Python ros2cli. Do not edit.')
    print('// Regenerate: python3 tools/gen_cli_spec.py --rust > crates/rost2/src/argparse/spec.rs')
    print('use super::types::*;')
    print()
    print('pub static PARSERS: &[P] = &[')
    for p in parsers:
        key = ' '.join(p['path'])
        children = {}
        for a in p['actions']:
            for n in a.get('sub_choices', []):
                children[n] = idx[(key + ' ' + n).strip()]
        actions = ',\n        '.join(rs_action(a, children) for a in p['actions'])
        groups = ', '.join('G { title: %s, description: %s, actions: &%s }' % (
            rs_str(g['title']), rs_str(g['description']), g['actions']) for g in p['groups'])
        mutex = ', '.join('M { required: %s, actions: &%s }' % (str(m['required']).lower(), m['actions'])
                          for m in p['mutex'])
        print('    P {')
        print('        path: %s,' % rs_lit(key))
        print('        prog: %s,' % rs_lit(p['prog']))
        print('        usage: %s,' % rs_str(p['usage']))
        print('        description: %s,' % rs_str(p['description']))
        print('        epilog: %s,' % rs_str(p['epilog']))
        print('        formatter: Formatter::%s,' % p['formatter'])
        print('        prefix_chars: %s,' % rs_lit(p['prefix_chars']))
        print('        allow_abbrev: %s,' % str(p['allow_abbrev']).lower())
        print('        neg_num_opts: %s,' % str(p['neg_num_opts']).lower())
        print('        actions: &[\n        %s],' % actions)
        print('        groups: &[%s],' % groups)
        print('        mutex: &[%s],' % mutex)
        print('    },')
    print('];')


def bag_record_storage_parsers():
    """`ros2 bag record` pre-parses `-s/--storage` with its own parser (prog
    'ros2', no -h) and adds storage-plugin specific options; dump that parser
    as '@bag storage' and one 'bag record@<id>' variant per writer plugin."""
    try:
        import rosbag2_py
    except ImportError:
        return []
    writers = sorted(set(rosbag2_py.get_registered_writers()))
    default = rosbag2_py.get_default_storage_id()
    if default not in writers:
        default = writers[0] if writers else None
    sp = argparse.ArgumentParser(prog='ros2', add_help=False)
    sp.add_argument(
        '-s', '--storage', default=default, choices=set(writers),
        help='Storage implementation of bag. '
             'By default attempts to detect automatically - use this argument to override.')
    out = [dump_parser(sp, ['@bag', 'storage'])]
    for w in writers:
        if w == default:
            continue
        path = ['bag', 'record']
        root = build(path + ['-s', w])
        d = dump_parser(node_at(root, path), path)
        d['path'] = ['bag', 'record@' + w]
        out.append(d)
    return out


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else '--json'
    parsers = collect()
    if mode == '--rust':
        parsers += bag_record_storage_parsers()
    sys.argv = ['gen_cli_spec']
    if mode == '--rust':
        emit_rust(parsers)
    elif mode == '--list':
        for p in parsers:
            print(' '.join(p['path']))
    else:
        json.dump(parsers, sys.stdout, indent=1)


if __name__ == '__main__':
    main()
