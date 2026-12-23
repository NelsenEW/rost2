#!/usr/bin/env python3
"""Generate golden fixtures from the real rclpy/rosidl_runtime_py.

Run inside a ROS 2 environment (the rost2-test image). For each message
type, builds messages filled with edge-case values, serializes them with
rclpy and records the exact strings ros2cli would print. rost2 must reproduce
them byte for byte.
"""
import json
import math
import random
import sys

from rclpy.serialization import serialize_message
from rosidl_runtime_py import message_to_csv, message_to_yaml
from rosidl_runtime_py.utilities import get_message
from rosidl_parser import definition as d

TRICKY_STRINGS = [
    '', 'hello', 'Hello World: 3', 'true', 'False', 'null', '~', 'yes', 'no', 'on',
    '123', '-4.5', '1e3', '0x1F', '.inf', '- dash', '#hash', 'a #b', 'trail ', ' lead',
    "it's", 'say "hi"', 'multi\nline', 'tab\there', 'héllo wörld', '日本語', '!bang',
    '&anchor', '*star', '%pct', '@at', '`tick', '[x]', '{y}', 'a, b', ': colon', '?q',
    '|pipe', '>gt', 'x' * 140, '2026-12-04', '12:30', '0o17', '+5', '.5', '1_000',
    'NaN', 'Null', 'NULL', 'TRUE', 'y', 'n', '=', '<<', 'back\\slash', '\x07bell',
]
TRICKY_FLOATS = [0.0, 1.0, -1.0, 0.1, 0.5, 2.5, 1e20, 1e16, 1e15, 1.5e-7, 1e-4,
                 123456789.123, -0.0, float('inf'), float('-inf'), float('nan'),
                 3.141592653589793, 1e300, 5e-324, 100.0, 1234567.0]


def rand_basic(t, rng):
    if t == 'boolean':
        return rng.choice([True, False])
    if t in ('octet',):
        return bytes([rng.randrange(256)])
    if t in ('char',):
        return chr(rng.randrange(32, 127))
    if t in ('float', 'double'):
        return rng.choice(TRICKY_FLOATS) if rng.random() < 0.7 else rng.uniform(-1e6, 1e6)
    ranges = {
        'int8': (-128, 127), 'uint8': (0, 255), 'int16': (-32768, 32767),
        'uint16': (0, 65535), 'int32': (-2**31, 2**31 - 1), 'uint32': (0, 2**32 - 1),
        'int64': (-2**63, 2**63 - 1), 'uint64': (0, 2**64 - 1),
    }
    lo, hi = ranges[t]
    return rng.choice([lo, hi, 0, 1, rng.randint(lo, hi)])


def rand_value(slot, rng, depth=0):
    if isinstance(slot, d.BasicType):
        v = rand_basic(slot.typename, rng)
        if slot.typename == 'float':
            import struct
            if not (isinstance(v, float) and (math.isinf(v) or math.isnan(v))):
                try:
                    v = struct.unpack('f', struct.pack('f', v))[0]
                except OverflowError:
                    v = 0.0
        return v
    if isinstance(slot, (d.UnboundedString, d.BoundedString, d.UnboundedWString, d.BoundedWString)):
        s = rng.choice(TRICKY_STRINGS)
        if hasattr(slot, 'maximum_size'):
            s = s[:slot.maximum_size]
        return s
    if isinstance(slot, d.NamespacedType):
        cls = get_message('/'.join(slot.namespaces + [slot.name]))
        return fill(cls(), rng, depth + 1)
    if isinstance(slot, d.AbstractNestedType):
        if isinstance(slot, d.Array):
            n = slot.size
        elif isinstance(slot, d.BoundedSequence):
            n = rng.randint(0, slot.maximum_size)
        else:
            n = rng.choice([0, 1, 3, 5, 130]) if depth < 2 else rng.choice([0, 2])
        vals = [rand_value(slot.value_type, rng, depth + 1) for _ in range(n)]
        if isinstance(slot.value_type, d.BasicType) and slot.value_type.typename == 'octet':
            return vals  # list of bytes objects
        return vals
    raise RuntimeError(f'unhandled slot {slot}')


def fill(msg, rng, depth=0):
    for name, slot in zip(msg.get_fields_and_field_types().keys(), msg.SLOT_TYPES):
        try:
            setattr(msg, name, rand_value(slot, rng, depth))
        except Exception as e:  # noqa
            print(f'skip {type(msg).__name__}.{name}: {e}', file=sys.stderr)
    return msg


def main():
    types = sys.argv[1:]
    rng = random.Random(1234)
    for t in types:
        cls = get_message(t)
        for i in range(12):
            msg = cls() if i == 0 else fill(cls(), rng)
            rec = {
                'type': t,
                'cdr': serialize_message(msg).hex(),
                'yaml': message_to_yaml(msg, truncate_length=128),
                'yaml_full': message_to_yaml(msg),
                'yaml_flow': message_to_yaml(msg, truncate_length=128, flow_style=True),
                'yaml_noarr_nostr': message_to_yaml(msg, truncate_length=128, no_arr=True, no_str=True),
                'csv': message_to_csv(msg, truncate_length=128),
                'repr': repr(msg),
            }
            print(json.dumps(rec, ensure_ascii=False))


if __name__ == '__main__':
    main()
