# rost2: generated stand-ins for <pkg>.msg / <pkg>.srv / <pkg>.action modules
# (constants and default-constructible fields; enough for launch files) and
# launch_ros.utilities helpers.
import _rost2


class _Message:
    __slots__ = ()
    _fields_list = []

    def __init__(self, **kwargs):
        for f in self._fields_list:
            object.__setattr__(self, f, kwargs.get(f))

    def __repr__(self):
        return '{}({})'.format(type(self).__name__, ', '.join(
            '{}={!r}'.format(f, getattr(self, f, None)) for f in self._fields_list))


def _interface_module(pkg, kind):
    out = {}
    for name, info in _rost2.interface(pkg, kind).items():
        ns = dict(info['constants'])
        ns['_fields_list'] = list(info['fields'])
        ns['__slots__'] = tuple(info['fields'])
        ns['__module__'] = '{}.{}'.format(pkg, kind)
        cls = type(name, (_Message,), ns)
        if kind == 'srv':
            cls.Request = type(name + '_Request', (_Message,), {'_fields_list': list(info['fields']), '__slots__': tuple(info['fields'])})
            cls.Response = type(name + '_Response', (_Message,), {'_fields_list': [], '__slots__': ()})
        out[name] = cls
    return out


def is_root_namespace(ns):
    return ns == '/'


def is_namespace_absolute(ns):
    return ns.startswith('/')


def prefix_namespace(base_ns, ns):
    combined_ns = None
    if base_ns is not None or ns is not None:
        if ns is None:
            combined_ns = base_ns
        elif not base_ns or is_namespace_absolute(ns):
            combined_ns = ns
        else:
            if is_root_namespace(base_ns):
                base_ns = ''
            combined_ns = base_ns + '/' + ns
        if not is_root_namespace(combined_ns):
            combined_ns = combined_ns.rstrip('/')
    return combined_ns


def make_namespace_absolute(ns):
    if ns is None:
        return None
    if not is_namespace_absolute(ns):
        return '/' + ns
    return ns
