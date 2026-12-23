# rost2 shim of PyYAML backed by rost2's YAML 1.1 loader / PyYAML-compatible emitter.
import _rost2

__version__ = '6.0.1'


class YAMLError(Exception):
    pass


class MarkedYAMLError(YAMLError):
    pass


class ScannerError(MarkedYAMLError):
    pass


class ParserError(MarkedYAMLError):
    pass


class ConstructorError(MarkedYAMLError):
    pass


class RepresenterError(YAMLError):
    pass


class BaseLoader:
    pass


class SafeLoader(BaseLoader):
    pass


class FullLoader(SafeLoader):
    pass


class Loader(FullLoader):
    pass


UnsafeLoader = Loader
CLoader = Loader
CSafeLoader = SafeLoader
CFullLoader = FullLoader


class BaseDumper:
    pass


class SafeDumper(BaseDumper):
    pass


class Dumper(SafeDumper):
    pass


CDumper = Dumper
CSafeDumper = SafeDumper


def _text(stream):
    if hasattr(stream, 'read'):
        data = stream.read()
    else:
        data = stream
    if isinstance(data, bytes):
        data = data.decode('utf-8')
    return data


def safe_load(stream):
    return _rost2.yaml_load(_text(stream))


def load(stream, Loader=None):
    return safe_load(stream)


full_load = safe_load
unsafe_load = safe_load


def safe_load_all(stream):
    text = _text(stream)
    docs = []
    cur = []
    for line in text.splitlines(True):
        if line.startswith('---') and (len(line) == 3 or line[3] in ' \r\n'):
            if cur:
                docs.append(''.join(cur))
            cur = [line[3:].lstrip(' ')] if line[3:].strip() else []
        else:
            cur.append(line)
    if cur:
        docs.append(''.join(cur))
    for d in docs:
        yield _rost2.yaml_load(d)


def load_all(stream, Loader=None):
    return safe_load_all(stream)


def _to_plain(data, safe):
    if isinstance(data, tuple) and safe:
        return [_to_plain(x, safe) for x in data]
    if isinstance(data, (list, tuple)):
        out = [_to_plain(x, safe) for x in data]
        return tuple(out) if isinstance(data, tuple) else out
    if isinstance(data, dict):
        return {k: _to_plain(v, safe) for k, v in data.items()}
    return data


def dump(data, stream=None, Dumper=None, default_flow_style=False, sort_keys=True,
         allow_unicode=False, width=None, indent=None, default_style=None, canonical=None,
         line_break=None, encoding=None, explicit_start=None, explicit_end=None, version=None,
         tags=None):
    safe = Dumper is not None and issubclass(Dumper, SafeDumper) and Dumper is not globals()['Dumper']
    text = _rost2.yaml_dump_full(_to_plain(data, safe), bool(default_flow_style), sort_keys,
                                 bool(allow_unicode), width if width is not None else 80, safe)
    if explicit_start:
        text = '---\n' + text if not text.startswith('---') else text
    if stream is None:
        if encoding is not None:
            return text.encode(encoding)
        return text
    stream.write(text)


def safe_dump(data, stream=None, **kwds):
    kwds['Dumper'] = SafeDumper
    return dump(data, stream, **kwds)


def dump_all(documents, stream=None, **kwds):
    out = ''.join(('---\n' if i else '') + dump(d, **kwds) for i, d in enumerate(documents))
    if stream is None:
        return out
    stream.write(out)


def safe_dump_all(documents, stream=None, **kwds):
    kwds['Dumper'] = SafeDumper
    return dump_all(documents, stream, **kwds)


def add_constructor(*args, **kwargs):
    pass


def add_representer(*args, **kwargs):
    pass


def add_implicit_resolver(*args, **kwargs):
    pass
