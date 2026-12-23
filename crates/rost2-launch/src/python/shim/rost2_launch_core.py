# rost2 launch shim: the Python API of `launch` / `launch_ros` for launch
# files, backed by rost2's native (Rust) launch implementation.
#
# Objects built here are plain descriptions; `_d()` serializes them into
# dicts that rost2 turns into its own launch model. Substitutions,
# conditions, actions, event handlers and events defined *in launch files*
# (subclasses) are kept as Python objects and called back when needed.

import os
import sys
import collections.abc
import _rost2

_PY = 'py'


# ---------------------------------------------------------------------------
# helpers

def _is_sub(x):
    return isinstance(x, Substitution)


def normalize_to_list_of_substitutions(subs):
    """Return a list of Substitutions given a variety of starting inputs."""
    def normalize(x):
        if isinstance(x, Substitution):
            return x
        if isinstance(x, str) or _is_path(x):
            return TextSubstitution(text=str(x))
        raise TypeError(
            "Failed to normalize given item of type '{}', when only "
            "'str' or 'launch.Substitution' were expected.".format(type(x)))
    if isinstance(subs, str) or _is_path(subs):
        return [TextSubstitution(text=str(subs))]
    if isinstance(subs, Substitution):
        return [subs]
    return [normalize(y) for y in subs]


def _is_path(x):
    try:
        import pathlib
        return isinstance(x, pathlib.PurePath)
    except Exception:
        return False


def _subs_d(x):
    if x is None:
        return None
    return [s._sd() for s in normalize_to_list_of_substitutions(x)]


def perform_substitutions(context, subs):
    return ''.join([context.perform_substitution(sub) for sub in subs])


def is_a(obj, entity_type):
    return isinstance(obj, entity_type)


def is_a_subclass(obj, entity_type):
    return isinstance(obj, entity_type)


def isclassinstance(obj):
    return hasattr(obj, '__class__')


def ensure_argument_type(argument, types, argument_name, caller=None):
    if not isinstance(types, (list, tuple)):
        types = [types]
    types = tuple(t for t in types if isinstance(t, type))
    if types and not isinstance(argument, types):
        error_msg_template = (
            "{}Expected '{}' to be one of {}, but got '{}' of type '{}'")
        raise TypeError(error_msg_template.format(
            '' if caller is None else "'{}': ".format(caller),
            argument_name, list(types), argument, type(argument)))


def normalize_to_list_of_entities(entities):
    flattened = []
    for entity in entities:
        if isinstance(entity, (list, tuple)):
            flattened.extend(entity)
        else:
            flattened.append(entity)
    return flattened


class _Logger:
    def __init__(self, name):
        self.name = name

    def debug(self, msg, *a):
        _rost2.log(self.name, 10, str(msg) % a if a else str(msg))

    def info(self, msg, *a):
        _rost2.log(self.name, 20, str(msg) % a if a else str(msg))

    def warning(self, msg, *a):
        _rost2.log(self.name, 30, str(msg) % a if a else str(msg))

    warn = warning

    def error(self, msg, *a):
        _rost2.log(self.name, 40, str(msg) % a if a else str(msg))

    def exception(self, msg, *a):
        self.error(msg, *a)

    def setLevel(self, level):
        pass


def get_logger(name=None):
    return _Logger(name or 'root')


# ---------------------------------------------------------------------------
# typed values (normalize_typed_substitution)

def _typed_d(value):
    if isinstance(value, Substitution):
        return {'t': 'subs', 'v': _subs_d(value)}
    if isinstance(value, (bool, int, float, str, bytes)):
        return {'t': 'lit', 'v': value}
    if isinstance(value, (list, tuple)):
        if value and all(isinstance(x, (str, Substitution)) for x in value) and \
                any(isinstance(x, Substitution) for x in value):
            return {'t': 'subs', 'v': _subs_d(list(value))}
        return {'t': 'list', 'v': [_typed_d(x) for x in value]}
    if value is None:
        return {'t': 'lit', 'v': None}
    raise TypeError("Input value is not an acceptable 'NormalizedValueType'. Got value='{}'".format(value))


def normalize_typed_substitution(value, data_type):
    return value


def perform_typed_substitution(context, value, data_type):
    return _rost2.perform_typed(_typed_d(value), _type_id(data_type))


def _type_id(t):
    if t is None:
        return None
    m = {str: 'str', bool: 'bool', int: 'int', float: 'float'}
    if t in m:
        return m[t]
    s = str(t)
    for k in ('str', 'bool', 'int', 'float'):
        if s == 'typing.List[{}]'.format(k):
            return 'list_of_' + k
    return None


# ---------------------------------------------------------------------------
# substitutions

class Substitution:
    _k = None

    def describe(self):
        return repr(self)

    def perform(self, context):
        if type(self)._k is None:
            raise NotImplementedError('perform() not implemented for Substitution base class.')
        return _rost2.perform(self._sd())

    def _sd(self):
        if type(self).__dict__.get('_k') is None and type(self)._k is None:
            return {'k': _PY, 'obj': self}
        d = self._fields()
        d['k'] = type(self)._k
        if type(self).__dict__.get('_k') is None:
            # a subclass of a known substitution overriding perform()
            if 'perform' in type(self).__dict__:
                return {'k': _PY, 'obj': self}
        return d

    def _fields(self):
        return {}

    def __add__(self, other):
        return [self] + (other if isinstance(other, list) else [other])

    def __radd__(self, other):
        return (other if isinstance(other, list) else [other]) + [self]


class TextSubstitution(Substitution):
    _k = 'Text'

    def __init__(self, *, text):
        if not isinstance(text, str):
            raise TypeError(
                "TextSubstitution expected Text object got '{}' instead.".format(type(text)))
        self.__text = text

    @property
    def text(self):
        return self.__text

    def describe(self):
        return "'{}'".format(self.text)

    def perform(self, context):
        return self.text

    def _fields(self):
        return {'text': self.__text}


def _default_d(default):
    if default is None:
        return None
    items = default if isinstance(default, collections.abc.Iterable) and not isinstance(default, str) else (default,)
    if isinstance(default, (str, Substitution)):
        items = (default,)
    norm = []
    for item in items:
        if isinstance(item, (str, Substitution)):
            norm.append(item)
        else:
            norm.append(str(item))
    return _subs_d(norm)


class LaunchConfiguration(Substitution):
    _k = 'LaunchConfiguration'

    def __init__(self, variable_name, *, default=None):
        self.__variable_name = normalize_to_list_of_substitutions(variable_name)
        self.__default = default

    @property
    def variable_name(self):
        return self.__variable_name

    def describe(self):
        return 'LaunchConfig({})'.format(' + '.join([s.describe() for s in self.variable_name]))

    def _fields(self):
        return {'name': _subs_d(self.__variable_name), 'default': _default_d(self.__default)}


class EnvironmentVariable(Substitution):
    _k = 'Env'

    def __init__(self, name, *, default_value=None):
        self.__name = normalize_to_list_of_substitutions(name)
        self.__default_value = None if default_value is None else normalize_to_list_of_substitutions(default_value)

    @property
    def name(self):
        return self.__name

    @property
    def default_value(self):
        return self.__default_value

    def _fields(self):
        return {'name': _subs_d(self.__name), 'default': _subs_d(self.__default_value)}


class PathJoinSubstitution(Substitution):
    _k = 'PathJoin'

    def __init__(self, substitutions):
        self._PathJoinSubstitution__substitutions = [
            normalize_to_list_of_substitutions(c) for c in substitutions]

    @property
    def substitutions(self):
        return self._PathJoinSubstitution__substitutions

    def __repr__(self):
        comps = [' + '.join([s.describe() for s in c]) for c in self.substitutions]
        return "PathJoinSubstitution('{}')".format(', '.join(comps))

    def __truediv__(self, additional_path):
        return PathJoinSubstitution(self.substitutions + [normalize_to_list_of_substitutions(additional_path)])

    def _fields(self):
        return {'parts': [[s._sd() for s in c] for c in self.substitutions]}


class StringJoinSubstitution(Substitution):
    _k = 'StringJoin'

    def __init__(self, substitutions, delimiter=''):
        self.__substitutions = [normalize_to_list_of_substitutions(c) for c in substitutions]
        self.__delimiter = normalize_to_list_of_substitutions(delimiter)

    @property
    def substitutions(self):
        return self.__substitutions

    @property
    def delimiter(self):
        return self.__delimiter

    def __repr__(self):
        return 'StringJoinSubstitution([{}], delimiter={})'.format(
            ', '.join([' + '.join([s.describe() for s in c]) for c in self.__substitutions]),
            ' + '.join([d.describe() for d in self.__delimiter]))

    def _fields(self):
        return {'parts': [_subs_d(c) for c in self.__substitutions], 'delimiter': _subs_d(self.__delimiter)}


class ForEachVar(Substitution):
    _k = 'LoopVar'

    def __init__(self, name, *, default_value=None):
        self._name = normalize_to_list_of_substitutions(name)
        self._default_value = None if default_value is None else normalize_to_list_of_substitutions(default_value)

    @property
    def name(self):
        return self._name

    @property
    def default_value(self):
        return self._default_value

    def describe(self):
        return '{}(name={}, default_value={})'.format(
            type(self).__name__, ' + '.join([s.describe() for s in self._name]),
            ' + '.join([s.describe() for s in self._default_value or []]))

    @classmethod
    def get_local_arg_name(cls, name):
        return 'ForEachVar__' + name

    def _fields(self):
        return {'name': _subs_d(self._name), 'default': _subs_d(self._default_value),
                'index': isinstance(self, ForLoopIndex)}


class ForLoopIndex(ForEachVar):
    _k = 'LoopVar'

    def __init__(self, name, **kwargs):
        super().__init__(name)


class PathSubstitution(PathJoinSubstitution):
    def __init__(self, path):
        super().__init__(normalize_to_list_of_substitutions(path))


class _SelfPath(PathJoinSubstitution):
    """Substitutions that are also PathSubstitution(path=self)."""

    def __init__(self):
        self._PathJoinSubstitution__substitutions = [[self]]

    def __truediv__(self, additional_path):
        return PathJoinSubstitution([[self], normalize_to_list_of_substitutions(additional_path)])

    def _fields(self):
        return {}


class ThisLaunchFileDir(_SelfPath):
    _k = 'ThisLaunchFileDir'

    def describe(self):
        return 'ThisLaunchFileDir()'


class LaunchLogDir(_SelfPath):
    _k = 'LaunchLogDir'

    def describe(self):
        return 'LaunchLogDir()'


class ThisLaunchFile(Substitution):
    _k = 'ThisLaunchFile'

    def describe(self):
        return 'ThisLaunchFile()'


class PythonExpression(Substitution):
    _k = 'PythonExpr'

    def __init__(self, expression, python_modules=['math']):
        self.__expression = normalize_to_list_of_substitutions(expression)
        self.__python_modules = normalize_to_list_of_substitutions(python_modules)

    @property
    def expression(self):
        return self.__expression

    @property
    def python_modules(self):
        return self.__python_modules

    def describe(self):
        return 'PythonExpr({}, [{}])'.format(
            ' + '.join([sub.describe() for sub in self.expression]),
            ', '.join([sub.describe() for sub in self.python_modules]))

    def _fields(self):
        return {'expr': _subs_d(self.__expression), 'modules': _subs_d(self.__python_modules)}


class Command(Substitution):
    _k = 'Command'

    def __init__(self, command, *, on_stderr='fail'):
        self.__command = normalize_to_list_of_substitutions(command)
        self.__on_stderr = normalize_to_list_of_substitutions(on_stderr)

    @property
    def command(self):
        return self.__command

    def describe(self):
        return 'Command({})'.format(' + '.join([sub.describe() for sub in self.command]))

    def _fields(self):
        return {'cmd': _subs_d(self.__command), 'on_stderr': _subs_d(self.__on_stderr)}


class FindExecutable(Substitution):
    _k = 'FindExec'

    def __init__(self, *, name):
        self.__name = normalize_to_list_of_substitutions(name)

    @property
    def name(self):
        return self.__name

    def _fields(self):
        return {'name': _subs_d(self.__name)}


class AnonName(Substitution):
    _k = 'Anon'

    def __init__(self, name):
        self.__name = normalize_to_list_of_substitutions(name)

    def _fields(self):
        return {'name': _subs_d(self.__name)}


def _eq_norm(x):
    if isinstance(x, Substitution) or (isinstance(x, (list, tuple)) and any(isinstance(i, Substitution) for i in x)):
        return x
    if x is None:
        return ''
    if isinstance(x, bool):
        return str(x).lower()
    return str(x)


class EqualsSubstitution(Substitution):
    _k = 'Equals'

    def __init__(self, left, right):
        self.__left = normalize_to_list_of_substitutions(_eq_norm(left))
        self.__right = normalize_to_list_of_substitutions(_eq_norm(right))

    @property
    def left(self):
        return self.__left

    @property
    def right(self):
        return self.__right

    def _fields(self):
        return {'left': _subs_d(self.__left), 'right': _subs_d(self.__right)}


class NotEqualsSubstitution(EqualsSubstitution):
    _k = 'NotEquals'


class IfElseSubstitution(Substitution):
    _k = 'IfElse'

    def __init__(self, condition, if_value='', else_value=''):
        if if_value == else_value == '':
            raise RuntimeError('One of if_value and else_value must be specified')
        self._condition = normalize_to_list_of_substitutions(condition)
        self._if_value = normalize_to_list_of_substitutions(if_value)
        self._else_value = normalize_to_list_of_substitutions(else_value)

    def _fields(self):
        return {'cond': _subs_d(self._condition), 'then': _subs_d(self._if_value), 'else': _subs_d(self._else_value)}


class NotSubstitution(Substitution):
    _k = 'Not'

    def __init__(self, value):
        self.__value = normalize_to_list_of_substitutions(value)

    def _fields(self):
        return {'value': _subs_d(self.__value)}


class AndSubstitution(Substitution):
    _k = 'And'

    def __init__(self, left, right):
        self.__left = normalize_to_list_of_substitutions(left)
        self.__right = normalize_to_list_of_substitutions(right)

    def _fields(self):
        return {'left': _subs_d(self.__left), 'right': _subs_d(self.__right)}


class OrSubstitution(AndSubstitution):
    _k = 'Or'


class AnySubstitution(Substitution):
    _k = 'Any'

    def __init__(self, *args, container=None):
        if container is None:
            container = []
        self.__args = [normalize_to_list_of_substitutions(a) for a in list(args) + list(container)]

    def _fields(self):
        return {'args': [[s._sd() for s in a] for a in self.__args]}


class AllSubstitution(AnySubstitution):
    _k = 'All'


class FileContent(Substitution):
    _k = 'FileContent'

    def __init__(self, path):
        self.__path = normalize_to_list_of_substitutions(path)

    def _fields(self):
        return {'path': _subs_d(self.__path)}


class LocalSubstitution(Substitution):
    _k = 'Local'

    def __init__(self, expression, description=None):
        self.__expression = expression
        self.__description = description

    def describe(self):
        return "LocalVar('{}')".format(self.__expression if self.__description is None else self.__description)

    def perform(self, context):
        return eval('context.locals.' + self.__expression)

    def _fields(self):
        return {'expr': self.__expression, 'desc': self.__description}


class SubstitutionFailure(RuntimeError):
    pass


# launch_ros.substitutions
class FindPackage(_SelfPath):
    _k = None

    def __init__(self, package):
        super().__init__()
        self.__package = normalize_to_list_of_substitutions(package)

    @property
    def package(self):
        return self.__package

    def describe(self):
        return '{}(pkg={})'.format(self.__class__.__name__, ' + '.join([s.describe() for s in self.package]))

    def _fields(self):
        return {'pkg': _subs_d(self.__package)}


class FindPackagePrefix(FindPackage):
    _k = 'FindPackagePrefix'

    def find(self, package_name):
        from ament_index_python.packages import get_package_prefix
        return get_package_prefix(package_name)


class FindPackageShare(FindPackage):
    _k = 'FindPackageShare'

    def find(self, package_name):
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory(package_name)


class ExecutableInPackage(FindPackagePrefix):
    _k = 'ExecInPkg'

    def __init__(self, executable, package):
        super().__init__(package)
        self.__executable = normalize_to_list_of_substitutions(executable)

    @property
    def executable(self):
        return self.__executable

    def _fields(self):
        return {'pkg': _subs_d(self.package), 'exec': _subs_d(self.__executable)}


class Parameter(Substitution):
    _k = 'Param'

    def __init__(self, name, *, default=None):
        self.__name = normalize_to_list_of_substitutions(name)
        self.__default = default

    def _fields(self):
        return {'name': _subs_d(self.__name), 'default': _default_d(self.__default)}


# ---------------------------------------------------------------------------
# conditions

class Condition:
    _k = None

    def __init__(self, *, predicate=None):
        self._predicate = predicate

    def describe(self):
        return self.__repr__()

    def evaluate(self, context):
        if type(self).__dict__.get('_k') is not None or (type(self)._k is not None and 'evaluate' not in type(self).__dict__):
            return _rost2.eval_condition(self._cd())
        if self._predicate is not None:
            return self._predicate(context)
        return False

    def _cd(self):
        if type(self).__dict__.get('_k') is None and (type(self)._k is None or '_predicate_func' in type(self).__dict__ or 'evaluate' in type(self).__dict__):
            return {'k': _PY, 'obj': self}
        d = self._fields()
        d['k'] = type(self)._k
        return d

    def _fields(self):
        return {}


class InvalidConditionExpressionError(ValueError):
    pass


class IfCondition(Condition):
    _k = 'If'

    def __init__(self, predicate_expression):
        self.__predicate_expression = normalize_to_list_of_substitutions(predicate_expression)
        super().__init__(predicate=None)

    def _fields(self):
        return {'expr': _subs_d(self.__predicate_expression)}


class UnlessCondition(IfCondition):
    _k = 'Unless'


class LaunchConfigurationEquals(Condition):
    _k = 'LcEquals'

    def __init__(self, launch_configuration_name, expected_value):
        import warnings
        warnings.warn(
            "The 'LaunchConfigurationEquals' and 'LaunchConfigurationNotEquals' Conditions are "
            " deprecated. Use the 'EqualsSubstitution' and 'NotEqualsSubstitution' substitutions "
            'instead! E.g.:\n'
            '  IfCondition(\n  '
            "\tEqualsSubstitution(LaunchConfiguration('some_launch_arg'), \"some_equality_check\")"
            '\n  )',
            UserWarning)
        self.__name = launch_configuration_name
        self.__expected = None if expected_value is None else normalize_to_list_of_substitutions(expected_value)
        super().__init__()

    def _fields(self):
        return {'name': self.__name, 'expected': _subs_d(self.__expected), 'negate': False}


class LaunchConfigurationNotEquals(LaunchConfigurationEquals):
    def _fields(self):
        d = super()._fields()
        d['negate'] = True
        return d


LaunchConfigurationNotEquals._k = 'LcEquals'


def evaluate_condition_expression(context, expression):
    return _rost2.eval_condition({'k': 'If', 'expr': _subs_d(expression)})


# ---------------------------------------------------------------------------
# entities and actions

class LaunchDescriptionEntity:
    def visit(self, context):
        raise NotImplementedError()

    def describe(self):
        raise NotImplementedError()

    def describe_sub_entities(self):
        return []

    def describe_conditional_sub_entities(self):
        return []

    def get_asyncio_future(self):
        return None

    def _ed(self):
        return {'k': 'PyEntity', 'obj': self}


def _ents_d(entities):
    out = []
    if entities is None:
        return out
    if isinstance(entities, LaunchDescriptionEntity):
        entities = [entities]
    for e in entities:
        if e is None:
            continue
        if isinstance(e, (list, tuple)):
            out.extend(_ents_d(e))
            continue
        if not isinstance(e, LaunchDescriptionEntity):
            raise RuntimeError("expected a LaunchDescriptionEntity, got '{}'".format(e))
        out.append(e._ed())
    return out


class LaunchDescription(LaunchDescriptionEntity):
    def __init__(self, initial_entities=None, *, deprecated_reason=None):
        self.__entities = list(initial_entities) if initial_entities is not None else []
        self.__deprecated_reason = deprecated_reason

    def visit(self, context):
        return self.__entities

    def describe_sub_entities(self):
        return self.__entities

    @property
    def entities(self):
        return self.__entities

    def add_entity(self, entity):
        self.__entities.append(entity)

    def add_action(self, action):
        self.add_entity(action)

    @property
    def deprecated(self):
        return self.__deprecated_reason is not None

    @property
    def deprecated_reason(self):
        return self.__deprecated_reason

    def get_launch_arguments(self, conditional_inclusion=False):
        return [e for e in _walk_args(self.entities)]

    def _ed(self):
        return {'k': 'LaunchDescription', 'obj': self, 'entities': _ents_d(self.__entities),
                'deprecated': self.__deprecated_reason}


def _walk_args(entities):
    out = []
    for e in entities:
        if isinstance(e, DeclareLaunchArgument):
            if e.name not in [x.name for x in out]:
                out.append(e)
        if hasattr(e, 'describe_sub_entities'):
            out.extend(x for x in _walk_args(e.describe_sub_entities()) if x.name not in [y.name for y in out])
    return out


class Action(LaunchDescriptionEntity):
    _k = None

    def __init__(self, *, condition=None):
        self.__condition = condition

    @property
    def condition(self):
        return self.__condition

    def describe(self):
        return self.__repr__()

    def get_sub_entities(self):
        return []

    def describe_sub_entities(self):
        return self.get_sub_entities() if self.condition is None else []

    def describe_conditional_sub_entities(self):
        return [('Conditionally included by {}'.format(self.describe()), self.get_sub_entities())] \
            if self.condition is not None else []

    def visit(self, context):
        if self.__condition is None or self.__condition.evaluate(context):
            return self.execute(context)
        return None

    def execute(self, context):
        pass

    def _ed(self):
        cls = type(self)
        known = cls.__dict__.get('_k') is not None or (cls._k is not None and 'execute' not in cls.__dict__)
        if not known:
            return {'k': 'PyAction', 'obj': self, 'cond': _cond_d(self.condition)}
        d = self._fields()
        d['k'] = cls._k
        d['obj'] = self
        d['cond'] = _cond_d(self.condition)
        return d

    def _fields(self):
        return {}


def _cond_d(c):
    if c is None:
        return None
    if isinstance(c, Condition):
        return c._cd()
    return {'k': _PY, 'obj': c}


class DeclareLaunchArgument(Action):
    _k = 'DeclareLaunchArgument'

    def __init__(self, name, *, default_value=None, description=None, choices=None, **kwargs):
        super().__init__(**kwargs)
        self.__name = name
        self.__default_value = None if default_value is None else normalize_to_list_of_substitutions(default_value)
        if choices is not None:
            if len(choices) == 0:
                get_logger('launch.actions.declare_launch_argument').error(
                    'Provided choices arg is empty. Use None to ignore the choice list.')
                raise RuntimeError('Provided choices arg is empty. Use None to ignore the choice list.')
            if default_value is not None and not isinstance(default_value, (Substitution, list)):
                if default_value not in choices:
                    msg = 'Provided default_value "{}" is not in provided choices "{}".'.format(default_value, choices)
                    get_logger('launch.actions.declare_launch_argument').error(msg)
                    raise RuntimeError(msg)
        if description is None:
            self.__description = 'no description given' if choices is None else 'One of: ' + str(choices)
        else:
            self.__description = description
            if choices is not None:
                if not self.__description.endswith('.'):
                    self.__description += '.'
                self.__description += ' Valid choices are: ' + str(choices)
        self.__choices = choices
        self._conditionally_included = False

    @property
    def name(self):
        return self.__name

    @property
    def default_value(self):
        return self.__default_value

    @property
    def description(self):
        return self.__description

    @property
    def choices(self):
        return self.__choices

    def _fields(self):
        return {'name': self.__name, 'default': _subs_d(self.__default_value),
                'description': self.__description,
                'choices': None if self.__choices is None else [str(c) for c in self.__choices]}


class DeclareBooleanLaunchArgument(DeclareLaunchArgument):
    _k = 'DeclareLaunchArgument'

    def __init__(self, name, *, default_value=None, **kwargs):
        super().__init__(
            name=name,
            default_value=str(default_value) if isinstance(default_value, bool) else default_value,
            choices=['true', 'false', 'True', 'False', 'TRUE', 'FALSE'], **kwargs)


class SetLaunchConfiguration(Action):
    _k = 'SetLaunchConfiguration'

    def __init__(self, name, value, **kwargs):
        super().__init__(**kwargs)
        self.__name = normalize_to_list_of_substitutions(name)
        self.__value = normalize_to_list_of_substitutions(value)

    @property
    def name(self):
        return self.__name

    @property
    def value(self):
        return self.__value

    def _fields(self):
        return {'name': _subs_d(self.__name), 'value': _subs_d(self.__value)}


class UnsetLaunchConfiguration(Action):
    _k = 'UnsetLaunchConfiguration'

    def __init__(self, name, **kwargs):
        super().__init__(**kwargs)
        self.__name = normalize_to_list_of_substitutions(name)

    def _fields(self):
        return {'name': _subs_d(self.__name)}


class PushLaunchConfigurations(Action):
    _k = 'PushLaunchConfigurations'


class PopLaunchConfigurations(Action):
    _k = 'PopLaunchConfigurations'


class ResetLaunchConfigurations(Action):
    _k = 'ResetLaunchConfigurations'

    def __init__(self, launch_configurations=None, **kwargs):
        super().__init__(**kwargs)
        self.__lc = launch_configurations

    def _fields(self):
        if self.__lc is None:
            return {'keep': None}
        return {'keep': [[_subs_d(k), _subs_d(v)] for k, v in self.__lc.items()]}


class PushEnvironment(Action):
    _k = 'PushEnvironment'


class PopEnvironment(Action):
    _k = 'PopEnvironment'


class ResetEnvironment(Action):
    _k = 'ResetEnvironment'


class SetEnvironmentVariable(Action):
    _k = 'SetEnvironmentVariable'

    def __init__(self, name, value, **kwargs):
        super().__init__(**kwargs)
        self.__name = normalize_to_list_of_substitutions(name)
        self.__value = normalize_to_list_of_substitutions(value)

    @property
    def name(self):
        return self.__name

    @property
    def value(self):
        return self.__value

    def _fields(self):
        return {'name': _subs_d(self.__name), 'value': _subs_d(self.__value)}


class UnsetEnvironmentVariable(Action):
    _k = 'UnsetEnvironmentVariable'

    def __init__(self, name, **kwargs):
        super().__init__(**kwargs)
        self.__name = normalize_to_list_of_substitutions(name)

    def _fields(self):
        return {'name': _subs_d(self.__name)}


class AppendEnvironmentVariable(Action):
    _k = 'AppendEnvironmentVariable'

    def __init__(self, name, value, prepend=False, separator=os.pathsep, **kwargs):
        super().__init__(**kwargs)
        self.__name = normalize_to_list_of_substitutions(name)
        self.__value = normalize_to_list_of_substitutions(value)
        self.__prepend = prepend
        self.__separator = normalize_to_list_of_substitutions(separator)

    def _fields(self):
        return {'name': _subs_d(self.__name), 'value': _subs_d(self.__value),
                'prepend': _typed_d(self.__prepend), 'separator': _subs_d(self.__separator)}


class GroupAction(Action):
    _k = 'GroupAction'

    def __init__(self, actions, *, scoped=True, forwarding=True, launch_configurations=None, **kwargs):
        super().__init__(**kwargs)
        self.__actions = actions
        self.__scoped = scoped
        self.__forwarding = forwarding
        self.__launch_configurations = launch_configurations if launch_configurations is not None else {}

    def get_sub_entities(self):
        return list(self.__actions)

    def _fields(self):
        return {'actions': _ents_d(list(self.__actions)), 'scoped': bool(self.__scoped),
                'forwarding': bool(self.__forwarding),
                'lc': [[_subs_d(k), _subs_d(v)] for k, v in self.__launch_configurations.items()]}


class LaunchDescriptionSource:
    _kind = 'any'

    def __init__(self, launch_description=None, location='<string>', method='unspecified mechanism from a script'):
        self.__launch_description = launch_description
        self.__location = normalize_to_list_of_substitutions(location)
        self.__method = method

    @property
    def location(self):
        return ' + '.join([str(sub) for sub in self.__location])

    @property
    def method(self):
        return self.__method

    def try_get_launch_description_without_context(self):
        return self.__launch_description

    def _sd(self):
        return {'location': _subs_d(self.__location), 'kind': type(self)._kind,
                'preloaded': None if self.__launch_description is None else self.__launch_description._ed()}


class PythonLaunchDescriptionSource(LaunchDescriptionSource):
    _kind = 'python'

    def __init__(self, launch_file_path):
        super().__init__(None, launch_file_path, 'interpreted python launch file')


class FrontendLaunchDescriptionSource(LaunchDescriptionSource):
    _kind = 'frontend'

    def __init__(self, launch_file_path, parser=None):
        super().__init__(None, launch_file_path, 'interpreted frontend launch file')


class AnyLaunchDescriptionSource(LaunchDescriptionSource):
    _kind = 'any'

    def __init__(self, launch_file_path):
        super().__init__(None, launch_file_path, 'interpreted launch file')


class IncludeLaunchDescription(Action):
    _k = 'IncludeLaunchDescription'

    def __repr__(self):
        return 'IncludeLaunchDescription({})'.format(self.__source.location)

    def __init__(self, launch_description_source, *, launch_arguments=None, **kwargs):
        super().__init__(**kwargs)
        if not isinstance(launch_description_source, LaunchDescriptionSource):
            launch_description_source = AnyLaunchDescriptionSource(launch_description_source)
        self.__source = launch_description_source
        self.__launch_arguments = () if launch_arguments is None else tuple(launch_arguments)

    @property
    def launch_description_source(self):
        return self.__source

    @property
    def launch_arguments(self):
        return self.__launch_arguments

    def _fields(self):
        return {'source': self.__source._sd(),
                'args': [[_subs_d(k), _subs_d(v)] for k, v in self.__launch_arguments]}


class LogInterface(Action):
    _k = 'Log'

    def __init__(self, *, msg, level, **kwargs):
        super().__init__(**kwargs)
        self.__msg = normalize_to_list_of_substitutions(msg)
        self.__level = normalize_to_list_of_substitutions(level)

    @property
    def msg(self):
        return self.__msg

    @property
    def level(self):
        return self.__level

    def _fields(self):
        return {'msg': _subs_d(self.__msg), 'level': _subs_d(self.__level), 'info': isinstance(self, LogInfo)}


class Log(LogInterface):
    _k = 'Log'


class LogInfo(LogInterface):
    _k = 'Log'

    def __init__(self, *, msg, **kwargs):
        super().__init__(msg=msg, level='INFO', **kwargs)


class LogWarning(LogInterface):
    _k = 'Log'

    def __init__(self, *, msg, **kwargs):
        super().__init__(msg=msg, level='WARNING', **kwargs)


class LogDebug(LogInterface):
    _k = 'Log'

    def __init__(self, *, msg, **kwargs):
        super().__init__(msg=msg, level='DEBUG', **kwargs)


class LogError(LogInterface):
    _k = 'Log'

    def __init__(self, *, msg, **kwargs):
        super().__init__(msg=msg, level='ERROR', **kwargs)


class ReplaceEnvironmentVariables(Action):
    _k = 'ReplaceEnvironmentVariables'

    def __init__(self, environment={}, **kwargs):
        super().__init__(**kwargs)
        self.__environment = environment

    @property
    def environment(self):
        return self.__environment

    def _fields(self):
        return {'env': [[_subs_d(k), _subs_d(v)] for k, v in self.__environment.items()]}


class ForEach(Action):
    SEPARATOR = ';'

    def __init__(self, input_values, *, function, **kwargs):
        super().__init__(**kwargs)
        self._input_values = normalize_to_list_of_substitutions(input_values)
        self._function = function
        self._logger = get_logger('launch.actions.for_loop')

    @property
    def input_values(self):
        return self._input_values

    @property
    def function(self):
        return self._function

    def describe(self):
        return "{}(input_values='{}', function={})".format(type(self).__name__, self._input_values, self._function)

    def execute(self, context):
        import yaml
        input_values = perform_substitutions(context, self._input_values)
        self._logger.debug('input_values={}'.format(input_values))
        dicts = [yaml.safe_load(i.strip()) for i in input_values.strip().split(self.SEPARATOR) if i]
        if not dicts:
            self._logger.warning('no input values: will not iterate')
        entities = []
        for iteration in dicts:
            self._logger.debug('iteration: {}'.format(iteration))
            if iteration is not None:
                new = self._function(**iteration)
                if new:
                    entities.extend(new)
        return entities


class ForLoop(Action):
    def __init__(self, length, *, function, name=None, **kwargs):
        super().__init__(**kwargs)
        self._length = normalize_to_list_of_substitutions(length)
        self._function = function
        self._name = name
        self._logger = get_logger('launch.actions.for_loop')

    @property
    def length(self):
        return self._length

    @property
    def function(self):
        return self._function

    @property
    def name(self):
        return self._name

    def describe(self):
        return "{}(length='{}', name='{}', function={})".format(
            type(self).__name__, self._length, self._name, self._function)

    def execute(self, context):
        length = int(perform_substitutions(context, self._length))
        self._logger.debug('for-loop length={}'.format(length))
        input_values = ForEach.SEPARATOR.join('{{i: {}}}'.format(i) for i in range(length))
        self._logger.debug('input_values={}'.format(input_values))
        return [ForEach(input_values, function=self._function)]


class OpaqueFunction(Action):
    _k = 'OpaqueFunction'

    def __init__(self, *, function, args=None, kwargs=None, **left_over_kwargs):
        super().__init__(**left_over_kwargs)
        if not callable(function):
            raise TypeError("OpaqueFunction expected a callable for 'function', got '{}'".format(type(function)))
        self.__function = function
        self.__args = [] if args is None else list(args)
        self.__kwargs = {} if kwargs is None else dict(kwargs)

    def execute(self, context):
        return self.__function(context, *self.__args, **self.__kwargs)

    def _fields(self):
        return {'function': self.__function, 'args': self.__args, 'kwargs': self.__kwargs}


class OpaqueCoroutine(Action):
    def __init__(self, *, coroutine, args=None, kwargs=None, ignore_context=False, **left_over_kwargs):
        super().__init__(**left_over_kwargs)
        raise NotImplementedError('OpaqueCoroutine is not supported by rost2 launch')


class TimerAction(Action):
    _k = 'TimerAction'

    def __init__(self, *, period, actions, cancel_on_shutdown=True, **kwargs):
        super().__init__(**kwargs)
        if isinstance(period, str):
            period = float(period)
        self.__period = period
        self.__actions = actions
        self.__cancel_on_shutdown = cancel_on_shutdown

    @property
    def period(self):
        return self.__period

    @property
    def actions(self):
        return self.__actions

    def describe(self):
        return 'TimerAction(period={}, actions=<actions>)'.format(self.__period)

    def describe_conditional_sub_entities(self):
        return [('{} seconds pass without being canceled'.format(self.__period), self.__actions)]

    def cancel(self):
        _rost2.cancel_timer(self)

    def _fields(self):
        p = self.__period
        return {'period': _typed_d(float(p) if isinstance(p, int) and not isinstance(p, bool) else p),
                'actions': _ents_d(list(self.__actions)),
                'cancel_on_shutdown': _typed_d(self.__cancel_on_shutdown)}


class EmitEvent(Action):
    _k = 'EmitEvent'

    def __init__(self, *, event, **kwargs):
        super().__init__(**kwargs)
        if not isinstance(event, Event):
            raise RuntimeError("EmitEvent() expected an event instance, got '{}'.".format(event))
        self.__event = event

    @property
    def event(self):
        return self.__event

    def _fields(self):
        return {'event': self.__event._evd()}


class Shutdown(EmitEvent):
    _k = 'Shutdown'

    def __init__(self, *, reason='reason not given', **kwargs):
        super().__init__(event=ShutdownEvent(reason=reason), **kwargs)
        self.__reason = reason

    def _fields(self):
        return {'reason': _subs_d(self.__reason)}


class RegisterEventHandler(Action):
    _k = 'RegisterEventHandler'

    def __init__(self, event_handler, **kwargs):
        super().__init__(**kwargs)
        self.__event_handler = event_handler

    @property
    def event_handler(self):
        return self.__event_handler

    def describe_conditional_sub_entities(self):
        d = self.__event_handler.describe()
        return [(d[0], normalize_to_list_of_entities(d[1]))] if d[1] else []

    def _fields(self):
        return {'handler': self.__event_handler._hd()}


class UnregisterEventHandler(Action):
    _k = 'UnregisterEventHandler'

    def __init__(self, event_handler, **kwargs):
        super().__init__(**kwargs)
        self.__event_handler = event_handler

    @property
    def event_handler(self):
        return self.__event_handler

    def _fields(self):
        return {'handler': self.__event_handler._hd()}


class ExecuteLocal(Action):
    _k = 'ExecuteProcess'

    def __init__(self, *, process_description, shell=False,
                 sigterm_timeout=None, sigkill_timeout=None, emulate_tty=False,
                 output='log', output_format='[{this.process_description.final_name}] {line}',
                 cached_output=False, log_cmd=False, on_exit=None, respawn=False,
                 respawn_delay=None, respawn_max_retries=-1, **kwargs):
        super().__init__(**kwargs)
        self.__pd = process_description
        self.__shell = shell
        self.__sigterm_timeout = sigterm_timeout
        self.__sigkill_timeout = sigkill_timeout
        self.__emulate_tty = emulate_tty
        self.__output = output
        self.__output_format = output_format
        self.__cached_output = cached_output
        self.__log_cmd = log_cmd
        self.__on_exit = on_exit
        self.__respawn = respawn
        self.__respawn_delay = respawn_delay
        self.__respawn_max_retries = respawn_max_retries

    @property
    def process_description(self):
        return self.__pd

    @property
    def name(self):
        return _rost2.process_detail(self, 'name') or self.__pd.name

    @property
    def cmd(self):
        return _rost2.process_detail(self, 'cmd') or self.__pd.cmd

    @property
    def process_details(self):
        return _rost2.process_detail(self, 'details')

    @property
    def return_code(self):
        return _rost2.process_detail(self, 'returncode')

    @property
    def output(self):
        return self.__output

    @property
    def shell(self):
        return self.__shell

    def get_sub_entities(self):
        if isinstance(self.__on_exit, list):
            return self.__on_exit
        return []

    def get_stdout(self):
        return _rost2.process_detail(self, 'stdout')

    def get_stderr(self):
        return _rost2.process_detail(self, 'stderr')

    def _fields(self):
        pd = self.__pd
        out = self.__output
        if isinstance(out, dict):
            out_d = {'dict': [[k, [v] if isinstance(v, str) else list(v)] for k, v in out.items()]}
        else:
            out_d = {'subs': _subs_d(out)}
        on_exit = self.__on_exit
        if on_exit is None:
            oe = None
        elif callable(on_exit) and not isinstance(on_exit, LaunchDescriptionEntity):
            oe = {'py': on_exit}
        else:
            oe = {'entities': _ents_d(on_exit)}
        d = pd._xd()
        d.update({
            'shell': bool(self.__shell),
            'sigterm_timeout': _subs_d(self.__sigterm_timeout),
            'sigkill_timeout': _subs_d(self.__sigkill_timeout),
            'emulate_tty': bool(self.__emulate_tty),
            'output': out_d,
            'output_format': self.__output_format,
            'cached_output': bool(self.__cached_output),
            'log_cmd': bool(self.__log_cmd),
            'on_exit': oe,
            'respawn': _typed_d(self.__respawn),
            'respawn_delay': None if self.__respawn_delay is None else float(self.__respawn_delay),
            'respawn_max_retries': int(self.__respawn_max_retries),
        })
        return d


class Executable:
    def __init__(self, *, cmd, prefix=None, name=None, cwd=None, env=None, additional_env=None, arguments=None):
        self.__cmd = [normalize_to_list_of_substitutions(x) for x in cmd]
        self.__cmd += [] if arguments is None else [normalize_to_list_of_substitutions(x) for x in arguments]
        self.__prefix = None if prefix is None else normalize_to_list_of_substitutions(prefix)
        self.__name = None if name is None else normalize_to_list_of_substitutions(name)
        self.__cwd = None if cwd is None else normalize_to_list_of_substitutions(cwd)
        self.__env = None if env is None else [
            (normalize_to_list_of_substitutions(k), normalize_to_list_of_substitutions(v)) for k, v in env.items()]
        self.__additional_env = None if additional_env is None else [
            (normalize_to_list_of_substitutions(k), normalize_to_list_of_substitutions(v)) for k, v in additional_env.items()]

    @property
    def cmd(self):
        return self.__cmd

    @property
    def name(self):
        return self.__name

    @property
    def cwd(self):
        return self.__cwd

    @property
    def env(self):
        return self.__env

    @property
    def additional_env(self):
        return self.__additional_env

    @property
    def final_name(self):
        return None

    def _xd(self):
        pairs = lambda e: None if e is None else [[[s._sd() for s in k], [s._sd() for s in v]] for k, v in e]
        return {'cmd': [[s._sd() for s in c] for c in self.__cmd],
                'prefix': None if self.__prefix is None else [s._sd() for s in self.__prefix],
                'name': None if self.__name is None else [s._sd() for s in self.__name],
                'cwd': None if self.__cwd is None else [s._sd() for s in self.__cwd],
                'env': pairs(self.__env), 'additional_env': pairs(self.__additional_env)}


class ExecuteProcess(ExecuteLocal):
    _k = 'ExecuteProcess'

    def __init__(self, *, cmd, prefix=None, name=None, cwd=None, env=None, additional_env=None, **kwargs):
        executable = Executable(cmd=cmd, prefix=prefix, name=name, cwd=cwd, env=env, additional_env=additional_env)
        super().__init__(process_description=executable, **kwargs)


# ---------------------------------------------------------------------------
# events and event handlers

class Event:
    name = 'launch.event.Event'

    def _evd(self):
        return {'k': _PY, 'obj': self, 'name': getattr(self, 'name', type(self).__name__)}


class ShutdownEvent(Event):
    name = 'launch.events.Shutdown'

    def __init__(self, *, reason='reason not given', due_to_sigint=False):
        self.__reason = reason
        self.__due_to_sigint = due_to_sigint

    @property
    def reason(self):
        return self.__reason

    @property
    def due_to_sigint(self):
        return self.__due_to_sigint

    def _evd(self):
        return {'k': 'Shutdown', 'reason': self.__reason if isinstance(self.__reason, str) else _rost2.describe(_subs_d(self.__reason)),
                'due_to_sigint': self.__due_to_sigint}


class IncludeLaunchDescriptionEvent(Event):
    name = 'launch.events.IncludeLaunchDescription'

    def __init__(self, launch_description):
        self.launch_description = launch_description


class ExecutionComplete(Event):
    name = 'launch.events.ExecutionComplete'

    def __init__(self, *, action):
        self.action = action


class TimerEvent(Event):
    name = 'launch.events.TimerEvent'

    def __init__(self, *, timer_action):
        self.timer_action = timer_action


class RunningProcessEvent(Event):
    name = 'launch.events.process.RunningProcessEvent'

    def __init__(self, *, action, name, cmd, cwd, env, pid):
        self.action = action
        self.execute_process_action = action
        self.name_ = name
        self.process_name = name
        self.cmd = cmd
        self.cwd = cwd
        self.env = env
        self.pid = pid


class ProcessStarted(RunningProcessEvent):
    name = 'launch.events.process.ProcessStarted'


class ProcessExited(RunningProcessEvent):
    name = 'launch.events.process.ProcessExited'

    def __init__(self, *, returncode, **kwargs):
        super().__init__(**kwargs)
        self.returncode = returncode


class ProcessIO(RunningProcessEvent):
    name = 'launch.events.process.ProcessIO'

    def __init__(self, *, text, fd, **kwargs):
        super().__init__(**kwargs)
        self.text = text
        self.fd = fd
        self.from_stdin = fd == 0
        self.from_stdout = fd == 1
        self.from_stderr = fd == 2


class ProcessStdout(ProcessIO):
    name = 'launch.events.process.ProcessStdout'


class ProcessStderr(ProcessIO):
    name = 'launch.events.process.ProcessStderr'


class ProcessStdin(ProcessIO):
    name = 'launch.events.process.ProcessStdin'


class ProcessTargetedEvent(Event):
    name = 'launch.events.process.ProcessTargetedEvent'

    def __init__(self, *, process_matcher):
        self.process_matcher = process_matcher


def _pm_d(m):
    tag = getattr(m, '_rost2_match', None)
    if tag is not None:
        kind, value = tag
        if kind == 'action':
            return {'action': value}
        return {kind: value}
    return {'py': m}


class ShutdownProcess(ProcessTargetedEvent):
    name = 'launch.events.process.ShutdownProcess'

    def _evd(self):
        return {'k': 'ShutdownProcess', 'matcher': _pm_d(self.process_matcher)}


class SignalProcess(ProcessTargetedEvent):
    name = 'launch.events.process.SignalProcess'

    def __init__(self, *, signal_number, process_matcher):
        super().__init__(process_matcher=process_matcher)
        import signal as _signal
        if isinstance(signal_number, str):
            self.signal_name = signal_number
            self.signal = getattr(_signal, signal_number, 9)
        else:
            self.signal = int(signal_number)
            self.signal_name = _signal.Signals(self.signal).name if hasattr(_signal, 'Signals') else str(self.signal)

    def _evd(self):
        return {'k': 'SignalProcess', 'matcher': _pm_d(self.process_matcher), 'signal': int(self.signal)}


def _tag(f, kind, value):
    f._rost2_match = (kind, value)
    return f


def matches_action(target_action):
    return _tag(lambda action: action is target_action, 'action', target_action)


def matches_pid(target_pid):
    return _tag(lambda action: action.process_details['pid'] == target_pid, 'pid', target_pid)


def matches_name(target_name):
    return _tag(lambda action: action.process_details['name'] == target_name, 'name', target_name)


def matches_executable(executable):
    return _tag(lambda action: action.process_details['cmd'][0] == executable, 'executable', executable)


def event_named(name):
    return lambda event: event.name == name


class BaseEventHandler:
    def __init__(self, *, matcher, handle_once=False):
        self.__matcher = matcher
        self.__handle_once = handle_once

    @property
    def handle_once(self):
        return self.__handle_once

    @property
    def handler_description(self):
        return ''

    @property
    def matcher_description(self):
        return ''

    def matches(self, event):
        return self.__matcher(event)

    def describe(self):
        return ("{}(matcher='{}', handler='{}', handle_once={})".format(
            type(self).__name__, self.matcher_description, self.handler_description, self.handle_once), [])

    def handle(self, event, context):
        context.extend_locals({'event': event})
        return None

    def _hd(self):
        return {'k': 'PyHandler', 'obj': self, 'once': bool(self.handle_once)}


class EventHandler(BaseEventHandler):
    def __init__(self, *, matcher, entities=None, handle_once=False):
        super().__init__(matcher=matcher, handle_once=handle_once)
        self.__entities = entities

    @property
    def entities(self):
        return self.__entities

    def describe(self):
        text, actions = super().describe()
        if self.entities:
            actions.extend(self.entities if isinstance(self.entities, (list, tuple)) else [self.entities])
        return (text, actions)

    def handle(self, event, context):
        super().handle(event, context)
        return self.entities

    def _hd(self):
        cls = type(self)
        if cls is EventHandler:
            return {'k': 'EventHandler', 'obj': self, 'matcher': self.matches, 'entities': _ents_d(self.__entities),
                    'once': bool(self.handle_once)}
        return super()._hd()


def _body_d(x):
    if x is None:
        return {'entities': []}
    if callable(x) and not isinstance(x, LaunchDescriptionEntity):
        return {'py': x}
    return {'entities': _ents_d(x)}


def _target_d(t):
    if t is None:
        return None
    if isinstance(t, Action):
        return {'action': t}
    return {'py': t}


class OnActionEventBase(BaseEventHandler):
    def __init__(self, *, action_matcher, on_event, target_event_cls, target_action_cls, **kwargs):
        self._target = action_matcher
        self._on_event = on_event
        self._target_event_cls = target_event_cls
        self._target_action_cls = target_action_cls

        def event_matcher(event):
            if not isinstance(event, target_event_cls):
                return False
            if callable(action_matcher):
                return action_matcher(event.action)
            if isinstance(action_matcher, Action):
                return event.action is action_matcher
            return True
        super().__init__(matcher=event_matcher, **kwargs)

    @property
    def handler_description(self):
        if not callable(self._on_event):
            return '<actions>'
        return '{}'.format(self._on_event)

    @property
    def matcher_description(self):
        if self._target is None:
            return 'event == {}'.format(self._target_event_cls.__name__)
        return 'event == {} and {}(event.action)'.format(self._target_event_cls.__name__, self._target_action_cls.__name__)

    def describe(self):
        text, actions = super().describe()
        if not callable(self._on_event) and self._on_event is not None:
            actions.extend(self._on_event if isinstance(self._on_event, (list, tuple)) else [self._on_event])
        return (text, actions)

    def _hd(self):
        if type(self).__dict__.get('_hk') is None:
            return super()._hd()
        return {'k': type(self)._hk, 'obj': self, 'target': _target_d(self._target), 'body': _body_d(self._on_event),
                'once': bool(self.handle_once)}


class OnProcessStart(OnActionEventBase):
    _hk = 'OnProcessStart'

    def __init__(self, *, target_action=None, on_start, **kwargs):
        super().__init__(action_matcher=target_action, on_event=on_start, target_event_cls=ProcessStarted,
                         target_action_cls=ExecuteProcess, **kwargs)


class OnProcessExit(OnActionEventBase):
    _hk = 'OnProcessExit'

    def __init__(self, *, target_action=None, on_exit, **kwargs):
        super().__init__(action_matcher=target_action, on_event=on_exit, target_event_cls=ProcessExited,
                         target_action_cls=ExecuteLocal, **kwargs)


class OnExecutionComplete(OnActionEventBase):
    _hk = 'OnExecutionComplete'

    def __init__(self, *, target_action=None, on_completion, **kwargs):
        super().__init__(action_matcher=target_action, on_event=on_completion, target_event_cls=ExecutionComplete,
                         target_action_cls=Action, **kwargs)


class OnProcessIO(OnActionEventBase):
    _hk = 'OnProcessIO'

    def __init__(self, *, target_action=None, on_stdin=None, on_stdout=None, on_stderr=None, **kwargs):
        self._io = (on_stdin, on_stdout, on_stderr)

        def handle(event, _):
            return None
        super().__init__(action_matcher=target_action, on_event=handle, target_event_cls=ProcessIO,
                         target_action_cls=ExecuteLocal, **kwargs)

    def _hd(self):
        return {'k': 'OnProcessIO', 'obj': self, 'target': _target_d(self._target),
                'stdin': self._io[0], 'stdout': self._io[1], 'stderr': self._io[2], 'once': bool(self.handle_once)}


def gen_handler(entities):
    def handler(event, context):
        return entities
    return handler


class OnShutdown(BaseEventHandler):
    def __init__(self, *, on_shutdown, **kwargs):
        super().__init__(matcher=lambda event: isinstance(event, ShutdownEvent), **kwargs)
        self.__on_shutdown = on_shutdown if callable(on_shutdown) else gen_handler(on_shutdown)
        self.__entities = None if callable(on_shutdown) else on_shutdown

    @property
    def handler_description(self):
        return '{}'.format(self.__on_shutdown)

    @property
    def matcher_description(self):
        return 'event issubclass of launch.events.Shutdown'

    def _hd(self):
        body = _body_d(self.__on_shutdown) if self.__entities is None else _body_d(self.__entities)
        return {'k': 'OnShutdown', 'obj': self, 'body': body, 'once': bool(self.handle_once)}


class OnIncludeLaunchDescription(EventHandler):
    def __init__(self, **kwargs):
        super().__init__(matcher=lambda e: isinstance(e, IncludeLaunchDescriptionEvent),
                         entities=None, **kwargs)


# ---------------------------------------------------------------------------
# context

class _AttributeDict:
    def __init__(self, d):
        self.__dict__['_d'] = d

    def __getattr__(self, key):
        d = self.__dict__['_d']
        if key not in d:
            raise AttributeError("context.locals does not contain attribute '{}', it contains: [{}]".format(
                key, ', '.join(d.keys())))
        return d[key]

    def __setattr__(self, key, value):
        raise AttributeError("can't set attribute '{}', locals are read-only".format(key))


class _LaunchConfigurations(collections.abc.MutableMapping):
    def __getitem__(self, k):
        return _rost2.lc_get(k)

    def __setitem__(self, k, v):
        _rost2.lc_set(k, v)

    def __delitem__(self, k):
        _rost2.lc_del(k)

    def __iter__(self):
        return iter(_rost2.lc_keys())

    def __len__(self):
        return len(_rost2.lc_keys())

    def __contains__(self, k):
        return k in _rost2.lc_keys()

    def copy(self):
        return {k: self[k] for k in self}

    def __repr__(self):
        return repr(self.copy())


class LaunchContext:
    def __init__(self, *, argv=None, noninteractive=False):
        self.__lc = _LaunchConfigurations()

    @property
    def argv(self):
        return _rost2.argv()

    @property
    def noninteractive(self):
        return _rost2.noninteractive()

    @property
    def is_shutdown(self):
        return _rost2.is_shutdown()

    @property
    def asyncio_loop(self):
        return None

    @property
    def launch_configurations(self):
        return self.__lc

    @property
    def environment(self):
        return os.environ

    @property
    def locals(self):
        return _AttributeDict(_rost2.get_locals())

    def get_locals_as_dict(self):
        return _rost2.get_locals()

    def extend_locals(self, extensions):
        _rost2.extend_locals(dict(extensions), False)

    def extend_globals(self, extensions):
        _rost2.extend_locals(dict(extensions), True)

    def perform_substitution(self, substitution):
        return substitution.perform(self)

    def register_event_handler(self, event_handler, append=False):
        _rost2.register_event_handler(event_handler._hd(), append)

    def unregister_event_handler(self, event_handler):
        _rost2.unregister_event_handler(event_handler)

    def emit_event_sync(self, event):
        _rost2.emit_event(event._evd())

    async def emit_event(self, event):
        _rost2.emit_event(event._evd())

    def would_handle_event(self, event):
        return False

    def add_completion_future(self, f):
        pass


_CONTEXT = None


def _context():
    global _CONTEXT
    if _CONTEXT is None:
        _CONTEXT = LaunchContext()
    return _CONTEXT


class LaunchService:
    def __init__(self, *, argv=None, noninteractive=False, debug=False):
        raise NotImplementedError('LaunchService cannot be used inside rost2 launch files')


class LaunchIntrospector:
    def format_launch_description(self, launch_description):
        return repr(launch_description)


class InvalidLaunchFileError(Exception):
    pass


class InvalidPythonLaunchFileError(InvalidLaunchFileError):
    pass


class InvalidFrontendLaunchFileError(InvalidLaunchFileError):
    pass


SomeSubstitutionsType = object
SomeSubstitutionsType_types_tuple = (str, Substitution)
SomeEntitiesType = object
SomeEntitiesType_types_tuple = (LaunchDescriptionEntity,)


def load_python_launch_file_as_module(python_launch_file_path):
    from importlib.machinery import SourceFileLoader
    from importlib.util import module_from_spec, spec_from_loader
    loader = SourceFileLoader('python_launch_file', str(python_launch_file_path))
    spec = spec_from_loader(loader.name, loader)
    mod = module_from_spec(spec)
    loader.exec_module(mod)
    return mod


def get_launch_description_from_python_launch_file(python_launch_file_path):
    mod = load_python_launch_file_as_module(python_launch_file_path)
    if not hasattr(mod, 'generate_launch_description'):
        raise InvalidPythonLaunchFileError(
            "launch file at '{}' does not contain the required function '{}'".format(
                python_launch_file_path, 'generate_launch_description()'))
    return getattr(mod, 'generate_launch_description')()


def get_launch_description_from_any_launch_file(path):
    return get_launch_description_from_python_launch_file(path)


def get_launch_description_from_frontend_launch_file(path, *, parser=None):
    raise InvalidFrontendLaunchFileError('frontend launch files cannot be loaded from Python under rost2')


# ---------------------------------------------------------------------------
# launch_ros

def _norm_param_array(value):
    has = set()
    for sub in value:
        if isinstance(sub, Substitution):
            has.add(Substitution)
        elif isinstance(sub, str):
            has.add(str)
        elif isinstance(sub, bool):
            has.add(bool)
        elif isinstance(sub, int):
            has.add(int)
        elif isinstance(sub, float):
            has.add(float)
        elif isinstance(sub, (list, tuple)):
            has.add(tuple)
        else:
            raise TypeError('Failed to handle type {}'.format(repr(sub)))
    if has == {int}:
        return {'p': 'seq', 'v': [int(e) for e in value]}
    if has in ({float}, {int, float}):
        return {'p': 'seq', 'v': [float(e) for e in value]}
    if Substitution in has and has.issubset({str, Substitution}):
        return {'p': 'subs', 'v': _subs_d(list(value))}
    if has == {bool}:
        return {'p': 'seq', 'v': [bool(e) for e in value]}
    items = []
    for e in value:
        if isinstance(e, (float, int, bool, str)):
            items.append(_subs_d(_rost2.yaml_dump(e)))
        else:
            items.append(_subs_d(e))
    return {'p': 'subsseq', 'v': items}


def _norm_param_dict(parameters, prefix=None):
    if not isinstance(parameters, collections.abc.Mapping):
        raise TypeError('expected dict')
    out = []
    for name, value in parameters.items():
        name = normalize_to_list_of_substitutions(name)
        if prefix:
            name = list(prefix) + [TextSubstitution(text='.')] + list(name)
        if isinstance(value, collections.abc.Mapping):
            out.extend(_norm_param_dict(value, prefix=name))
            continue
        if isinstance(value, ParameterValue):
            pv = value._pvd()
        elif isinstance(value, str):
            pv = {'p': 'subs', 'v': _subs_d(_rost2.yaml_dump(value))}
        elif isinstance(value, Substitution):
            pv = {'p': 'subs', 'v': _subs_d(value)}
        elif isinstance(value, (float, bool, int, bytes)):
            pv = {'p': 'lit', 'v': value}
        elif isinstance(value, collections.abc.Sequence):
            pv = _norm_param_array(value)
        else:
            raise TypeError('Unexpected type for parameter value {}'.format(repr(value)))
        out.append([[s._sd() for s in name], pv])
    return out


def _params_d(parameters):
    if parameters is None:
        return None
    if isinstance(parameters, str) or not isinstance(parameters, collections.abc.Sequence):
        raise TypeError('Expecting list of parameters, got {}'.format(parameters))
    out = []
    for p in parameters:
        if isinstance(p, collections.abc.Mapping):
            out.append({'k': 'dict', 'items': _norm_param_dict(p)})
        elif isinstance(p, ParameterDescription):
            out.append(p._rd())
        elif isinstance(p, ParameterFile):
            out.append(p._fd())
        else:
            out.append(ParameterFile(p)._fd())
    return out


class ParameterValue:
    def __init__(self, value, *, value_type=None):
        self.__value = value
        self.__value_type = value_type

    @property
    def value(self):
        return self.__value

    @property
    def value_type(self):
        return self.__value_type

    def _pvd(self):
        return {'p': 'desc', 'v': _typed_d(self.__value), 'vtype': _type_id(self.__value_type)}


class ParameterDescription:
    def __init__(self, name, value, *, value_type=None):
        self.__name = normalize_to_list_of_substitutions(name)
        self.__value = ParameterValue(value, value_type=value_type)

    @property
    def name(self):
        return self.__name

    @property
    def value(self):
        return self.__value.value

    def _rd(self):
        d = self.__value._pvd()
        return {'k': 'rule', 'name': _subs_d(self.__name), 'value': d['v'], 'vtype': d['vtype']}


class ParameterFile:
    def __init__(self, param_file, *, allow_substs=False):
        self.__param_file = param_file
        self.__allow_substs = allow_substs

    @property
    def param_file(self):
        return self.__param_file

    @property
    def allow_substs(self):
        return self.__allow_substs

    def evaluate(self, context):
        return _rost2.evaluate_param_file(self._fd())

    def _fd(self):
        pf = self.__param_file
        if not isinstance(pf, (str, Substitution, list, tuple)):
            pf = str(pf)
        return {'k': 'file', 'path': _subs_d(pf), 'allow': _typed_d(self.__allow_substs), 'obj': self}


def _remaps_d(remappings):
    if remappings is None:
        return []
    return [[_subs_d(s), _subs_d(d)] for s, d in remappings]


class Node(ExecuteProcess):
    _k = 'Node'
    UNSPECIFIED_NODE_NAME = '<node_name_unspecified>'
    UNSPECIFIED_NODE_NAMESPACE = '<node_namespace_unspecified>'

    def __init__(self, *, executable, package=None, name=None, namespace=None, exec_name=None,
                 parameters=None, remappings=None, ros_arguments=None, arguments=None, **kwargs):
        if parameters is not None:
            ensure_argument_type(parameters, (list), 'parameters', 'Node')
        self.__node = {
            'package': _subs_d(package), 'executable': _subs_d(executable),
            'node_name': _subs_d(name), 'namespace': _subs_d(namespace),
            'parameters': _params_d(parameters) or [],
            'remappings': _remaps_d(remappings),
            'ros_arguments': None if ros_arguments is None else [_subs_d(a) for a in ros_arguments],
            'arguments': None if arguments is None else [_subs_d(a) for a in arguments],
        }
        self.__package = package
        self.__executable = executable
        self.__node_name = name
        super().__init__(cmd=[executable], name=exec_name, **kwargs)

    @property
    def node_package(self):
        return self.__package

    @property
    def node_executable(self):
        return self.__executable

    @property
    def node_name(self):
        n = _rost2.process_detail(self, 'node_name')
        if n is None:
            raise RuntimeError("cannot access 'node_name' before executing action")
        return n

    @property
    def expanded_node_namespace(self):
        return _rost2.process_detail(self, 'node_namespace')

    def is_node_name_fully_specified(self):
        return all(x not in self.node_name for x in (self.UNSPECIFIED_NODE_NAME, self.UNSPECIFIED_NODE_NAMESPACE))

    def _fields(self):
        d = super()._fields()
        d['node'] = dict(self.__node)
        return d


class LifecycleNode(Node):
    _k = 'LifecycleNode'

    def __init__(self, *, name, namespace, autostart=False, **kwargs):
        super().__init__(name=name, namespace=namespace, **kwargs)
        self.__autostart = autostart

    @property
    def node_autostart(self):
        return self.__autostart

    def is_lifecycle_node(self):
        return True

    def _fields(self):
        d = super()._fields()
        d['node']['autostart'] = _typed_d(self.__autostart)
        return d


class ComposableNode:
    def __init__(self, *, package, plugin, name=None, namespace=None, parameters=None, remappings=None,
                 extra_arguments=None, condition=None):
        self.__d = {
            'package': _subs_d(package), 'plugin': _subs_d(plugin), 'name': _subs_d(name),
            'namespace': _subs_d(namespace), 'parameters': _params_d(parameters),
            'remappings': None if not remappings else _remaps_d(remappings),
            'extra_arguments': None if not extra_arguments else _params_d(extra_arguments),
            'cond': _cond_d(condition), 'autostart': None,
        }
        self.__package = package
        self.__plugin = plugin

    @property
    def package(self):
        return self.__package

    @property
    def node_plugin(self):
        return self.__plugin

    def _cnd(self):
        return dict(self.__d)


class ComposableLifecycleNode(ComposableNode):
    def __init__(self, *, autostart=False, **kwargs):
        super().__init__(**kwargs)
        self.node_autostart = autostart

    def _cnd(self):
        d = super()._cnd()
        d['autostart'] = _typed_d(self.node_autostart)
        return d


class ComposableNodeContainer(Node):
    _k = 'ComposableNodeContainer'

    def __init__(self, *, name, namespace, composable_node_descriptions=None, **kwargs):
        super().__init__(name=name, namespace=namespace, **kwargs)
        self.__descs = composable_node_descriptions

    def _fields(self):
        d = super()._fields()
        d['node']['composable'] = [c._cnd() for c in (self.__descs or [])]
        return d


class LoadComposableNodes(Action):
    _k = 'LoadComposableNodes'

    def __init__(self, *, composable_node_descriptions, target_container, **kwargs):
        super().__init__(**kwargs)
        self.__descs = composable_node_descriptions
        self.__target = target_container

    def _fields(self):
        t = self.__target
        if isinstance(t, ComposableNodeContainer):
            td = {'container': t}
        else:
            td = {'subs': _subs_d(t)}
        return {'nodes': [c._cnd() for c in self.__descs], 'target': td}


class LifecycleTransition(Action):
    _k = 'LifecycleTransition'

    def __init__(self, *, lifecycle_node_names, transition_ids, **kwargs):
        super().__init__(**kwargs)
        if len(transition_ids) == 0:
            raise ValueError('No transition_ids provided.')
        if len(lifecycle_node_names) == 0:
            raise ValueError('No lifecycle_node_names provided.')
        self.__names = [normalize_to_list_of_substitutions(n) for n in lifecycle_node_names]
        self.__ids = [normalize_to_list_of_substitutions(str(t) if isinstance(t, int) else t) for t in transition_ids]

    def _fields(self):
        return {'names': [[s._sd() for s in n] for n in self.__names], 'ids': [[s._sd() for s in i] for i in self.__ids]}


class PushROSNamespace(Action):
    _k = 'PushROSNamespace'

    def __init__(self, namespace, **kwargs):
        super().__init__(**kwargs)
        self.__namespace = normalize_to_list_of_substitutions(namespace)

    @property
    def namespace(self):
        return self.__namespace

    def _fields(self):
        return {'namespace': _subs_d(self.__namespace)}


PushRosNamespace = PushROSNamespace


class SetParameter(Action):
    _k = 'SetParameter'

    def __init__(self, name, value, **kwargs):
        super().__init__(**kwargs)
        self.__items = _norm_param_dict({tuple(normalize_to_list_of_substitutions(name)): value})

    def _fields(self):
        name, pv = self.__items[0]
        return {'name': name, 'value': pv}


class SetParametersFromFile(Action):
    _k = 'SetParametersFromFile'

    def __init__(self, filename, **kwargs):
        super().__init__(**kwargs)
        self.__filename = normalize_to_list_of_substitutions(filename)

    def _fields(self):
        return {'filename': _subs_d(self.__filename)}


class SetRemap(Action):
    _k = 'SetRemap'

    def __init__(self, src, dst, **kwargs):
        super().__init__(**kwargs)
        self.__src = normalize_to_list_of_substitutions(src)
        self.__dst = normalize_to_list_of_substitutions(dst)

    def _fields(self):
        return {'src': _subs_d(self.__src), 'dst': _subs_d(self.__dst)}


class SetUseSimTime(Action):
    _k = 'SetUseSimTime'

    def __init__(self, value, **kwargs):
        super().__init__(**kwargs)
        self.__value = value

    def _fields(self):
        return {'value': _typed_d(self.__value)}


class SetROSLogDir(Action):
    _k = 'SetROSLogDir'

    def __init__(self, new_log_dir, **kwargs):
        super().__init__(**kwargs)
        self.__d = normalize_to_list_of_substitutions(new_log_dir)

    def _fields(self):
        return {'dir': _subs_d(self.__d)}


class RosTimer(TimerAction):
    pass


ROSTimer = RosTimer


# lifecycle events
class ChangeState(Event):
    name = 'launch_ros.events.lifecycle.ChangeState'

    def __init__(self, *, lifecycle_node_matcher, transition_id):
        self.lifecycle_node_matcher = lifecycle_node_matcher
        self.transition_id = transition_id

    def _evd(self):
        m = self.lifecycle_node_matcher
        tag = getattr(m, '_rost2_match', None)
        md = {'name': tag[1]} if tag and tag[0] == 'node_name' else (
            {'action': tag[1]} if tag and tag[0] == 'action' else {'py': m})
        return {'k': 'ChangeState', 'matcher': md, 'transition_id': int(self.transition_id)}


class StateTransition(Event):
    name = 'launch_ros.events.lifecycle.StateTransition'

    def __init__(self, *, action, msg=None, transition='', start_state='', goal_state='', timestamp=0):
        self.action = action
        self.msg = msg
        self.transition = transition
        self.start_state = start_state
        self.goal_state = goal_state
        # nanoseconds from rost2, as the message's builtin_interfaces/Time
        from builtin_interfaces.msg import Time
        self.stamp = Time(sec=timestamp // 1000000000, nanosec=timestamp % 1000000000)


def matches_node_name(node_name):
    return _tag(lambda action: action.node_name == node_name, 'node_name', node_name)


class OnStateTransition(EventHandler):
    def __init__(self, *, entities, target_lifecycle_node=None, transition=None, start_state=None,
                 goal_state=None, matcher=None, **kwargs):
        if target_lifecycle_node is not None and not isinstance(target_lifecycle_node, LifecycleNode):
            raise RuntimeError('OnStateTransition requires a lifecycle enabled node as the target,'
                               ' target_lifecycle_node is not a lifecycle-enabled node type.')
        self.__d = {'target': target_lifecycle_node, 'transition': transition, 'start': start_state,
                    'goal': goal_state, 'matcher': matcher}
        super().__init__(matcher=matcher or (lambda e: isinstance(e, StateTransition)), entities=entities, **kwargs)

    def _hd(self):
        d = dict(self.__d)
        d.update({'k': 'OnStateTransition', 'obj': self, 'entities': _ents_d(self.entities),
                  'once': bool(self.handle_once)})
        return d


# ---------------------------------------------------------------------------
# entry points used by rost2

def _load(path):
    ld = get_launch_description_from_python_launch_file(path)
    if not isinstance(ld, LaunchDescription):
        if isinstance(ld, LaunchDescriptionEntity):
            return {'k': 'LaunchDescription', 'obj': ld, 'entities': [ld._ed()], 'deprecated': None}
        raise InvalidPythonLaunchFileError(
            "generate_launch_description() of '{}' returned '{}' instead of a LaunchDescription".format(path, ld))
    return ld._ed()


def _make_event(d):
    k = d.pop('k')
    if k == 'ProcessStarted':
        return ProcessStarted(**d)
    if k == 'ProcessExited':
        return ProcessExited(**d)
    if k == 'ProcessStdout':
        return ProcessStdout(fd=1, **d)
    if k == 'ProcessStderr':
        return ProcessStderr(fd=2, **d)
    if k == 'ProcessStdin':
        return ProcessStdin(fd=0, **d)
    if k == 'Shutdown':
        return ShutdownEvent(**d)
    if k == 'ExecutionComplete':
        return ExecutionComplete(**d)
    if k == 'TimerEvent':
        return TimerEvent(**d)
    if k == 'IncludeLaunchDescription':
        return IncludeLaunchDescriptionEvent(**d)
    if k == 'StateTransition':
        return StateTransition(**d)
    if k == 'ChangeState':
        return ChangeState(**d)
    if k == 'ShutdownProcess':
        return ShutdownProcess(**d)
    if k == 'SignalProcess':
        return SignalProcess(**d)
    ev = Event()
    ev.name = d.get('name', k)
    return ev


def _ents(x):
    """Serialize whatever a launch-file callback returned."""
    if x is None:
        return []
    return _ents_d(x)


def _env_in(env):
    if dict(os.environ) != env:
        os.environ.clear()
        os.environ.update(env)


def _env_out():
    return dict(os.environ)


def _call(fn, *args, **kwargs):
    return fn(*args, **kwargs)


def _describe_handler(h):
    text, entities = h.describe()
    return [text, list(entities or [])]


def _eval(expression, module_names):
    import importlib
    module_objects = [importlib.import_module(name) for name in module_names]
    expression_locals = {}
    for module in module_objects:
        if module.__name__ == 'math':
            expression_locals.update(vars(module))
        expression_locals[module.__name__] = module
    return str(eval(expression, {}, expression_locals))


def _format_exc(e):
    import traceback
    return ''.join(traceback.format_exception(type(e), e, e.__traceback__))


# make reprs match the real modules
_MODULES = {
    'launch.launch_description': ['LaunchDescription'],
    'launch.launch_context': ['LaunchContext'],
    'launch.launch_description_entity': ['LaunchDescriptionEntity'],
    'launch.action': ['Action'],
    'launch.substitution': ['Substitution'],
    'launch.condition': ['Condition'],
    'launch.event': ['Event'],
    'launch.event_handler': ['BaseEventHandler', 'EventHandler'],
    'launch.launch_description_source': ['LaunchDescriptionSource'],
    'launch.actions.declare_launch_argument': ['DeclareLaunchArgument'],
    'launch.actions.set_launch_configuration': ['SetLaunchConfiguration'],
    'launch.actions.unset_launch_configuration': ['UnsetLaunchConfiguration'],
    'launch.actions.push_launch_configurations': ['PushLaunchConfigurations'],
    'launch.actions.pop_launch_configurations': ['PopLaunchConfigurations'],
    'launch.actions.reset_launch_configurations': ['ResetLaunchConfigurations'],
    'launch.actions.push_environment': ['PushEnvironment'],
    'launch.actions.pop_environment': ['PopEnvironment'],
    'launch.actions.reset_environment': ['ResetEnvironment'],
    'launch.actions.set_environment_variable': ['SetEnvironmentVariable'],
    'launch.actions.unset_environment_variable': ['UnsetEnvironmentVariable'],
    'launch.actions.append_environment_variable': ['AppendEnvironmentVariable'],
    'launch.actions.group_action': ['GroupAction'],
    'launch.actions.include_launch_description': ['IncludeLaunchDescription'],
    'launch.actions.log': ['LogInterface', 'Log', 'LogInfo', 'LogWarning', 'LogDebug', 'LogError'],
    'launch.actions.for_loop': ['ForEach', 'ForLoop'],
    'launch.actions.replace_environment_variables': ['ReplaceEnvironmentVariables'],
    'launch.actions.declare_boolean_launch_argument': ['DeclareBooleanLaunchArgument'],
    'launch.actions.opaque_function': ['OpaqueFunction'],
    'launch.actions.opaque_coroutine': ['OpaqueCoroutine'],
    'launch.actions.timer_action': ['TimerAction'],
    'launch.actions.emit_event': ['EmitEvent'],
    'launch.actions.shutdown_action': ['Shutdown'],
    'launch.actions.register_event_handler': ['RegisterEventHandler'],
    'launch.actions.unregister_event_handler': ['UnregisterEventHandler'],
    'launch.actions.execute_local': ['ExecuteLocal'],
    'launch.actions.execute_process': ['ExecuteProcess'],
    'launch.descriptions.executable': ['Executable'],
    'launch.substitutions.text_substitution': ['TextSubstitution'],
    'launch.substitutions.launch_configuration': ['LaunchConfiguration'],
    'launch.substitutions.environment_variable': ['EnvironmentVariable'],
    'launch.substitutions.path_join_substitution': ['PathJoinSubstitution', 'PathSubstitution'],
    'launch.substitutions.string_join_substitution': ['StringJoinSubstitution'],
    'launch.substitutions.for_loop_var': ['ForEachVar', 'ForLoopIndex'],
    'launch.substitutions.this_launch_file_dir': ['ThisLaunchFileDir'],
    'launch.substitutions.this_launch_file': ['ThisLaunchFile'],
    'launch.substitutions.launch_log_dir': ['LaunchLogDir'],
    'launch.substitutions.python_expression': ['PythonExpression'],
    'launch.substitutions.command': ['Command'],
    'launch.substitutions.find_executable': ['FindExecutable'],
    'launch.substitutions.anon_name': ['AnonName'],
    'launch.substitutions.equals_substitution': ['EqualsSubstitution'],
    'launch.substitutions.not_equals_substitution': ['NotEqualsSubstitution'],
    'launch.substitutions.if_else_substitution': ['IfElseSubstitution'],
    'launch.substitutions.boolean_substitution': ['NotSubstitution', 'AndSubstitution', 'OrSubstitution',
                                                  'AnySubstitution', 'AllSubstitution'],
    'launch.substitutions.file_content': ['FileContent'],
    'launch.substitutions.local_substitution': ['LocalSubstitution'],
    'launch.substitutions.substitution_failure': ['SubstitutionFailure'],
    'launch.conditions.if_condition': ['IfCondition'],
    'launch.conditions.unless_condition': ['UnlessCondition'],
    'launch.conditions.launch_configuration_equals': ['LaunchConfigurationEquals'],
    'launch.conditions.launch_configuration_not_equals': ['LaunchConfigurationNotEquals'],
    'launch.events.shutdown': ['ShutdownEvent'],
    'launch.events.process.process_started': ['ProcessStarted'],
    'launch.events.process.process_exited': ['ProcessExited'],
    'launch.events.process.shutdown_process': ['ShutdownProcess'],
    'launch.events.process.signal_process': ['SignalProcess'],
    'launch.event_handlers.on_process_start': ['OnProcessStart'],
    'launch.event_handlers.on_process_exit': ['OnProcessExit'],
    'launch.event_handlers.on_process_io': ['OnProcessIO'],
    'launch.event_handlers.on_shutdown': ['OnShutdown'],
    'launch.event_handlers.on_execution_complete': ['OnExecutionComplete'],
    'launch.launch_description_sources.python_launch_description_source': ['PythonLaunchDescriptionSource'],
    'launch.launch_description_sources.any_launch_description_source': ['AnyLaunchDescriptionSource'],
    'launch.launch_description_sources.frontend_launch_description_source': ['FrontendLaunchDescriptionSource'],
    'launch_ros.actions.node': ['Node'],
    'launch_ros.actions.lifecycle_node': ['LifecycleNode'],
    'launch_ros.actions.composable_node_container': ['ComposableNodeContainer'],
    'launch_ros.actions.load_composable_nodes': ['LoadComposableNodes'],
    'launch_ros.actions.lifecycle_transition': ['LifecycleTransition'],
    'launch_ros.actions.push_ros_namespace': ['PushROSNamespace'],
    'launch_ros.actions.set_parameter': ['SetParameter'],
    'launch_ros.actions.set_parameters_from_file': ['SetParametersFromFile'],
    'launch_ros.actions.set_remap': ['SetRemap'],
    'launch_ros.actions.set_use_sim_time': ['SetUseSimTime'],
    'launch_ros.actions.set_ros_log_dir': ['SetROSLogDir'],
    'launch_ros.actions.ros_timer': ['RosTimer'],
    'launch_ros.substitutions.find_package': ['FindPackage', 'FindPackagePrefix', 'FindPackageShare'],
    'launch_ros.substitutions.executable_in_package': ['ExecutableInPackage'],
    'launch_ros.substitutions.parameter': ['Parameter'],
    'launch_ros.descriptions.composable_node': ['ComposableNode'],
    'launch_ros.descriptions.composable_lifecycle_node': ['ComposableLifecycleNode'],
    'launch_ros.parameter_descriptions': ['ParameterDescription', 'ParameterFile', 'ParameterValue'],
    'launch_ros.event_handlers.on_state_transition': ['OnStateTransition'],
    'launch_ros.events.lifecycle.change_state': ['ChangeState'],
    'launch_ros.events.lifecycle.state_transition': ['StateTransition'],
}
for _mod, _names in _MODULES.items():
    for _n in _names:
        globals()[_n].__module__ = _mod
ShutdownEvent.__name__ = ShutdownEvent.__qualname__ = 'Shutdown'
ParameterDescription.__name__ = ParameterDescription.__qualname__ = 'Parameter'
