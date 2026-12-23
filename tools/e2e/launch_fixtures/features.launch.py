"""Python launch API features: substitutions, conditions, opaque functions, handlers."""

import os

import yaml

from launch import LaunchDescription, Substitution
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, SetLaunchConfiguration,
                            TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit, OnProcessIO, OnProcessStart, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import (EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution,
                                  PythonExpression, TextSubstitution, ThisLaunchFileDir)
from launch_ros.actions import Node, PushROSNamespace, SetParameter
from launch_ros.substitutions import FindPackageShare


class Upper(Substitution):
    """A launch-file defined substitution."""

    def __init__(self, inner):
        super().__init__()
        self.inner = inner

    def describe(self):
        return 'Upper()'

    def perform(self, context):
        return self.inner.perform(context).upper()


def opaque(context, extra):
    name = LaunchConfiguration('who').perform(context)
    data = yaml.safe_load('{a: 1, b: [x, y]}')
    os.environ['FROM_OPAQUE'] = 'opaque-env'
    return [
        LogInfo(msg='opaque sees who={} extra={} yaml={}'.format(name, extra, data)),
        SetLaunchConfiguration('from_opaque', name + '!'),
    ]


def on_exit(event, context):
    return LogInfo(msg='exited {} with {}'.format(event.action.name.split('-')[0], event.returncode))


def generate_launch_description():
    who = LaunchConfiguration('who')
    first = ExecuteProcess(cmd=['sh', '-c', 'echo first; exit 2'], name='first', output='screen')
    second = ExecuteProcess(cmd=['echo', 'second', who], name='second', output='screen')
    talker = Node(package='demo_nodes_cpp', executable='talker', name='py_talker',
                  output='screen', parameters=[{'p_int': 3, 'p_str': 'text', 'p_list': [1.0, 2.5],
                                                'p_sub': who, 'nested': {'deep': True}}],
                  remappings=[('chatter', 'py_chatter')], arguments=['--ros-args', '--log-level', 'warn'])
    return LaunchDescription([
        DeclareLaunchArgument('who', default_value='python', description='who is launching'),
        DeclareLaunchArgument('flag', default_value='true', choices=['true', 'false']),
        SetEnvironmentVariable('PY_ENV', 'py'),
        LogInfo(msg=['who: ', who, ' upper: ', Upper(who)]),
        LogInfo(msg=PythonExpression(["'", who, "' + '-expr'"])),
        LogInfo(msg=PathJoinSubstitution([FindPackageShare('demo_nodes_cpp'), 'launch', 'x.py'])),
        LogInfo(msg=['env: ', EnvironmentVariable('PY_ENV'), ' ', EnvironmentVariable('NOPE', default_value='dflt')]),
        LogInfo(msg='flag is true', condition=IfCondition(LaunchConfiguration('flag'))),
        LogInfo(msg='flag is false', condition=UnlessCondition(LaunchConfiguration('flag'))),
        OpaqueFunction(function=opaque, args=['arg1']),
        LogInfo(msg=['after opaque: ', LaunchConfiguration('from_opaque'), ' ', EnvironmentVariable('FROM_OPAQUE')]),
        GroupAction([
            PushROSNamespace('grp'),
            SetParameter('use_sim_time', False),
            talker,
        ]),
        RegisterEventHandler(OnProcessStart(target_action=first, on_start=[LogInfo(msg='first started')])),
        RegisterEventHandler(OnProcessExit(target_action=first, on_exit=on_exit)),
        RegisterEventHandler(OnProcessExit(target_action=first, on_exit=[second])),
        RegisterEventHandler(OnProcessIO(target_action=second,
                                         on_stdout=lambda e: LogInfo(msg='io: ' + e.text.decode().strip()))),
        RegisterEventHandler(OnShutdown(on_shutdown=[LogInfo(msg='shutting down')])),
        first,
        IncludeLaunchDescription(AnyLaunchDescriptionSource([ThisLaunchFileDir(), '/included.launch.xml']),
                                 launch_arguments={'who': who}.items()),
        TimerAction(period=1.0, actions=[LogInfo(msg='timer done')]),
        TimerAction(period=2.5, actions=[EmitEvent(event=Shutdown(reason='done'))]),
    ])
