"""Launch API added in Lyrical, from a Python launch file."""
from launch import LaunchDescription
from launch.actions import (DeclareBooleanLaunchArgument, DeclareLaunchArgument, ForEach, ForLoop, GroupAction,
                            IncludeLaunchDescription, Log, LogDebug, LogError, LogInfo, LogWarning,
                            ReplaceEnvironmentVariables, SetEnvironmentVariable, TimerAction)
from launch.substitutions import (EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution,
                                  StringJoinSubstitution, ThisLaunchFile, ThisLaunchFileDir)


def each(id: int, name: str = 'nobody'):
    return [LogInfo(msg=f"robot '{name}' id={id}")]


def generate_launch_description():
    return LaunchDescription([
        DeclareBooleanLaunchArgument('flag', default_value=True, description='a flag'),
        DeclareLaunchArgument('robots', default_value="{name: 'robotA', id: 1};{id: 2}"),
        Log(msg=['flag ', LaunchConfiguration('flag')], level='warning'),
        LogInfo(msg='info'), LogWarning(msg='warning'), LogError(msg='error'), LogDebug(msg='debug'),
        LogInfo(msg=StringJoinSubstitution(['a', LaunchConfiguration('flag'), ['b', 'c']], delimiter='-')),
        ForEach(LaunchConfiguration('robots'), function=each),
        ForLoop('3', function=lambda i: [LogInfo(msg=['i=', str(i)])]),
        SetEnvironmentVariable('LISTENER_ENV', 'before'),
        TimerAction(period=0.3, actions=[LogInfo(msg=['timer ', EnvironmentVariable('LISTENER_ENV')])]),
        SetEnvironmentVariable('LISTENER_ENV', 'after'),
        GroupAction([ReplaceEnvironmentVariables({'ONLY': 'one'}),
                     LogInfo(msg=[EnvironmentVariable('ONLY'), EnvironmentVariable('HOME', default_value=' none')])]),
        IncludeLaunchDescription(PathJoinSubstitution([ThisLaunchFileDir(), 'sub', 'where.launch.xml'])),
        LogInfo(msg=['back in ', ThisLaunchFile()]),
    ])
