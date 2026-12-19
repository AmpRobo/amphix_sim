from math import isfinite

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EqualsSubstitution,
    IfElseSubstitution,
    LaunchConfiguration,
    OrSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    scenarios_share = FindPackageShare('amphix_scenarios')
    scenario = LaunchConfiguration('scenario')
    compact_scene = OrSubstitution(
        EqualsSubstitution(scenario, 'asr_sdm_test.scn'),
        OrSubstitution(EqualsSubstitution(scenario, 'asr_sdm_water.scn'),
                       EqualsSubstitution(scenario, 'asr_sdm_shore.scn')),
    )

    scenario_arg = DeclareLaunchArgument(
        'scenario',
        default_value='bluerov2_tank.scn',
        description='Scenario file name in amphix_scenarios/scenarios'
    )
    simulation_rate_arg = DeclareLaunchArgument('simulation_rate', default_value='100.0')
    window_res_x_arg = DeclareLaunchArgument(
        'window_res_x', default_value=IfElseSubstitution(compact_scene, '960', '1280')
    )
    window_res_y_arg = DeclareLaunchArgument(
        'window_res_y', default_value=IfElseSubstitution(compact_scene, '540', '720')
    )
    asr_sdm_scene = OrSubstitution(compact_scene, EqualsSubstitution(scenario, 'asr_sdm_wreck.scn'))
    rendering_quality_arg = DeclareLaunchArgument(
        'rendering_quality', default_value=IfElseSubstitution(asr_sdm_scene, 'low', 'high')
    )
    head_following = LaunchConfiguration('head_following')
    head_following_arg = DeclareLaunchArgument(
        'head_following', default_value='false', description='Control ASR-SDM with /asr_sdm/cmd_vel'
    )
    gamepad_arg = DeclareLaunchArgument(
        'gamepad', default_value='false', description='Enable ASR-SDM gamepad control'
    )
    gamepad_device_arg = DeclareLaunchArgument(
        'gamepad_device_id', default_value='0', description='SDL game controller device index'
    )

    ballast_arg = DeclareLaunchArgument(
        'ballast_ratio', default_value='auto',
        description='Weight/buoyancy: 1 neutral, <1 floats, >1 sinks, off uses mesh buoyancy. '
                    'auto trims only underwater head following.',
    )

    cb_arg = DeclareLaunchArgument(
        'cb_height', default_value='0.0',
        description='Buoyancy offset along body up (m) on trimmed ASR-SDM housings only.',
    )

    def configure_simulator(context):
        following = IfCondition(head_following).evaluate(context)
        scene = scenario.perform(context)
        water = scene in ('asr_sdm_water.scn', 'asr_sdm_wreck.scn')
        if following and not water and scene not in ('asr_sdm_test.scn', 'asr_sdm_shore.scn'):
            raise RuntimeError('head_following requires an ASR-SDM scene')
        ratio = LaunchConfiguration('ballast_ratio').perform(context)
        if ratio == 'auto':
            ratio = '1.0' if water and following else 'off'
        height = float(LaunchConfiguration('cb_height').perform(context))
        if not isfinite(height):
            raise RuntimeError('cb_height must be finite')
        if ratio == 'off':
            if height != 0:
                raise RuntimeError('cb_height requires ballast_ratio')
            return []
        if not water and scene != 'asr_sdm_shore.scn':
            raise RuntimeError('ballast_ratio requires an ASR-SDM scene with water')
        ratio = float(ratio)
        if not isfinite(ratio) or ratio <= 0:
            raise RuntimeError('ballast_ratio must be finite and positive')
        params = [SetParameter(name='asr_sdm.ballast_ratio', value=ratio)]
        if height != 0:
            params.append(SetParameter(name='asr_sdm.cb_height', value=height))
        return params

    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('amphix_ros_wrapper'), 'launch', 'amphix_simulator.launch.py'
        ])),
        launch_arguments={
            'simulation_data': PathJoinSubstitution([scenarios_share, 'data']),
            'scenario_desc': PathJoinSubstitution([scenarios_share, 'scenarios', scenario]),
            'simulation_rate': LaunchConfiguration('simulation_rate'),
            'window_res_x': LaunchConfiguration('window_res_x'),
            'window_res_y': LaunchConfiguration('window_res_y'),
            'rendering_quality': LaunchConfiguration('rendering_quality'),
        }.items()
    )

    return LaunchDescription([
        scenario_arg,
        simulation_rate_arg,
        window_res_x_arg,
        window_res_y_arg,
        rendering_quality_arg,
        gamepad_arg,
        gamepad_device_arg,
        head_following_arg,
        ballast_arg,
        cb_arg,
        RegisterEventHandler(
            OnProcessExit(
                target_action=lambda action: (
                    isinstance(action, Node)
                    and action.node_package == 'amphix_ros_wrapper'
                    and action.node_executable == 'amphix_simulator'
                ),
                on_exit=[EmitEvent(event=Shutdown(reason='Simulator exited'))],
            ),
            condition=IfCondition(OrSubstitution(LaunchConfiguration('gamepad'), head_following)),
        ),
        GroupAction(actions=[OpaqueFunction(function=configure_simulator), simulator]),
        Node(
            package='amphix_scenarios',
            executable='asr_sdm_head_following',
            parameters=[{'use_sim_time': True}],
            namespace='asr_sdm',
            condition=IfCondition(head_following),
            output='screen',
            on_exit=[EmitEvent(event=Shutdown(reason='Head-following controller exited'))],
        ),
        Node(
            package='joy',
            executable='game_controller_node',
            namespace='asr_sdm',
            parameters=[{
                'device_id': ParameterValue(LaunchConfiguration('gamepad_device_id'), value_type=int),
                'deadzone': 0.08,
                'autorepeat_rate': 20.0,
            }],
            condition=IfCondition(LaunchConfiguration('gamepad')),
            output='screen',
        ),
        Node(
            package='amphix_scenarios',
            executable='asr_sdm_gamepad',
            parameters=[{'head_following': ParameterValue(head_following, value_type=bool),
                         'use_sim_time': True}],
            namespace='asr_sdm',
            condition=IfCondition(LaunchConfiguration('gamepad')),
            output='screen',
        ),
    ])
