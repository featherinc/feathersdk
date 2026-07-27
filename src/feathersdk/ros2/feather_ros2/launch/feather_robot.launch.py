from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch.actions import EmitEvent, RegisterEventHandler
from launch_ros.events.lifecycle import ChangeState, matches_node_name
import lifecycle_msgs.msg


def generate_launch_description():
    config_path_arg = DeclareLaunchArgument(
        'config_path',
        description='Absolute path to the FeatherRobotConfig Python file.',
    )
    namespace_arg = DeclareLaunchArgument(
        'namespace', default_value='feather',
        description='ROS 2 namespace for all topics and services.',
    )
    telemetry_rate_arg = DeclareLaunchArgument(
        'telemetry_rate_hz', default_value='100.0',
        description='Motor telemetry publish rate in Hz.',
    )
    connect_timeout_arg = DeclareLaunchArgument(
        'connect_timeout', default_value='120.0',
        description='Seconds to wait for FeatherServer to become ready.',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
    )

    feather_node = LifecycleNode(
        package='feather_ros2',
        executable='feather_robot_node',
        name='feather_robot_node',
        namespace=LaunchConfiguration('namespace'),
        parameters=[{
            'config_path':       LaunchConfiguration('config_path'),
            'telemetry_rate_hz': LaunchConfiguration('telemetry_rate_hz'),
            'connect_timeout':   LaunchConfiguration('connect_timeout'),
            'use_sim_time':      LaunchConfiguration('use_sim_time'),
        }],
        output='screen',
    )

    # Auto-transition: unconfigured → configured → active on startup
    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=lambda action: action is feather_node,
            transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
        )
    )
    activate_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=feather_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=lambda action: action is feather_node,
                        transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )

    return LaunchDescription([
        config_path_arg,
        namespace_arg,
        telemetry_rate_arg,
        connect_timeout_arg,
        use_sim_time_arg,
        feather_node,
        configure_event,
        activate_event,
    ])
