from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # Launch arguments
    lookahead_distance_arg = DeclareLaunchArgument(
        'lookahead_distance',
        default_value='1.0',
        description='Lookahead distance (m)'
    )
    
    min_lookahead_distance_arg = DeclareLaunchArgument(
        'min_lookahead_distance',
        default_value='0.5',
        description='Minimum lookahead distance (m)'
    )
    
    max_lookahead_distance_arg = DeclareLaunchArgument(
        'max_lookahead_distance',
        default_value='2.0',
        description='Maximum lookahead distance (m)'
    )
    
    lookahead_gain_arg = DeclareLaunchArgument(
        'lookahead_gain',
        default_value='0.5',
        description='Lookahead gain for adaptive lookahead'
    )
    
    max_linear_vel_arg = DeclareLaunchArgument(
        'max_linear_vel',
        default_value='2.0',
        description='Maximum linear velocity (m/s)'
    )
    
    min_linear_vel_arg = DeclareLaunchArgument(
        'min_linear_vel',
        default_value='0.5',
        description='Minimum linear velocity (m/s)'
    )
    
    max_angular_vel_arg = DeclareLaunchArgument(
        'max_angular_vel',
        default_value='2.0',
        description='Maximum angular velocity (rad/s)'
    )
    
    goal_tolerance_arg = DeclareLaunchArgument(
        'goal_tolerance',
        default_value='0.1',
        description='Goal reached tolerance (m)'
    )
    
    wheelbase_arg = DeclareLaunchArgument(
        'wheelbase',
        default_value='0.1',
        description='Vehicle wheelbase (m)'
    )
    
    use_adaptive_lookahead_arg = DeclareLaunchArgument(
        'use_adaptive_lookahead',
        default_value='true',
        description='Use adaptive lookahead distance'
    )
    
    # Node
    pure_pursuit_controller_node = Node(
        package='pure_pursuit_controller',
        executable='pure_pursuit_controller_node',
        name='pure_pursuit_controller',
        output='screen',
        parameters=[{
            'lookahead_distance': LaunchConfiguration('lookahead_distance'),
            'min_lookahead_distance': LaunchConfiguration('min_lookahead_distance'),
            'max_lookahead_distance': LaunchConfiguration('max_lookahead_distance'),
            'lookahead_gain': LaunchConfiguration('lookahead_gain'),
            'max_linear_vel': LaunchConfiguration('max_linear_vel'),
            'min_linear_vel': LaunchConfiguration('min_linear_vel'),
            'max_angular_vel': LaunchConfiguration('max_angular_vel'),
            'goal_tolerance': LaunchConfiguration('goal_tolerance'),
            'wheelbase': LaunchConfiguration('wheelbase'),
            'use_adaptive_lookahead': LaunchConfiguration('use_adaptive_lookahead'),
        }]
    )
    
    return LaunchDescription([
        lookahead_distance_arg,
        min_lookahead_distance_arg,
        max_lookahead_distance_arg,
        lookahead_gain_arg,
        max_linear_vel_arg,
        min_linear_vel_arg,
        max_angular_vel_arg,
        goal_tolerance_arg,
        wheelbase_arg,
        use_adaptive_lookahead_arg,
        pure_pursuit_controller_node
    ])
