from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Turtlesim node
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            name='turtlesim',
            output='screen'
        ),
        
        # Circular path publisher node
        Node(
            package='path_publisher',
            executable='circular_path_publisher_node',
            name='circular_path_publisher',
            output='screen',
            parameters=[{
                'center_x': 5.5,
                'center_y': 5.5,
                'radius': 3.0,
                'num_points': 100,
                'frame_id': 'map',
                'publish_rate': 30.0,
            }]
        ),
        
        # Pure Pursuit controller node
        Node(
            package='pure_pursuit_controller',
            executable='pure_pursuit_controller_node',
            name='pure_pursuit_controller',
            output='screen',
            parameters=[{
                'lookahead_distance': 1.0,
                'min_lookahead_distance': 0.5,
                'max_lookahead_distance': 2.0,
                'lookahead_gain': 0.5,
                'max_linear_vel': 2.0,
                'min_linear_vel': 0.5,
                'max_angular_vel': 2.0,
                'goal_tolerance': 0.1,
                'wheelbase': 0.1,
                'use_adaptive_lookahead': True,
            }]
        ),
        
        # Turtle tracker node
        Node(
            package='turtle_tracker',
            executable='turtle_tracker_node',
            name='turtle_tracker',
            output='screen'
        )
    ])
