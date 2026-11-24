from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. Multi-Agent Single-Map WebSocket Bridge (Multiplexed V1 + V2 on Port 4567)
        Node(
            package='autodrive_multiagent',
            executable='multiagent_bridge',
            name='autodrive_multiagent_bridge',
            output='screen',
            parameters=[{'port': 4567}]
        ),
        # 2. Optimal Racing Line Pure Pursuit Controller for Vehicle 1 (Leader / Pole)
        Node(
            package='autodrive_multiagent',
            executable='agent_controller',
            name='controller_f1tenth_1',
            output='screen',
            parameters=[
                {'vehicle_id': 'f1tenth_1'},
                {'initial_pace': 0.65},
                {'pace_step': 0.15},
                {'max_pace': 1.00},
                {'safe_headway_dist_m': 1.30},
                {'emergency_dist_m': 0.65}
            ]
        ),
        # 3. Optimal Racing Line Pure Pursuit Controller for Vehicle 2 (Follower / P2)
        Node(
            package='autodrive_multiagent',
            executable='agent_controller',
            name='controller_f1tenth_2',
            output='screen',
            parameters=[
                {'vehicle_id': 'f1tenth_2'},
                {'initial_pace': 0.60},
                {'pace_step': 0.15},
                {'max_pace': 1.00},
                {'safe_headway_dist_m': 1.30},
                {'emergency_dist_m': 0.65}
            ]
        ),
    ])
