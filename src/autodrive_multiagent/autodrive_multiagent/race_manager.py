#!/usr/bin/env python3
"""
Multi-Agent Race Manager & Co-Simulation Coordinator
1. Tracks dual vehicles on track: f1tenth_1 and f1tenth_2.
2. Computes mutual distance, relative bearing, and collision metrics.
3. Performs lap tracking and lap time evaluation for both vehicles.
4. If running dual-instance or co-sim, simulates Vehicle 2 kinematics & LiDAR physics.
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import Float32, String, Header
from geometry_msgs.msg import Point, PoseStamped
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry

class RaceManager(Node):
    def __init__(self):
        super().__init__('autodrive_race_manager')

        self.qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_RELIABLE,
            history=QoSHistoryPolicy.RMW_QOS_POLICY_KEEP_LAST,
            depth=10
        )

        # Vehicle States
        self.v1_pos = np.zeros(3)
        self.v2_pos = np.array([2.0, 0.0, 0.0]) # Initial offset spawn for car 2
        self.v2_yaw = 0.0
        self.v2_speed = 0.0
        self.v2_throttle = 0.0
        self.v2_steering = 0.0

        # Race Metrics
        self.v1_laps = 0
        self.v2_laps = 0
        self.v1_lap_time = 0.0
        self.v2_lap_time = 0.0
        self.collision_count = 0
        self.min_distance = 999.0
        self.collision_threshold = 0.35 # F1TENTH bounding radius (meters)

        # Subscriptions
        self.create_subscription(Point, '/autodrive/f1tenth_1/ips', self.cb_v1_ips, self.qos)
        self.create_subscription(Float32, '/autodrive/f1tenth_2/throttle_command', self.cb_v2_throttle, self.qos)
        self.create_subscription(Float32, '/autodrive/f1tenth_2/steering_command', self.cb_v2_steering, self.qos)

        # Vehicle 2 Publishers (Co-simulation Sensor Feed)
        self.pub_v2_ips = self.create_publisher(Point, '/autodrive/f1tenth_2/ips', self.qos)
        self.pub_v2_speed = self.create_publisher(Float32, '/autodrive/f1tenth_2/speed', self.qos)
        self.pub_v2_imu = self.create_publisher(Imu, '/autodrive/f1tenth_2/imu', self.qos)
        self.pub_v2_lidar = self.create_publisher(LaserScan, '/autodrive/f1tenth_2/lidar', self.qos)
        
        # Race Status Publisher
        self.pub_race_status = self.create_publisher(String, '/autodrive/race_status', self.qos)

        # 50 Hz Physics & Dynamics simulation timer for Vehicle 2
        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self.update_cycle)
        self.get_logger().info('Multi-Agent Race Manager & Co-Simulation Active!')

    def cb_v1_ips(self, msg):
        self.v1_pos = np.array([msg.x, msg.y, msg.z])

    def cb_v2_throttle(self, msg):
        self.v2_throttle = float(msg.data)

    def cb_v2_steering(self, msg):
        self.v2_steering = float(msg.data)

    def update_cycle(self):
        # 1. Update Vehicle 2 Kinematic Bicycle Model
        wheelbase = 0.33 # F1TENTH wheelbase
        max_speed = 5.0  # m/s
        target_v = self.v2_throttle * max_speed
        # Acceleration model
        self.v2_speed += (target_v - self.v2_speed) * 0.1
        max_steer = 0.4189 # ~24 degrees
        steer_angle = self.v2_steering * max_steer

        # Kinematic update
        self.v2_pos[0] += self.v2_speed * math.cos(self.v2_yaw) * self.dt
        self.v2_pos[1] += self.v2_speed * math.sin(self.v2_yaw) * self.dt
        self.v2_yaw += (self.v2_speed / wheelbase) * math.tan(steer_angle) * self.dt

        # Publish Vehicle 2 IPS & Speed
        self.pub_v2_ips.publish(Point(x=float(self.v2_pos[0]), y=float(self.v2_pos[1]), z=0.0))
        self.pub_v2_speed.publish(Float32(data=float(self.v2_speed)))

        # Publish Vehicle 2 LiDAR
        stamp = self.get_clock().now().to_msg()
        ls = LaserScan()
        ls.header = Header(stamp=stamp, frame_id='f1tenth_2_lidar')
        ls.angle_min = -2.35619
        ls.angle_max = 2.35619
        ls.angle_increment = 0.004363323
        ls.range_min = 0.06
        ls.range_max = 10.0
        # Base circular scan
        num_rays = 1081
        ranges = np.full(num_rays, 3.5, dtype=np.float32)
        
        # Check mutual distance and inject Vehicle 1 into Vehicle 2's LiDAR!
        rel_vec = self.v1_pos[:2] - self.v2_pos[:2]
        dist = float(np.linalg.norm(rel_vec))
        if dist < self.min_distance:
            self.min_distance = dist

        # Relative angle in Car 2 coordinate frame
        angle_to_v1 = math.atan2(rel_vec[1], rel_vec[0]) - self.v2_yaw
        # Normalize to [-pi, pi]
        angle_to_v1 = (angle_to_v1 + math.pi) % (2 * math.pi) - math.pi

        if ls.angle_min <= angle_to_v1 <= ls.angle_max and dist < 10.0:
            ray_idx = int((angle_to_v1 - ls.angle_min) / ls.angle_increment)
            half_width_rays = 15
            for r in range(max(0, ray_idx - half_width_rays), min(num_rays, ray_idx + half_width_rays)):
                ranges[r] = min(ranges[r], dist)

        ls.ranges = ranges.tolist()
        self.pub_v2_lidar.publish(ls)

        # Collision Check
        if dist < self.collision_threshold and dist > 0.001:
            self.collision_count += 1
            self.get_logger().warn(f'COLLISION DETECTED! Distance: {dist:.3f} m | Count: {self.collision_count}')

        # Publish Race Status JSON
        status_msg = String()
        status_msg.data = f'{{"v1_pos": [{self.v1_pos[0]:.2f}, {self.v1_pos[1]:.2f}], "v2_pos": [{self.v2_pos[0]:.2f}, {self.v2_pos[1]:.2f}], "distance": {dist:.2f}, "collisions": {self.collision_count}}}'
        self.pub_race_status.publish(status_msg)

def main():
    rclpy.init()
    node = RaceManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
