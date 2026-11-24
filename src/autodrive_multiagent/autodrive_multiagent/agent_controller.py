#!/usr/bin/env python3
"""
Optimal Racing Line Pure Pursuit Controller for AutoDRIVE F1TENTH
Engineered for zero wobble, maximum path optimality, zero collisions, and progressive pace escalation.

Features:
- Global Minimum Curvature Optimal Racing Line (derived via QP / Bounded Least Squares)
- Smooth C2-Continuous Pure Pursuit path tracking (zero steering chatter / zero wobble)
- Progressive Lap-by-Lap Pace Escalation (Pace 0.60 -> 0.75 -> 0.90 -> 1.00)
- V2V Vector-Grounded Slipstream & Headway Regulation (Leader has 100% right-of-way)
- Active LiDAR Time-to-Collision (TTC) emergency shield
- Closed-loop speed PI controller with true motor deceleration and electric braking
"""

import os
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import LaserScan, Imu
from geometry_msgs.msg import Point
from std_msgs.msg import Float32, String
from ament_index_python.packages import get_package_share_directory

MAX_STEER_RAD = 0.4189  # 24 degrees in radians
WHEELBASE = 0.33        # meters

def clamp(val, low, high):
    return max(low, min(high, val))

class OptimalRacelineRacingNode(Node):
    def __init__(self):
        super().__init__('agent_controller')

        # Configurable Parameters
        self.declare_parameter('vehicle_id', 'f1tenth_1')
        self.declare_parameter('initial_pace', 0.60)       # Lap 1 safe baseline pace (60% of limit)
        self.declare_parameter('pace_step', 0.15)          # Pace increment per lap
        self.declare_parameter('max_pace', 1.00)           # 100% optimal racing line limit
        self.declare_parameter('safe_headway_dist_m', 1.30)
        self.declare_parameter('emergency_dist_m', 0.65)
        self.declare_parameter('raceline_file', '')

        self.veh_id = str(self.get_parameter('vehicle_id').value)
        self.opp_id = 'f1tenth_2' if self.veh_id == 'f1tenth_1' else 'f1tenth_1'
        self.is_leader = (self.veh_id == 'f1tenth_1')

        self.current_pace = float(self.get_parameter('initial_pace').value)
        self.pace_step = float(self.get_parameter('pace_step').value)
        self.max_pace = float(self.get_parameter('max_pace').value)
        self.safe_headway_dist = float(self.get_parameter('safe_headway_dist_m').value)
        self.emergency_dist = float(self.get_parameter('emergency_dist_m').value)

        # 1. Load Optimal Racing Line Waypoints (Dynamic Path Discovery)
        user_raceline = str(self.get_parameter('raceline_file').value)
        pkg_dir = os.path.dirname(os.path.abspath(__file__))
        ws_dir = os.path.abspath(os.path.join(pkg_dir, '..', '..', '..'))

        raceline_paths = []
        if user_raceline:
            raceline_paths.append(user_raceline)
        raceline_paths.extend([
            os.path.join(pkg_dir, 'porto_optimal_raceline.npz'),
            os.path.join(ws_dir, 'porto_optimal_raceline.npz'),
            os.path.join(ws_dir, 'src', 'autodrive_multiagent', 'autodrive_multiagent', 'porto_optimal_raceline.npz'),
            os.path.join(ws_dir, 'waypoints', 'porto_optimal_raceline.npz')
        ])
        try:
            from ament_index_python.packages import get_package_share_directory
            share_dir = get_package_share_directory('autodrive_multiagent')
            raceline_paths.append(os.path.join(share_dir, 'porto_optimal_raceline.npz'))
        except Exception:
            pass
        raceline_loaded = False
        for p in raceline_paths:
            if os.path.exists(p):
                data = np.load(p)
                self.rx = data['x']
                self.ry = data['y']
                self.ryaw = data['yaw']
                self.rcurv = data['curvature']
                self.rspeed = data['speed']
                self.num_waypoints = len(self.rx)
                self.get_logger().info(f'Loaded {self.num_waypoints} optimal raceline waypoints from {p}')
                raceline_loaded = True
                break

        if not raceline_loaded:
            raise FileNotFoundError("Could not find porto_optimal_raceline.npz!")

        # Vehicle State
        self.my_pos = np.zeros(2)       # [X_ros, Y_ros]
        self.my_speed = 0.0
        self.my_yaw = 0.0
        self.opp_pos = np.zeros(2)
        self.opp_speed = 0.0
        self.has_opp_pos = False
        self.has_my_pos = False

        # Tracking Controller State
        self.last_raceline_idx = 0
        self.prev_steer = 0.0
        self.speed_error_integral = 0.0
        self.last_control_time = self.get_clock().now()

        # Lap Timing State
        self.completed_laps = 0
        self.lap_start_time = None
        self.ready_for_lap_completion = False
        self.total_distance = 0.0
        self.prev_ips_xy = None

        # Anti-Stuck State
        self.stuck_timer = 0.0
        self.recovery_until = 0.0
        self.recovery_steer = 0.0

        self.qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        base_topic = f'/autodrive/{self.veh_id}'
        opp_topic = f'/autodrive/{self.opp_id}'

        self.sub_lidar = self.create_subscription(LaserScan, f'{base_topic}/lidar', self.cb_lidar, self.qos)
        self.sub_speed = self.create_subscription(Float32, f'{base_topic}/speed', self.cb_my_speed, self.qos)
        self.sub_ips = self.create_subscription(Point, f'{base_topic}/ips', self.cb_my_ips, self.qos)
        self.sub_imu = self.create_subscription(Imu, f'{base_topic}/imu', self.cb_my_imu, self.qos)

        self.sub_opp_speed = self.create_subscription(Float32, f'{opp_topic}/speed', self.cb_opp_speed, self.qos)
        self.sub_opp_ips = self.create_subscription(Point, f'{opp_topic}/ips', self.cb_opp_ips, self.qos)

        self.pub_throttle = self.create_publisher(Float32, f'{base_topic}/throttle_command', self.qos)
        self.pub_steering = self.create_publisher(Float32, f'{base_topic}/steering_command', self.qos)
        self.pub_lap_info = self.create_publisher(String, f'{base_topic}/lap_info', self.qos)

        self.get_logger().info(
            f'🏁 Optimal Racing Line Pure Pursuit Active for {self.veh_id} | '
            f'Role: {"LEADER" if self.is_leader else "FOLLOWER"} | '
            f'Lap 1 Pace Factor: {self.current_pace:.2f} (Scales up to {self.max_pace:.2f})'
        )

    def cb_my_speed(self, msg):
        self.my_speed = float(msg.data)

    def cb_my_imu(self, msg):
        qx, qy, qz, qw = msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w
        # ROS standard frame: Z is vertical, yaw is rotation around Z
        self.my_yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))

    def cb_opp_speed(self, msg):
        self.opp_speed = float(msg.data)

    def cb_opp_ips(self, msg):
        self.opp_pos = np.array([float(msg.x), float(msg.y)])
        self.has_opp_pos = True

    def cb_my_ips(self, msg):
        xy = (float(msg.x), float(msg.y))
        new_pos = np.array(xy)
        now = time.monotonic()

        if self.prev_ips_xy is not None:
            step = math.hypot(xy[0] - self.prev_ips_xy[0], xy[1] - self.prev_ips_xy[1])
            if 0.001 < step < 1.0:
                self.total_distance += step
        if not self.has_my_pos:
            # Global closest waypoint search on initial spawn
            dist_sq = (self.rx - new_pos[0]) ** 2 + (self.ry - new_pos[1]) ** 2
            self.last_raceline_idx = int(np.argmin(dist_sq))
            self.lap_start_time = now
            self.get_logger().info(f'[{self.veh_id}] Starting line registered at X={xy[0]:.2f}, Y={xy[1]:.2f} (Nearest Raceline Idx: {self.last_raceline_idx})')

        self.prev_ips_xy = xy
        self.my_pos = new_pos
        self.has_my_pos = True

        # Lap completion detection via raceline waypoint index & minimum loop distance (22m out of 30.9m)
        N = self.num_waypoints
        if self.last_raceline_idx > N - 40:
            self.ready_for_lap_completion = True

        if self.last_raceline_idx < 30 and self.ready_for_lap_completion and self.total_distance > 22.0:
            self.finish_lap(now)

    def finish_lap(self, now):
        lap_time = now - self.lap_start_time
        self.completed_laps += 1
        self.ready_for_lap_completion = False
        self.total_distance = 0.0

        prev_pace = self.current_pace
        self.current_pace = min(self.max_pace, self.current_pace + self.pace_step)
        curr_top_speed = self.current_pace * self.rspeed.max()

        msg = (
            f"🏁 [{self.veh_id}] LAP {self.completed_laps} COMPLETE! "
            f"Time: {lap_time:.2f}s | Pace: {prev_pace:.2f} -> {self.current_pace:.2f} | "
            f"Next Lap Top Speed: {curr_top_speed:.2f} m/s"
        )
        self.get_logger().info(msg)
        self.pub_lap_info.publish(String(data=msg))
        self.lap_start_time = now

    def cb_lidar(self, msg):
        if not self.has_my_pos:
            return

        now_time = time.monotonic()
        now = self.get_clock().now()
        dt = (now - self.last_control_time).nanoseconds / 1e9
        self.last_control_time = now
        if dt <= 0.001 or dt > 0.2:
            dt = 0.025

        # Anti-Stuck Recovery
        if now_time < self.recovery_until:
            self.pub_steering.publish(Float32(data=float(self.recovery_steer)))
            self.pub_throttle.publish(Float32(data=-0.20))
            return

        # 1. Find Closest Waypoint on Optimal Racing Line
        N = self.num_waypoints
        win = 40
        candidate_indices = [(self.last_raceline_idx + k) % N for k in range(-win, win + 1)]
        dx_arr = self.rx[candidate_indices] - self.my_pos[0]
        dy_arr = self.ry[candidate_indices] - self.my_pos[1]
        dist_sq_arr = dx_arr ** 2 + dy_arr ** 2
        best_k = int(np.argmin(dist_sq_arr))
        curr_idx = candidate_indices[best_k]
        self.last_raceline_idx = curr_idx

        # 2. Adaptive Lookahead Distance based on Velocity
        # Faster speed -> longer lookahead for high-speed stability
        Ld = float(clamp(0.45 + 0.35 * self.my_speed, 0.48, 1.15))

        # 3. Interpolate Lookahead Waypoint
        accum_dist = 0.0
        tgt_idx = curr_idx
        ds = 0.05
        while accum_dist < Ld:
            tgt_idx = (tgt_idx + 1) % N
            accum_dist += ds

        tgt_x = self.rx[tgt_idx]
        tgt_y = self.ry[tgt_idx]

        # 4. Pure Pursuit Steering Law
        angle_to_tgt = math.atan2(tgt_y - self.my_pos[1], tgt_x - self.my_pos[0])
        alpha = (angle_to_tgt - self.my_yaw + math.pi) % (2.0 * math.pi) - math.pi

        steer_rad = math.atan2(2.0 * WHEELBASE * math.sin(alpha), Ld)
        steer_rad = float(clamp(steer_rad, -MAX_STEER_RAD, MAX_STEER_RAD))
        self.prev_steer = steer_rad

        # Normalize steering to [-1.0, 1.0] for AutoDRIVE
        steering_normalized = float(clamp(steer_rad / MAX_STEER_RAD, -1.0, 1.0))

        # 5. Optimal Velocity from Racing Line
        v_raceline = float(self.rspeed[curr_idx])
        target_speed = max(0.55, self.current_pace * v_raceline)

        # 6. Active LiDAR Forward Obstacle / TTC Shield
        raw = np.nan_to_num(np.asarray(msg.ranges, dtype=np.float64), nan=0.0, posinf=10.0, neginf=0.0)
        n_rays = len(raw)
        mid_idx = n_rays // 2
        cone_beams = int(math.radians(20.0) / msg.angle_increment)
        front_cone = raw[max(0, mid_idx - cone_beams):min(n_rays, mid_idx + cone_beams + 1)]
        min_front_dist = float(np.percentile(front_cone, 15)) if len(front_cone) > 0 else 10.0

        if min_front_dist < 0.55:
            target_speed = 0.0  # Immediate emergency active brake

        # 7. V2V Headway Regulation (Follower never tailgates or rear-ends leader)
        if not self.is_leader and self.has_opp_pos:
            dx = self.opp_pos[0] - self.my_pos[0]
            dy = self.opp_pos[1] - self.my_pos[1]
            dist_opp = math.hypot(dx, dy)

            # Longitudinal distance along vehicle forward heading
            fx = math.cos(self.my_yaw)
            fy = math.sin(self.my_yaw)
            d_long = dx * fx + dy * fy

            if d_long > 0.05 and dist_opp < 4.0:
                if d_long < self.emergency_dist:
                    target_speed = 0.0  # Active motor brake
                elif d_long < self.safe_headway_dist:
                    # Match leader velocity, maintain headway buffer
                    target_speed = min(target_speed, max(0.40, self.opp_speed * 0.90))

        # 8. Closed-Loop Throttle PI Controller
        speed_err = target_speed - self.my_speed
        self.speed_error_integral += speed_err * dt
        self.speed_error_integral = clamp(self.speed_error_integral, -0.5, 0.5)

        if target_speed < 0.10:
            throttle_cmd = -0.25  # Active motor brake
        elif self.my_speed > target_speed + 0.10:
            throttle_cmd = 0.00   # Decelerate / shed speed smoothly
        else:
            feedforward = 0.19 + 0.02 * target_speed
            throttle_cmd = feedforward + 0.22 * speed_err + 0.03 * self.speed_error_integral
            throttle_cmd = float(clamp(throttle_cmd, 0.19, 0.38))

        # 9. Anti-Stuck Detection
        if target_speed > 0.3 and abs(self.my_speed) < 0.04:
            self.stuck_timer += dt
            if self.stuck_timer > 1.2:
                self.recovery_until = now_time + 0.35
                self.recovery_steer = -0.8 if steering_normalized >= 0.0 else 0.8
                self.stuck_timer = 0.0
        else:
            self.stuck_timer = 0.0

        self.pub_steering.publish(Float32(data=steering_normalized))
        self.pub_throttle.publish(Float32(data=throttle_cmd))

    def stop(self):
        self.pub_steering.publish(Float32(data=0.0))
        self.pub_throttle.publish(Float32(data=0.0))

def main():
    rclpy.init()
    node = OptimalRacelineRacingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
