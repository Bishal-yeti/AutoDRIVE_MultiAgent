#!/usr/bin/env python3
import threading
import numpy as np
import base64
import math
import time
from io import BytesIO
from PIL import Image

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import tf2_ros
from std_msgs.msg import Float32, Int32, Header, String
from geometry_msgs.msg import Point, TransformStamped
from sensor_msgs.msg import JointState, Imu, LaserScan, Image as ROSImage
from tf_transformations import quaternion_from_euler
from cv_bridge import CvBridge

import socketio
from gevent import pywsgi
import gevent
from geventwebsocket.handler import WebSocketHandler

class VehicleState:
    def __init__(self, veh_id, prefix):
        self.veh_id = veh_id
        self.prefix = prefix
        self.throttle_cmd = 0.0
        self.steering_cmd = 0.0
        self.throttle_actual = 0.0
        self.steering_actual = 0.0
        self.speed = 0.0
        self.position = np.zeros(3)
        self.orientation = np.array([0.0, 0.0, 0.0, 1.0])
        self.yaw = 0.0
        self.connected = False

class MultiAgentBridge(Node):
    def __init__(self):
        super().__init__('autodrive_multiagent_bridge')

        self.cv_bridge = CvBridge()
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.v1 = VehicleState('f1tenth_1', 'V1')
        self.v2 = VehicleState('f1tenth_2', 'V2')

        # V1 Publishers
        self.pub_v1_lidar = self.create_publisher(LaserScan, '/autodrive/f1tenth_1/lidar', self.qos)
        self.pub_v1_imu = self.create_publisher(Imu, '/autodrive/f1tenth_1/imu', self.qos)
        self.pub_v1_ips = self.create_publisher(Point, '/autodrive/f1tenth_1/ips', self.qos)
        self.pub_v1_speed = self.create_publisher(Float32, '/autodrive/f1tenth_1/speed', self.qos)
        self.pub_v1_throttle = self.create_publisher(Float32, '/autodrive/f1tenth_1/throttle', self.qos)
        self.pub_v1_steering = self.create_publisher(Float32, '/autodrive/f1tenth_1/steering', self.qos)
        self.pub_v1_left_encoder = self.create_publisher(JointState, '/autodrive/f1tenth_1/left_encoder', self.qos)
        self.pub_v1_right_encoder = self.create_publisher(JointState, '/autodrive/f1tenth_1/right_encoder', self.qos)
        self.pub_v1_camera = self.create_publisher(ROSImage, '/autodrive/f1tenth_1/front_camera', self.qos)

        # V2 Publishers
        self.pub_v2_lidar = self.create_publisher(LaserScan, '/autodrive/f1tenth_2/lidar', self.qos)
        self.pub_v2_imu = self.create_publisher(Imu, '/autodrive/f1tenth_2/imu', self.qos)
        self.pub_v2_ips = self.create_publisher(Point, '/autodrive/f1tenth_2/ips', self.qos)
        self.pub_v2_speed = self.create_publisher(Float32, '/autodrive/f1tenth_2/speed', self.qos)
        self.pub_v2_throttle = self.create_publisher(Float32, '/autodrive/f1tenth_2/throttle', self.qos)
        self.pub_v2_steering = self.create_publisher(Float32, '/autodrive/f1tenth_2/steering', self.qos)
        self.pub_v2_left_encoder = self.create_publisher(JointState, '/autodrive/f1tenth_2/left_encoder', self.qos)
        self.pub_v2_right_encoder = self.create_publisher(JointState, '/autodrive/f1tenth_2/right_encoder', self.qos)
        self.pub_v2_camera = self.create_publisher(ROSImage, '/autodrive/f1tenth_2/front_camera', self.qos)

        # Race status publisher
        self.pub_race_status = self.create_publisher(String, '/autodrive/race_status', self.qos)

        # Subscribers
        self.create_subscription(Float32, '/autodrive/f1tenth_1/throttle_command', self.cb_v1_th, self.qos)
        self.create_subscription(Float32, '/autodrive/f1tenth_1/steering_command', self.cb_v1_st, self.qos)
        self.create_subscription(Float32, '/autodrive/f1tenth_2/throttle_command', self.cb_v2_th, self.qos)
        self.create_subscription(Float32, '/autodrive/f1tenth_2/steering_command', self.cb_v2_st, self.qos)

        # Periodic race status & collision check timer (50 Hz)
        self.dt = 0.02
        self.create_timer(self.dt, self.timer_race_update)
        self.collision_count = 0

        self.get_logger().info('Single-Map Multi-Agent AutoDRIVE Bridge Active on port 4567!')

    def cb_v1_th(self, msg):
        self.v1.throttle_cmd = float(np.clip(msg.data, -1.0, 1.0))

    def cb_v1_st(self, msg):
        self.v1.steering_cmd = float(np.clip(msg.data, -1.0, 1.0))

    def cb_v2_th(self, msg):
        self.v2.throttle_cmd = float(np.clip(msg.data, -1.0, 1.0))

    def cb_v2_st(self, msg):
        self.v2.steering_cmd = float(np.clip(msg.data, -1.0, 1.0))

    def timer_race_update(self):
        rel = np.array([self.v1.position[0] - self.v2.position[0], self.v1.position[1] - self.v2.position[1]])
        dist = float(np.linalg.norm(rel))

        # Check collision threshold (approx 0.35m bounding radius)
        if dist < 0.35 and dist > 0.001 and (self.v1.speed > 0.1 or self.v2.speed > 0.1):
            self.collision_count += 1

        # Publish race status JSON
        status = String()
        status.data = (
            f'{{"v1_connected": {str(self.v1.connected).lower()}, '
            f'"v2_connected": {str(self.v2.connected).lower()}, '
            f'"v1_pos": [{self.v1.position[0]:.2f}, {self.v1.position[1]:.2f}], '
            f'"v2_pos": [{self.v2.position[0]:.2f}, {self.v2.position[1]:.2f}], '
            f'"distance": {dist:.2f}, '
            f'"v1_speed": {self.v1.speed:.2f}, '
            f'"v2_speed": {self.v2.speed:.2f}, '
            f'"collisions": {self.collision_count}}}'
        )
        self.pub_race_status.publish(status)

    def process_telemetry(self, data):
        stamp = self.get_clock().now().to_msg()
        
        # Check Vehicle 1
        if "V1 Throttle" in data:
            self.v1.connected = True
            self.v1.throttle_actual = float(data["V1 Throttle"])
            self.v1.steering_actual = float(data["V1 Steering"])
            self.pub_v1_throttle.publish(Float32(data=self.v1.throttle_actual))
            self.pub_v1_steering.publish(Float32(data=self.v1.steering_actual))

        if "V1 Position" in data:
            self.v1.position = np.fromstring(data["V1 Position"], dtype=float, sep=' ')
            self.pub_v1_ips.publish(Point(x=self.v1.position[0], y=self.v1.position[1], z=self.v1.position[2]))

        if "V1 Speed" in data:
            self.v1.speed = float(data["V1 Speed"])
            self.pub_v1_speed.publish(Float32(data=self.v1.speed))

        if "V1 Orientation Quaternion" in data:
            self.v1.orientation = np.fromstring(data["V1 Orientation Quaternion"], dtype=float, sep=' ')
            ang_vel = np.fromstring(data.get("V1 Angular Velocity", "0 0 0"), dtype=float, sep=' ')
            lin_acc = np.fromstring(data.get("V1 Linear Acceleration", "0 0 0"), dtype=float, sep=' ')
            imu_msg = Imu()
            imu_msg.header = Header(stamp=stamp, frame_id='f1tenth_1_imu')
            imu_msg.orientation.x, imu_msg.orientation.y, imu_msg.orientation.z, imu_msg.orientation.w = self.v1.orientation
            imu_msg.angular_velocity.x, imu_msg.angular_velocity.y, imu_msg.angular_velocity.z = ang_vel
            imu_msg.linear_acceleration.x, imu_msg.linear_acceleration.y, imu_msg.linear_acceleration.z = lin_acc
            self.pub_v1_imu.publish(imu_msg)
            self.broadcast_tf("f1tenth_1", "map", self.v1.position, self.v1.orientation, stamp)

        if "V1 LIDAR Range Array" in data:
            ranges = np.fromstring(data["V1 LIDAR Range Array"], dtype=float, sep=' ')
            ls = LaserScan()
            ls.header = Header(stamp=stamp, frame_id='f1tenth_1_lidar')
            ls.angle_min = -2.35619
            ls.angle_max = 2.35619
            ls.angle_increment = 0.004363323
            ls.scan_time = 0.025
            ls.range_min = 0.06
            ls.range_max = 10.0
            ls.ranges = ranges.tolist()
            self.pub_v1_lidar.publish(ls)

        if "V1 Front Camera Image" in data:
            try:
                img_data = base64.b64decode(data["V1 Front Camera Image"])
                img = Image.open(BytesIO(img_data)).convert('RGB')
                ros_img = self.cv_bridge.cv2_to_imgmsg(np.array(img), encoding='rgb8')
                ros_img.header = Header(stamp=stamp, frame_id='f1tenth_1_camera')
                self.pub_v1_camera.publish(ros_img)
            except Exception:
                pass

        # Check Vehicle 2
        if "V2 Throttle" in data:
            self.v2.connected = True
            self.v2.throttle_actual = float(data["V2 Throttle"])
            self.v2.steering_actual = float(data["V2 Steering"])
            self.pub_v2_throttle.publish(Float32(data=self.v2.throttle_actual))
            self.pub_v2_steering.publish(Float32(data=self.v2.steering_actual))

        if "V2 Position" in data:
            self.v2.position = np.fromstring(data["V2 Position"], dtype=float, sep=' ')
            self.pub_v2_ips.publish(Point(x=self.v2.position[0], y=self.v2.position[1], z=self.v2.position[2]))

        if "V2 Speed" in data:
            self.v2.speed = float(data["V2 Speed"])
            self.pub_v2_speed.publish(Float32(data=self.v2.speed))

        if "V2 Orientation Quaternion" in data:
            self.v2.orientation = np.fromstring(data["V2 Orientation Quaternion"], dtype=float, sep=' ')
            ang_vel = np.fromstring(data.get("V2 Angular Velocity", "0 0 0"), dtype=float, sep=' ')
            lin_acc = np.fromstring(data.get("V2 Linear Acceleration", "0 0 0"), dtype=float, sep=' ')
            imu_msg = Imu()
            imu_msg.header = Header(stamp=stamp, frame_id='f1tenth_2_imu')
            imu_msg.orientation.x, imu_msg.orientation.y, imu_msg.orientation.z, imu_msg.orientation.w = self.v2.orientation
            imu_msg.angular_velocity.x, imu_msg.angular_velocity.y, imu_msg.angular_velocity.z = ang_vel
            imu_msg.linear_acceleration.x, imu_msg.linear_acceleration.y, imu_msg.linear_acceleration.z = lin_acc
            self.pub_v2_imu.publish(imu_msg)
            self.broadcast_tf("f1tenth_2", "map", self.v2.position, self.v2.orientation, stamp)

        if "V2 LIDAR Range Array" in data:
            ranges = np.fromstring(data["V2 LIDAR Range Array"], dtype=float, sep=' ')
            ls = LaserScan()
            ls.header = Header(stamp=stamp, frame_id='f1tenth_2_lidar')
            ls.angle_min = -2.35619
            ls.angle_max = 2.35619
            ls.angle_increment = 0.004363323
            ls.scan_time = 0.025
            ls.range_min = 0.06
            ls.range_max = 10.0
            ls.ranges = ranges.tolist()
            self.pub_v2_lidar.publish(ls)

        if "V2 Front Camera Image" in data:
            try:
                img_data = base64.b64decode(data["V2 Front Camera Image"])
                img = Image.open(BytesIO(img_data)).convert('RGB')
                ros_img = self.cv_bridge.cv2_to_imgmsg(np.array(img), encoding='rgb8')
                ros_img.header = Header(stamp=stamp, frame_id='f1tenth_2_camera')
                self.pub_v2_camera.publish(ros_img)
            except Exception:
                pass

    def broadcast_tf(self, child_frame, parent_frame, pos, quat, stamp):
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = parent_frame
        tf.child_frame_id = child_frame
        tf.transform.translation.x = float(pos[0])
        tf.transform.translation.y = float(pos[1])
        tf.transform.translation.z = float(pos[2])
        tf.transform.rotation.x = float(quat[0])
        tf.transform.rotation.y = float(quat[1])
        tf.transform.rotation.z = float(quat[2])
        tf.transform.rotation.w = float(quat[3])
        self.tf_broadcaster.sendTransform(tf)

def main():
    rclpy.init()
    node = MultiAgentBridge()

    sio = socketio.Server(async_mode='gevent')

    @sio.on('connect')
    def connect(sid, environ):
        node.get_logger().info('AutoDRIVE Multi-Agent Simulator Connected on port 4567!')
        node.v1.connected = True

    @sio.on('disconnect')
    def disconnect(sid):
        node.get_logger().info('AutoDRIVE Multi-Agent Simulator Disconnected!')
        node.v1.connected = False
        node.v2.connected = False

    @sio.on('Bridge')
    def bridge(sid, data):
        if data:
            node.process_telemetry(data)
            # Response payload for BOTH vehicles in the same simulator
            payload = {
                'V1 Throttle': str(node.v1.throttle_cmd),
                'V1 Steering': str(node.v1.steering_cmd),
                'V2 Throttle': str(node.v2.throttle_cmd),
                'V2 Steering': str(node.v2.steering_cmd),
            }
            sio.emit('Bridge', data=payload)

    # ROS 2 Spin Thread
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    app = socketio.WSGIApp(sio)
    node.get_logger().info('Serving AutoDRIVE Multi-Agent Bridge on 0.0.0.0:4567...')
    try:
        pywsgi.WSGIServer(('', 4567), app, handler_class=WebSocketHandler, log=None).serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
