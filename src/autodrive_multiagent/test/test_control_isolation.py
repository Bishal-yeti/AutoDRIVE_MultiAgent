#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

def main():
    rclpy.init()
    node = rclpy.create_node('verification_test_node')

    v1_throttle_received = [0.0]
    v2_throttle_received = [0.0]

    def cb_v1_th(msg):
        v1_throttle_received[0] = msg.data

    def cb_v2_th(msg):
        v2_throttle_received[0] = msg.data

    node.create_subscription(Float32, '/autodrive/f1tenth_1/throttle_command', cb_v1_th, 10)
    node.create_subscription(Float32, '/autodrive/f1tenth_2/throttle_command', cb_v2_th, 10)

    pub_v1 = node.create_publisher(Float32, '/autodrive/f1tenth_1/throttle_command', 10)
    pub_v2 = node.create_publisher(Float32, '/autodrive/f1tenth_2/throttle_command', 10)

    print("Publishing 0.42 to f1tenth_1 only...")
    pub_v1.publish(Float32(data=0.42))
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)

    print(f"Vehicle 1 Throttle: {v1_throttle_received[0]:.3f}")
    print(f"Vehicle 2 Throttle: {v2_throttle_received[0]:.3f}")
    assert math.isclose(v1_throttle_received[0], 0.42, rel_tol=1e-3), "Vehicle 1 did not receive command"
    assert math.isclose(v2_throttle_received[0], 0.0, rel_tol=1e-3), "Vehicle 2 cross-talk detected!"
    print("TEST 1 PASSED: Zero cross-talk between control channels.")

    print("\nPublishing -0.35 to f1tenth_2 only...")
    pub_v2.publish(Float32(data=-0.35))
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)

    print(f"Vehicle 1 Throttle: {v1_throttle_received[0]:.3f}")
    print(f"Vehicle 2 Throttle: {v2_throttle_received[0]:.3f}")
    assert math.isclose(v2_throttle_received[0], -0.35, rel_tol=1e-3), "Vehicle 2 did not receive command"
    assert math.isclose(v1_throttle_received[0], 0.42, rel_tol=1e-3), "Vehicle 1 was modified when commanding Vehicle 2!"
    print("TEST 2 PASSED: Vehicle 2 independent control verified.")

    node.destroy_node()
    rclpy.shutdown()
    print("\n>>> ALL MULTI-AGENT ISOLATION TESTS PASSED SUCCESSFULLY! <<<")

if __name__ == '__main__':
    main()
