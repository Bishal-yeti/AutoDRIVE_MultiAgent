#!/usr/bin/env python3
"""
AutoDRIVE Multi-Agent Keyboard Teleoperation Panel
===================================================
Allows interactive teleoperation of f1tenth_1 (Car 1) and/or f1tenth_2 (Car 2).
Switch active vehicle dynamically using keys '1', '2', or '3' (both).

Usage:
    ros2 run autodrive_multiagent teleop_multi
    ./run_multiagent.sh teleop
"""

import os
import sys
import select
if os.name == 'nt':
    import msvcrt
else:
    import termios
    import tty

import rclpy
from rclpy.qos import QoSProfile
from std_msgs.msg import Float32

DRIVE_LIMIT = 1.0
STEER_LIMIT = 1.0
DRIVE_STEP_SIZE = 0.15
STEER_STEP_SIZE = 0.15

info = """
======================================================================
         🏎️  AutoDRIVE Multi-Agent Teleoperation Panel 🏎️
======================================================================
  Select Vehicle to Drive:
    [1] : Vehicle 1 (f1tenth_1 - Pole / Leader)
    [2] : Vehicle 2 (f1tenth_2 - P2 / Follower)
    [3] : Both Vehicles Simultaneously (Synced)

  Driving Controls:
              W (Throttle +)
    A (Left)  S (Brake/Reverse)  D (Right)
              X (Full Stop & Center)

    Q : Center Steering (0.0)
    E : Coast / Zero Throttle (0.0)

  Press [Ctrl+C] to quit.
======================================================================
"""

def get_key(settings):
    if os.name == 'nt':
        return msvcrt.getch().decode('utf-8')
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.05)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def clamp(val, low, high):
    return max(low, min(high, val))

def main():
    settings = None
    if os.name != 'nt':
        settings = termios.tcgetattr(sys.stdin)

    rclpy.init()
    qos = QoSProfile(depth=1)
    node = rclpy.create_node('teleop_multi')

    pub_v1_th = node.create_publisher(Float32, '/autodrive/f1tenth_1/throttle_command', qos)
    pub_v1_st = node.create_publisher(Float32, '/autodrive/f1tenth_1/steering_command', qos)
    pub_v2_th = node.create_publisher(Float32, '/autodrive/f1tenth_2/throttle_command', qos)
    pub_v2_st = node.create_publisher(Float32, '/autodrive/f1tenth_2/steering_command', qos)

    target_veh = 'f1tenth_1' # default to car 1
    v1_th, v1_st = 0.0, 0.0
    v2_th, v2_st = 0.0, 0.0

    print(info)
    print(f"Active Vehicle: [ {target_veh} ]\n")

    try:
        while True:
            key = get_key(settings)

            if key == '1':
                target_veh = 'f1tenth_1'
                print(f"\r>> Switched control to: [ Vehicle 1: f1tenth_1 ]       ", end="", flush=True)
                continue
            elif key == '2':
                target_veh = 'f1tenth_2'
                print(f"\r>> Switched control to: [ Vehicle 2: f1tenth_2 ]       ", end="", flush=True)
                continue
            elif key == '3':
                target_veh = 'both'
                print(f"\r>> Switched control to: [ BOTH Vehicles (Synced) ]      ", end="", flush=True)
                continue
            elif key == '\x03': # CTRL+C
                break

            th_delta = 0.0
            st_delta = 0.0
            reset_st = False
            zero_th = False
            full_stop = False

            if key == 'w':
                th_delta = DRIVE_STEP_SIZE
            elif key == 's':
                th_delta = -DRIVE_STEP_SIZE
            elif key == 'a':
                st_delta = STEER_STEP_SIZE
            elif key == 'd':
                st_delta = -STEER_STEP_SIZE
            elif key == 'q':
                reset_st = True
            elif key == 'e':
                zero_th = True
            elif key == 'x':
                full_stop = True

            if target_veh in ('f1tenth_1', 'both'):
                if full_stop:
                    v1_th, v1_st = 0.0, 0.0
                else:
                    if zero_th: v1_th = 0.0
                    else: v1_th = clamp(v1_th + th_delta, -DRIVE_LIMIT, DRIVE_LIMIT)
                    if reset_st: v1_st = 0.0
                    else: v1_st = clamp(v1_st + st_delta, -STEER_LIMIT, STEER_LIMIT)

                pub_v1_th.publish(Float32(data=float(v1_th)))
                pub_v1_st.publish(Float32(data=float(v1_st)))

            if target_veh in ('f1tenth_2', 'both'):
                if full_stop:
                    v2_th, v2_st = 0.0, 0.0
                else:
                    if zero_th: v2_th = 0.0
                    else: v2_th = clamp(v2_th + th_delta, -DRIVE_LIMIT, DRIVE_LIMIT)
                    if reset_st: v2_st = 0.0
                    else: v2_st = clamp(v2_st + st_delta, -STEER_LIMIT, STEER_LIMIT)

                pub_v2_th.publish(Float32(data=float(v2_th)))
                pub_v2_st.publish(Float32(data=float(v2_st)))

            if key in ('w', 's', 'a', 'd', 'q', 'e', 'x'):
                print(f"\r[{target_veh}] V1:(Th={v1_th:.2f}, St={v1_st:.2f}) | V2:(Th={v2_th:.2f}, St={v2_st:.2f})   ", end="", flush=True)

    except Exception as ex:
        print(f"\nTeleop error: {ex}")
    finally:
        # Publish zero on exit
        pub_v1_th.publish(Float32(data=0.0))
        pub_v1_st.publish(Float32(data=0.0))
        pub_v2_th.publish(Float32(data=0.0))
        pub_v2_st.publish(Float32(data=0.0))
        if os.name != 'nt' and settings:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()
        print("\nTeleop node terminated.")

if __name__ == '__main__':
    main()
