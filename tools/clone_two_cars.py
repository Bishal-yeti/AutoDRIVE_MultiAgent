#!/usr/bin/env python3
"""
AutoDRIVE Simulator Dual-Car Multi-Agent Scene Cloner (level0)
==============================================================
Clones the single physical F1TENTH vehicle in AutoDRIVE Simulator's Unity scene
(Data/level0) into two independent physical vehicles (f1tenth_1 & f1tenth_2)
positioned on the Porto starting grid with dedicated Socket.IO telemetry channels.

Usage:
    python3 clone_two_cars.py [--sim-dir /path/to/AutoDRIVE_Sim_2024_Practice]
    python3 clone_two_cars.py --restore   # Reverts level0 to original single-car scene
    python3 clone_two_cars.py --status    # Checks whether scene is 1-car or 2-car
"""

import os
import sys
import copy
import struct
import shutil
import argparse

def find_simulator_dir(user_path=None):
    if user_path and os.path.isdir(user_path):
        return os.path.abspath(user_path)

    env_path = os.environ.get("AUTODRIVE_SIM_PATH")
    if env_path and os.path.isdir(env_path):
        return os.path.abspath(env_path)

    # Search standard candidates
    home = os.path.expanduser("~")
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    candidates = [
        os.path.join(repo_root, "AutoDRIVE_Sim_2024_Practice"),
        os.path.join(home, "Downloads", "AutoDRIVE_Sim_2024_Practice"),
        "/opt/AutoDRIVE_Sim_2024_Practice",
    ]
    for c in candidates:
        if os.path.isdir(c):
            return os.path.abspath(c)
    return None

def check_status(data_dir):
    level0 = os.path.join(data_dir, "level0")
    backup = os.path.join(data_dir, "level0.original_single_car")
    if not os.path.isfile(level0):
        print(f"❌ level0 not found at {level0}")
        return

    import UnityPy
    env = UnityPy.load(level0)
    socket_obj = env.file.objects.get(2933)
    if not socket_obj:
        print("❓ Could not locate Socket object (PID 2933) in level0")
        return

    raw = socket_obj.get_raw_data()
    # Read count of Rigidbody array at offset 76
    rb_count = struct.unpack('<i', raw[76:80])[0]
    has_backup = os.path.isfile(backup)

    print(f"Simulator Data Dir : {data_dir}")
    print(f"Active Scene State : {'Dual-Car Multi-Agent (2 vehicles)' if rb_count == 2 else 'Single-Car Stock Scene (1 vehicle)'}")
    print(f"Original Backup    : {'Present' if has_backup else 'None'}")

def restore_single_car(data_dir):
    level0 = os.path.join(data_dir, "level0")
    backup = os.path.join(data_dir, "level0.original_single_car")
    if not os.path.isfile(backup):
        print(f"❌ Backup not found at {backup}. Cannot restore.")
        sys.exit(1)

    shutil.copyfile(backup, level0)
    print(f"✅ Successfully restored single-car scene to {level0} from backup.")

def clone_cars(data_dir):
    level0 = os.path.join(data_dir, "level0")
    backup = os.path.join(data_dir, "level0.original_single_car")

    if not os.path.isfile(level0) and not os.path.isfile(backup):
        print(f"❌ Simulator scene file not found in {data_dir}/Data. Expected 'level0'")
        sys.exit(1)

    # 1. Ensure backup exists
    if not os.path.isfile(backup):
        print(f"Creating backup of original single-car scene to {backup}...")
        shutil.copyfile(level0, backup)
    else:
        print(f"Found existing original single-car scene backup at {backup}")

    import UnityPy
    print(f"Loading base scene from {backup}...")
    env = UnityPy.load(backup)

    obj_map = {o.path_id: o for o in env.file.objects.values()}
    f1_pids = set([90])
    tr_f1_pid = 803

    def collect_transforms(tr_pid):
        tr = obj_map.get(tr_pid)
        if not tr: return
        d = tr.read()
        go = d.m_GameObject.deref()
        if go:
            f1_pids.add(go.path_id)
            for c in go.read().m_Components:
                f1_pids.add(c.path_id)
        for ch in d.m_Children:
            if ch.path_id != 0:
                collect_transforms(ch.path_id)

    collect_transforms(tr_f1_pid)
    print(f"Collected {len(f1_pids)} objects in F1TENTH hierarchy tree")

    OFFSET = 100000

    # 1. Duplicate every object in F1TENTH hierarchy
    for old_pid in sorted(list(f1_pids)):
        orig = obj_map[old_pid]
        new_reader = copy.copy(orig)
        new_pid = old_pid + OFFSET
        new_reader.path_id = new_pid

        raw = bytearray(orig.get_raw_data())

        # Remap any 12-byte internal PPtr (fileID == 0, pathID in f1_pids)
        for i in range(0, len(raw) - 11, 4):
            fid, target_pid = struct.unpack('<iq', raw[i:i+12])
            if fid == 0 and target_pid in f1_pids:
                struct.pack_into('<iq', raw, i, 0, target_pid + OFFSET)

        # For root GameObject (PID 90 + OFFSET): keep exact 7-char length "F1TEN_2" (83 bytes)
        if old_pid == 90:
            idx = raw.find(b"F1TENTH")
            if idx != -1:
                raw[idx:idx+7] = b"F1TEN_2"

        # For root Transform (PID 803 + OFFSET):
        # Position Car 2 on Staggered Grid Slot 2 (Right lane, 1.2m behind Car 1 on Main Straightaway):
        # pos = (-4.22, 0.01, 0.65), rot = (0.0, 0.7071068, 0.0, 0.7071068)
        if old_pid == 803:
            rot_car2 = (0.0, 0.7071068, 0.0, 0.7071068)
            pos_car2 = (-4.22, 0.01, 0.65)
            struct.pack_into('<4f', raw, 12, *rot_car2)
            struct.pack_into('<3f', raw, 28, *pos_car2)
            struct.pack_into('<iq', raw, len(raw) - 12, 0, 0) # root parent

        # For Camera on Car 2 Driver's Eye (PID 1426 + OFFSET): disable so it doesn't overwrite main display
        if old_pid == 1426:
            struct.pack_into('<i', raw, 12, 0)

        new_reader.set_raw_data(bytes(raw))
        env.file.objects[new_pid] = new_reader

    print(f"Created {len(f1_pids)} cloned objects with OFFSET={OFFSET}")

    # 2. Position Car 1 on Staggered Grid Slot 1 (Left lane, Pole position on Main Straightaway):
    # pos = (-3.03, 0.01, 0.80), rot = (0.0, 0.7071068, 0.0, 0.7071068)
    car1_tr_raw = bytearray(env.file.objects[803].get_raw_data())
    rot_car1 = (0.0, 0.7071068, 0.0, 0.7071068)
    pos_car1 = (-3.03, 0.01, 0.80)
    struct.pack_into('<4f', car1_tr_raw, 12, *rot_car1)
    struct.pack_into('<3f', car1_tr_raw, 28, *pos_car1)
    env.file.objects[803].set_raw_data(bytes(car1_tr_raw))
    print("  -> Car 1 (f1tenth_1) Pole Position : (-3.03, 0.01, 0.80)")
    print("  -> Car 2 (f1tenth_2) P2 Position   : (-4.22, 0.01, 0.65)")

    # 3. Update Socket (PID 2933) to include Car 2 components in its arrays
    socket_raw = env.file.objects[2933].get_raw_data()
    new_socket = bytearray()
    new_socket.extend(socket_raw[0:76])

    # Array 1: Rigidbody
    new_socket.extend(struct.pack('<i', 2))
    new_socket.extend(struct.pack('<iq', 0, 2688))
    new_socket.extend(struct.pack('<iq', 0, 2688 + OFFSET))

    # Array 2: VehicleController
    new_socket.extend(struct.pack('<i', 2))
    new_socket.extend(struct.pack('<iq', 0, 2951))
    new_socket.extend(struct.pack('<iq', 0, 2951 + OFFSET))

    # Between Array 2 and Array 3
    new_socket.extend(socket_raw[108:124])

    # Array 3: LeftWheelEncoder
    new_socket.extend(struct.pack('<i', 2))
    new_socket.extend(struct.pack('<iq', 0, 2980))
    new_socket.extend(struct.pack('<iq', 0, 2980 + OFFSET))

    # Array 4: RightWheelEncoder
    new_socket.extend(struct.pack('<i', 2))
    new_socket.extend(struct.pack('<iq', 0, 2908))
    new_socket.extend(struct.pack('<iq', 0, 2908 + OFFSET))

    # Array 5: GPS
    new_socket.extend(struct.pack('<i', 2))
    new_socket.extend(struct.pack('<iq', 0, 2982))
    new_socket.extend(struct.pack('<iq', 0, 2982 + OFFSET))

    # Array 6: IMU
    new_socket.extend(struct.pack('<i', 2))
    new_socket.extend(struct.pack('<iq', 0, 2958))
    new_socket.extend(struct.pack('<iq', 0, 2958 + OFFSET))

    # Array 7: LIDAR
    new_socket.extend(struct.pack('<i', 2))
    new_socket.extend(struct.pack('<iq', 0, 2965))
    new_socket.extend(struct.pack('<iq', 0, 2965 + OFFSET))

    # Between Array 7 and Array 8
    new_socket.extend(socket_raw[204:212])

    # Array 8: Camera
    new_socket.extend(struct.pack('<i', 2))
    new_socket.extend(struct.pack('<iq', 0, 1427))
    new_socket.extend(struct.pack('<iq', 0, 1427 + OFFSET))

    # Between Array 8 and Array 9
    new_socket.extend(socket_raw[228:236])

    # Array 9: LapTimer
    new_socket.extend(struct.pack('<i', 2))
    new_socket.extend(struct.pack('<iq', 0, 2952))
    new_socket.extend(struct.pack('<iq', 0, 2952 + OFFSET))

    # Trailing bytes
    new_socket.extend(socket_raw[252:256])

    env.file.objects[2933].set_raw_data(bytes(new_socket))
    print("Updated Socket arrays to multiplex 2 vehicles on Port 4567.")

    # 4. Save level0
    saved_data = env.file.save()
    with open(level0, "wb") as f:
        f.write(saved_data)

    print(f"✅ Successfully wrote multi-agent scene to {level0} ({len(saved_data)} bytes)!")
    print("\n" + "=" * 70)
    print("  🏁 Dual-Car Multi-Agent Scene Ready for AutoDRIVE Simulator!")
    print("=" * 70)
    print("  🚨 IMPORTANT: Choose and export your OWN unique ROS_DOMAIN_ID (0-101):")
    print("      export ROS_DOMAIN_ID=<YOUR_UNIQUE_ID>   (e.g., export ROS_DOMAIN_ID=42)")
    print("      (Avoid sharing default IDs in a lab/classroom to prevent cross-talk!)")
    print("")
    print("  To launch multi-agent racing:")
    print("      ./run_multiagent.sh race")
    print("")
    print("  To teleoperate vehicles manually:")
    print("      ./run_multiagent.sh teleop")
    print("=" * 70 + "\n")

def main():
    parser = argparse.ArgumentParser(description="AutoDRIVE Dual-Car Multi-Agent Scene Cloner")
    parser.add_argument("--sim-dir", type=str, default=None, help="Path to AutoDRIVE Simulator directory")
    parser.add_argument("--restore", action="store_true", help="Restore original single-car scene")
    parser.add_argument("--status", action="store_true", help="Check current scene state")
    args = parser.parse_args()

    sim_dir = find_simulator_dir(args.sim_dir)
    if not sim_dir:
        print("❌ Could not locate AutoDRIVE Simulator directory!")
        print("Please provide --sim-dir /path/to/AutoDRIVE_Sim_2024_Practice or set AUTODRIVE_SIM_PATH.")
        sys.exit(1)

    data_dir = os.path.join(sim_dir, "Data")
    if not os.path.isdir(data_dir):
        print(f"❌ Data directory not found at {data_dir}")
        sys.exit(1)

    if args.status:
        check_status(data_dir)
    elif args.restore:
        restore_single_car(data_dir)
    else:
        clone_cars(data_dir)

if __name__ == "__main__":
    main()
