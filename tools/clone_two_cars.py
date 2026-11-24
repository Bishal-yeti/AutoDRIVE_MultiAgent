#!/usr/bin/env python3
import UnityPy, copy, struct

src_path = "/home/ad/Downloads/AutoDRIVE_Sim_2024_Practice/Data/level0.original_single_car"
env = UnityPy.load(src_path)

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
print(f"Collected {len(f1_pids)} objects in F1TENTH tree")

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
    if old_pid == 803:
        # Position Car 2 on Staggered Grid Slot 2 (Right lane, 1.2m behind Car 1 on Main Straightaway):
        # pos = (-4.22, 0.01, 0.65), rot = (0.0, 0.7071068, 0.0, 0.7071068)
        rot_car2 = (0.0, 0.7071068, 0.0, 0.7071068)
        pos_car2 = (-4.22, 0.01, 0.65)
        struct.pack_into('<4f', raw, 12, *rot_car2)
        struct.pack_into('<3f', raw, 28, *pos_car2)
        struct.pack_into('<iq', raw, len(raw) - 12, 0, 0) # root parent

    # For Camera on Car 2 Driver's Eye (PID 1426 + OFFSET): disable it so it doesn't overwrite main display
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
print("Positioned Car 1 on Pole (Left Lane): (-3.03, 0.01, 0.80)")
print("Positioned Car 2 on P2 (Right Lane):  (-4.22, 0.01, 0.65)")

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
print("Updated Socket arrays to length 2.")

# 4. Save level0
dst_path = "/home/ad/Downloads/AutoDRIVE_Sim_2024_Practice/Data/level0"
saved_data = env.file.save()
with open(dst_path, "wb") as f:
    f.write(saved_data)

print(f"Successfully saved multi-agent level0 to {dst_path} ({len(saved_data)} bytes)!")
