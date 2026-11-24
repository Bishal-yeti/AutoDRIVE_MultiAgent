#!/usr/bin/env python3
"""
Global Minimum Curvature Racing Line Generator for Porto Track (Full Loop)
Extracts 100% complete closed loop directly from Unity mesh and distance field,
solves the Quadratic Program / Bounded Least Squares for the minimum curvature raceline,
and generates the friction-limited optimal velocity profile.
"""

import os
import sys
import argparse
import math
import struct
import numpy as np
from scipy.ndimage import distance_transform_edt, label
from skimage.morphology import skeletonize
from scipy.interpolate import splprep, splev, RegularGridInterpolator
from scipy.optimize import lsq_linear
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def find_simulator_dir(user_path=None):
    if user_path and os.path.isdir(user_path):
        return os.path.abspath(user_path)
    env_path = os.environ.get("AUTODRIVE_SIM_PATH")
    if env_path and os.path.isdir(env_path):
        return os.path.abspath(env_path)
    home = os.path.expanduser("~")
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    for c in [
        os.path.join(repo_root, "AutoDRIVE_Sim_2024_Practice"),
        os.path.join(home, "Downloads", "AutoDRIVE_Sim_2024_Practice"),
        "/opt/AutoDRIVE_Sim_2024_Practice",
    ]:
        if os.path.isdir(c):
            return os.path.abspath(c)
    return None

def main():
    parser = argparse.ArgumentParser(description="Generate Global Optimal Raceline from AutoDRIVE 3D Mesh")
    parser.add_argument("--sim-dir", type=str, default=None, help="Path to AutoDRIVE Simulator directory")
    parser.add_argument("--output-dir", type=str, default=None, help="Directory to save generated datasets and plots")
    args = parser.parse_args()

    sim_dir = find_simulator_dir(args.sim_dir)
    if not sim_dir:
        print("❌ Could not locate AutoDRIVE Simulator directory!")
        print("Please provide --sim-dir /path/to/AutoDRIVE_Sim_2024_Practice or set AUTODRIVE_SIM_PATH.")
        sys.exit(1)

    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    out_dir = os.path.abspath(args.output_dir) if args.output_dir else repo_root

    res_s_path = os.path.join(sim_dir, 'Data', 'sharedassets0.assets.resS')
    assets_path = os.path.join(sim_dir, 'Data', 'sharedassets0.assets')

    # 1. Load Porto Track mesh from sharedassets0.assets
    print(f"Loading Porto Track 3D mesh from {sim_dir}...")
    with open(res_s_path, 'rb') as f:
        f.seek(26559040)
        raw = f.read(3533952)

    import UnityPy
    env = UnityPy.load(assets_path)
    mesh = env.file.objects[574].read(check_read=False)
    ib = struct.unpack(f'<{len(mesh.m_IndexBuffer)//4}I', bytes(mesh.m_IndexBuffer))

    raw_verts = np.array([struct.unpack('<3f', raw[i:i+12]) for i in range(0, 110436 * 32, 32)])
    world_verts = raw_verts + np.array([-10.0, 0.127, -14.0])
    ros_verts = np.column_stack([world_verts[:, 2], -world_verts[:, 0], world_verts[:, 1]])

    # Filter vertical wall triangles
    wall_lines = []
    for t in range(0, len(ib), 3):
        i0, i1, i2 = ib[t], ib[t+1], ib[t+2]
        p0, p1, p2 = ros_verts[i0], ros_verts[i1], ros_verts[i2]
        v1 = p1 - p0
        v2 = p2 - p0
        n = np.cross(v1, v2)
        norm = np.linalg.norm(n)
        if norm > 1e-6:
            n /= norm
            if abs(n[2]) < 0.2 and max(p0[2], p1[2], p2[2]) > 0.05:
                wall_lines.append((p0[:2], p1[:2]))

    # 2. Build 2cm High-Resolution Grid and Distance Transform
    res = 0.02
    x_min, x_max = -4.0, 2.0
    y_min, y_max = -9.0, 8.0
    gx = np.arange(x_min, x_max, res)
    gy = np.arange(y_min, y_max, res)
    nx, ny = len(gx), len(gy)

    wall_grid = np.zeros((ny, nx), dtype=bool)
    for p0, p1 in wall_lines:
        x0, y0 = p0
        x1, y1 = p1
        dist = np.hypot(x1 - x0, y1 - y0)
        steps = int(np.ceil(dist / (res * 0.5))) + 1
        xs = np.linspace(x0, x1, steps)
        ys = np.linspace(y0, y1, steps)
        ix = np.clip(((xs - x_min) / res).astype(int), 0, nx - 1)
        iy = np.clip(((ys - y_min) / res).astype(int), 0, ny - 1)
        wall_grid[iy, ix] = True

    print("Computing 2D Euclidean Distance Field...")
    dist_from_walls = distance_transform_edt(~wall_grid) * res

    s1_ix = int((0.8 - x_min) / res)
    s1_iy = int((3.0 - y_min) / res)
    drivable_mask = dist_from_walls > 0.08
    labeled, _ = label(drivable_mask)
    track_corridor = (labeled == labeled[s1_iy, s1_ix])

    print("Skeletonizing corridor...")
    skeleton = skeletonize(track_corridor)
    skel_y, skel_x = np.where(skeleton)
    pixels = set(zip(skel_x, skel_y))

    # Start at Spawn 1 (0.8, 3.0) heading in -Y direction
    start_px = min(pixels, key=lambda p: (gx[p[0]] - 0.8)**2 + (gy[p[1]] - 3.0)**2)
    ordered_px = [start_px]
    visited = {start_px}
    curr = start_px

    while True:
        cx, cy = curr
        neighbors = []
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                if dx == 0 and dy == 0: continue
                np_cand = (cx + dx, cy + dy)
                if np_cand in pixels and np_cand not in visited:
                    neighbors.append(np_cand)
                    
        if not neighbors:
            for dx in range(-2, 3):
                for dy in range(-2, 3):
                    np_cand = (cx + dx, cy + dy)
                    if np_cand in pixels and np_cand not in visited:
                        neighbors.append(np_cand)
                        
        if not neighbors:
            break
            
        if len(ordered_px) == 1:
            neighbors.sort(key=lambda p: p[1])
            next_px = neighbors[0]
        else:
            next_px = min(neighbors, key=lambda p: (p[0]-cx)**2 + (p[1]-cy)**2)
            
        visited.add(next_px)
        ordered_px.append(next_px)
        curr = next_px

    ordered_xy = np.column_stack([gx[[p[0] for p in ordered_px]], gy[[p[1] for p in ordered_px]]])
    print(f"Skeleton ordered: {len(ordered_xy)} points")

    # 3. Smooth Resampling to Uniform 5cm Spacing
    tck, u = splprep([ordered_xy[:, 0], ordered_xy[:, 1]], s=2.0, per=True)
    u_fine = np.linspace(0, 1, 10000)
    x_fine, y_fine = splev(u_fine, tck)

    # Calculate total arc-length
    dx_f = np.diff(x_fine)
    dy_f = np.diff(y_fine)
    seg_lens = np.hypot(dx_f, dy_f)
    total_length = np.sum(seg_lens)
    print(f"Total track loop length: {total_length:.2f} meters")

    ds = 0.05 # 5cm uniform spacing
    N = int(round(total_length / ds))
    print(f"Resampling to {N} uniform {ds*100:.0f}cm waypoints...")
    cum_dist = np.insert(np.cumsum(seg_lens), 0, 0.0)
    target_dists = np.linspace(0, total_length, N, endpoint=False)

    cx = np.interp(target_dists, cum_dist, x_fine)
    cy = np.interp(target_dists, cum_dist, y_fine)

    # 4. Compute Tangents, Normals, and Track Width Bounds
    dist_interp = RegularGridInterpolator((gy, gx), dist_from_walls, bounds_error=False, fill_value=0.0)

    tx = np.zeros(N)
    ty = np.zeros(N)
    nx = np.zeros(N)
    ny = np.zeros(N)
    bound_left = np.zeros(N)
    bound_right = np.zeros(N)

    car_safety_margin = 0.22 # Minimum vehicle clearance to physical walls

    for i in range(N):
        im1 = (i - 1) % N
        ip1 = (i + 1) % N
        t_vec = np.array([cx[ip1] - cx[im1], cy[ip1] - cy[im1]])
        t_norm = np.linalg.norm(t_vec)
        t_vec /= t_norm
        tx[i], ty[i] = t_vec
        
        # Left normal: rotate 90 deg counter-clockwise (-ty, tx)
        n_vec = np.array([-ty[i], tx[i]])
        nx[i], ny[i] = n_vec
        
        # Search for wall boundary along left normal (+alpha)
        alpha_left = 0.0
        for a in np.linspace(0.0, 1.5, 76):
            px = cx[i] + a * nx[i]
            py = cy[i] + a * ny[i]
            d = dist_interp([py, px])[0]
            if d < car_safety_margin:
                break
            alpha_left = a
            
        # Search for wall boundary along right normal (-alpha)
        alpha_right = 0.0
        for a in np.linspace(0.0, 1.5, 76):
            px = cx[i] - a * nx[i]
            py = cy[i] - a * ny[i]
            d = dist_interp([py, px])[0]
            if d < car_safety_margin:
                break
            alpha_right = a
            
        bound_left[i] = max(0.02, alpha_left)
        bound_right[i] = max(0.02, alpha_right)

    lower_bounds = -bound_right
    upper_bounds = bound_left

    # Ensure lower < upper strictly
    for i in range(N):
        if upper_bounds[i] <= lower_bounds[i] + 0.04:
            upper_bounds[i] = lower_bounds[i] + 0.04

    print(f"Track lateral boundaries established. Average width: {np.mean(bound_left + bound_right):.2f}m")

    # 5. Quadratic Programming Formulation for Minimum Curvature Racing Line
    # min || d^2 p / ds^2 ||^2
    # p_i = c_i + alpha_i * n_i
    # Curvature vector: d^2 p_i / ds^2 = (p_{i+1} - 2 p_i + p_{i-1}) / ds^2
    # = [ (c_{i+1} - 2 c_i + c_{i-1}) + (alpha_{i+1} n_{i+1} - 2 alpha_i n_i + alpha_{i-1} n_{i-1}) ] / ds^2
    # We want: A_x * alpha = b_x, A_y * alpha = b_y
    print("Formulating and solving Minimum Curvature QP...")
    A_x = np.zeros((N, N))
    A_y = np.zeros((N, N))
    b_x = np.zeros(N)
    b_y = np.zeros(N)

    for i in range(N):
        im1 = (i - 1) % N
        ip1 = (i + 1) % N
        
        A_x[i, im1] = nx[im1]
        A_x[i, i]   = -2.0 * nx[i]
        A_x[i, ip1] = nx[ip1]
        b_x[i]      = -(cx[ip1] - 2.0 * cx[i] + cx[im1])
        
        A_y[i, im1] = ny[im1]
        A_y[i, i]   = -2.0 * ny[i]
        A_y[i, ip1] = ny[ip1]
        b_y[i]      = -(cy[ip1] - 2.0 * cy[i] + cy[im1])

    # Regularization for smoothness: lambda * || alpha ||^2
    lambda_reg = 0.05
    A_reg = lambda_reg * np.eye(N)
    b_reg = np.zeros(N)

    A_tot = np.vstack([A_x, A_y, A_reg])
    b_tot = np.concatenate([b_x, b_y, b_reg])

    res_qp = lsq_linear(A_tot, b_tot, bounds=(lower_bounds, upper_bounds), method='bvls', verbose=0)
    print(f"QP Solved! Status: {res_qp.status} | Optimality: {res_qp.optimality:.2e}")

    alpha_opt = res_qp.x

    # Optimal Path Points
    rx = cx + alpha_opt * nx
    ry = cy + alpha_opt * ny

    # Smooth periodic spline on optimal points
    tck_opt, u_opt = splprep([rx, ry], s=0.05, per=True)
    rx_smooth, ry_smooth = splev(np.linspace(0, 1, N, endpoint=False), tck_opt)

    # Re-enforce wall safety clearance
    for i in range(N):
        d = dist_interp([ry_smooth[i], rx_smooth[i]])[0]
        if d < car_safety_margin:
            # push towards center
            vec = np.array([cx[i] - rx_smooth[i], cy[i] - ry_smooth[i]])
            norm = np.linalg.norm(vec)
            if norm > 1e-6:
                rx_smooth[i] += (car_safety_margin - d + 0.02) * (vec[0] / norm)
                ry_smooth[i] += (car_safety_margin - d + 0.02) * (vec[1] / norm)

    # 6. Compute Curvature, Heading, and Velocity Profile
    dx = np.zeros(N)
    dy = np.zeros(N)
    ddx = np.zeros(N)
    ddy = np.zeros(N)
    curvature = np.zeros(N)
    yaw = np.zeros(N)

    for i in range(N):
        im1 = (i - 1) % N
        ip1 = (i + 1) % N
        
        dx[i] = (rx_smooth[ip1] - rx_smooth[im1]) / (2.0 * ds)
        dy[i] = (ry_smooth[ip1] - ry_smooth[im1]) / (2.0 * ds)
        ddx[i] = (rx_smooth[ip1] - 2.0 * rx_smooth[i] + rx_smooth[im1]) / (ds ** 2)
        ddy[i] = (ry_smooth[ip1] - 2.0 * ry_smooth[i] + ry_smooth[im1]) / (ds ** 2)
        
        denom = (dx[i] ** 2 + dy[i] ** 2) ** 1.5
        if denom > 1e-6:
            curvature[i] = abs(dx[i] * ddy[i] - dy[i] * ddx[i]) / denom
        else:
            curvature[i] = 0.0
            
        yaw[i] = math.atan2(dy[i], dx[i])

    # 7. Friction-Limited Velocity Profile
    a_lat_max = 4.2      # m/s^2 (lateral friction limit)
    a_long_acc = 2.8     # m/s^2 (longitudinal acceleration)
    a_long_dec = 3.8     # m/s^2 (longitudinal deceleration/braking)
    v_max = 2.20         # m/s (maximum straightaway speed)
    v_min = 0.95         # m/s (minimum corner apex speed)

    speed_profile = np.zeros(N)
    for i in range(N):
        if curvature[i] > 1e-4:
            v_corner = math.sqrt(a_lat_max / curvature[i])
            speed_profile[i] = max(v_min, min(v_max, v_corner))
        else:
            speed_profile[i] = v_max

    # Backward pass (braking limits before turns)
    for step in range(2 * N):
        i = (N - 1 - (step % N))
        ip1 = (i + 1) % N
        v_allow = math.sqrt(speed_profile[ip1] ** 2 + 2.0 * a_long_dec * ds)
        if speed_profile[i] > v_allow:
            speed_profile[i] = max(v_min, v_allow)

    # Forward pass (acceleration limits out of turns)
    for step in range(2 * N):
        i = (step % N)
        im1 = (i - 1) % N
        v_allow = math.sqrt(speed_profile[im1] ** 2 + 2.0 * a_long_acc * ds)
        if speed_profile[i] > v_allow:
            speed_profile[i] = max(v_min, v_allow)

    print(f"Optimal Velocity Profile: Min={speed_profile.min():.2f} m/s, Max={speed_profile.max():.2f} m/s, Mean={speed_profile.mean():.2f} m/s")
    theoretical_lap_time = np.sum(ds / speed_profile)
    print(f"Theoretical Lap Time: {theoretical_lap_time:.2f} seconds!")

    # 8. Save Datasets
    os.makedirs(os.path.join(repo_root, 'waypoints'), exist_ok=True)
    os.makedirs(os.path.join(repo_root, 'docs'), exist_ok=True)

    save_targets_npz = [
        os.path.join(repo_root, 'porto_optimal_raceline.npz'),
        os.path.join(repo_root, 'src', 'autodrive_multiagent', 'autodrive_multiagent', 'porto_optimal_raceline.npz'),
        os.path.join(repo_root, 'waypoints', 'porto_optimal_raceline.npz'),
    ]
    for target in save_targets_npz:
        if os.path.isdir(os.path.dirname(target)):
            np.savez(target, x=rx_smooth, y=ry_smooth, yaw=yaw, curvature=curvature, speed=speed_profile)
            print(f"Saved: {target}")

    # Save CSV format
    csv_header = "x,y,yaw,curvature,speed\n"
    csv_path = os.path.join(repo_root, 'porto_optimal_raceline.csv')
    with open(csv_path, 'w') as f:
        f.write(csv_header)
        for i in range(N):
            f.write(f"{rx_smooth[i]:.4f},{ry_smooth[i]:.4f},{yaw[i]:.4f},{curvature[i]:.4f},{speed_profile[i]:.4f}\n")
    print(f"Saved: {csv_path}")

    # 9. Plotting & Verification
    plt.figure(figsize=(12, 16))
    plt.imshow(dist_from_walls * track_corridor, origin='lower', extent=[x_min, x_max, y_min, y_max], cmap='Blues', alpha=0.6)
    plt.plot(cx, cy, 'k--', linewidth=1.0, alpha=0.5, label='Centerline')
    plt.plot(rx_smooth, ry_smooth, 'r-', linewidth=2.0, label='Global Minimum Curvature Racing Line')
    plt.plot(0.8, 3.0, 'go', markersize=10, label='Car 1 Pole (0.8, 3.0)')
    plt.plot(0.8, 4.2, 'mo', markersize=10, label='Car 2 P2 (0.8, 4.2)')

    plt.legend(loc='upper right', fontsize=12)
    plt.title(f'Porto Optimal Racing Line ({total_length:.1f}m Track, Theoretical Lap: {theoretical_lap_time:.2f}s)', fontsize=14)
    plt.xlabel('X (ROS / lateral)')
    plt.ylabel('Y (ROS / longitudinal)')
    plt.axis('equal')
    plt.grid(True)
    plot_path = os.path.join(repo_root, 'docs', 'true_optimal_raceline.png')
    plt.savefig(plot_path, dpi=200)
    print(f'Saved verification plot: {plot_path}')

if __name__ == '__main__':
    main()
