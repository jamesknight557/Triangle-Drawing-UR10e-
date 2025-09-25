import os
import open3d as o3d
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import KDTree
import URBasic
import URBasic.robotModel
import URBasic.urScriptExt
import time

# --- Start Menu ---
import sys

def pick_ply_file(folder):
    ply_files = [f for f in os.listdir(folder) if f.lower().endswith('.ply')]
    print("Available PLY files:")
    for i, f in enumerate(ply_files):
        print(f"{i+1}: {f}")
    idx = int(input("Select PLY file number: ")) - 1
    return ply_files[idx]

def pick_colour():
    colours = ['yellow', 'green', 'blue', 'red']
    print("Available colours:")
    for i, c in enumerate(colours):
        print(f"{i+1}: {c}")
    idx = int(input("Select colour number: ")) - 1
    return colours[idx]

def pick_side():
    sides = ['right', 'left']
    print("Available sides:")
    for i, s in enumerate(sides):
        print(f"{i+1}: {s}")
    idx = int(input("Select side number: ")) - 1
    return sides[idx]

folder = r"c:\Users\admin-fet-jk\OneDrive - UWE Bristol\Documents\LauraDrawing" 


print("==== Start Menu ====")
ply_file = pick_ply_file(folder)
colour_choice = pick_colour()
side_choice = pick_side()
print(f"Selected file: {ply_file}, colour: {colour_choice}, side: {side_choice}")

# --- Colour mask setup ---
colour_map = {
    'yellow': lambda c: (c[:, 0] > 0.8) & (c[:, 1] > 0.8) & (c[:, 2] < 0.2),
    'green':  lambda c: (c[:, 1] > 0.8) & (c[:, 0] < 0.2) & (c[:, 2] < 0.2),
    'blue':   lambda c: (c[:, 2] > 0.8) & (c[:, 0] < 0.2) & (c[:, 1] < 0.2),
    'red':    lambda c: (c[:, 0] > 0.8) & (c[:, 1] < 0.2) & (c[:, 2] < 0.2)
}

# --- Load selected PLY file and filter by colour ---
ply_path = os.path.join(folder, ply_file)
pcd = o3d.io.read_point_cloud(ply_path)
points = np.asarray(pcd.points)
colors = np.asarray(pcd.colors)
if colors.max() > 1.0:
    colors = colors / 255.0

mask = colour_map[colour_choice](colors)
selected_points = points[mask] / 100.0  # Convert mm to m

print(f"Found {selected_points.shape[0]} {colour_choice} points in {ply_file}")

# --- Save side choice for later use ---
selected_side = side_choice

# --- Plot selected points ---
fig = plt.figure(figsize=(8, 6))
ax = fig.add_subplot(111, projection='3d')
ax.scatter(selected_points[:, 0], selected_points[:, 1], selected_points[:, 2], c=colour_choice[0], marker='o', s=10, label=f'{colour_choice.capitalize()} Points')
ax.set_title(f"{colour_choice.capitalize()} Points from {ply_file}")
ax.legend()
plt.show()

# Folder containing PLY files
folder = r"c:\Users\admin-fet-jk\OneDrive - UWE Bristol\Documents\LauraDrawing"

host = '169.254.229.173'  # arm IP

acceleration = 0.75
velocity = 0.75
            
robotModel = URBasic.robotModel.RobotModel()
robot = URBasic.urScriptExt.UrScriptExt(host, robotModel)


time.sleep(3)  # Allow time for connection

array = np.array([np.deg2rad(-53.98), np.deg2rad(-38.73), np.deg2rad(116.7), 
               np.deg2rad(-81.42), np.deg2rad(35.93), np.deg2rad(0)])

# Move to initial position
robot.movej(q=array,a=acceleration, v=velocity, wait=True)
robot.movej(q=array,a=acceleration, v=velocity, wait=True)
robot.movej(q=array,a=acceleration, v=velocity, wait=True)
time.sleep(3)

################################################################################################################

def transform_points_to_robot_space(points, middle_pose):
    """Transform points from scanner space to robot space with axis swapping only"""
    transformed_points = []
    for pt in points:
        transformed_pt = middle_pose[:3].copy()
        # Swap X and Y axes
        transformed_pt[0] += pt[1]
        transformed_pt[1] += pt[0]
        transformed_pt[2] += pt[2]
        transformed_points.append(transformed_pt)
    return np.array(transformed_points)

# Load and process alignment points
align_ply_path = os.path.join(folder, "rjh_cfpr_centerDip_zUp_ALIGN_FLOP_001 (1).ply")
align_pcd = o3d.io.read_point_cloud(align_ply_path)
align_points = np.asarray(align_pcd.points) / 100.0  # Convert mm to m

# Get starting TCP pose and calculate middle pose
start_pose = robot.get_actual_tcp_pose()
middle_pose = start_pose.copy()


# Transform alignment points to robot space 
absolute_align_points = transform_points_to_robot_space(align_points, middle_pose)

# --- Load selected PLY file and filter by colour ---
ply_path = os.path.join(folder, ply_file)
pcd = o3d.io.read_point_cloud(ply_path)
points = np.asarray(pcd.points)
colors = np.asarray(pcd.colors)
if colors.max() > 1.0:
    colors = colors / 255.0

mask = colour_map[colour_choice](colors)
selected_points = points[mask] / 100.0  # Convert mm to m


# Transform yellow points to robot space
absolute_yellow_points = transform_points_to_robot_space(selected_points, middle_pose)

print(f"Found {len(absolute_align_points)} alignment points and {len(absolute_yellow_points)} yellow points")


# Create combined visualization
fig = plt.figure(figsize=(15, 7))
ax = fig.add_subplot(111, projection='3d')
ax.scatter(middle_pose[0], middle_pose[1], middle_pose[2], c='r', marker='*', s=100, label='TCP Middle Start')
ax.scatter(absolute_align_points[:, 0], absolute_align_points[:, 1], absolute_align_points[:, 2], 
            c='b', marker='o', s=20, label='Alignment Points')
ax.scatter(absolute_yellow_points[:, 0], absolute_yellow_points[:, 1], absolute_yellow_points[:, 2], 
            c='y', marker='o', s=10, label='Yellow Points')
ax.set_title("All Points in Robot Coordinate System (300mm closer to base)")
ax.legend()
plt.tight_layout()
plt.show(block=False)  # Show plot but don't block execution

################################################################################################################
# Alignment Points Movement

print("Starting alignment points movement...")
for i, pt in enumerate(absolute_align_points):
    print(f"Alignment point {i+1}/{len(absolute_align_points)} at {pt}")
    
    pose = middle_pose.copy()
    pose[:3] = pt
    
    # Move to point
    robot.movel(pose=pose, a=acceleration, v=velocity, wait=True)

    # Move down 40mm in Z and back up
    pose_down = pose.copy()
    pose_down[2] -= 0.013
    robot.movel(pose=pose_down, a=acceleration, v=velocity, wait=True)
    robot.movel(pose=pose, a=acceleration, v=velocity, wait=True)

# User confirmation before proceeding
input("Alignment points completed. Press Enter to continue with yellow points or Ctrl+C to abort...")

################################################################################################################
# Yellow Points Movement (optimized path)

def optimize_path(points, start_point):
    """Optimize point order using nearest neighbor algorithm"""
    points = np.array(points)
    if len(points) == 0:
        return points
    
    tree = KDTree(points)
    ordered_points = []
    remaining_indices = set(range(len(points)))
    current_point = start_point
    
    while remaining_indices:
        distances, indices = tree.query(current_point, k=len(points))
        for idx in indices:
            if idx in remaining_indices:
                nearest_idx = idx
                break
        
        ordered_points.append(points[nearest_idx])
        current_point = points[nearest_idx]
        remaining_indices.remove(nearest_idx)
    
    return np.array(ordered_points)

# Get current TCP position as starting point
current_position = robot.get_actual_tcp_pose()[:3]
optimized_yellow_path = optimize_path(absolute_yellow_points, current_position)

print("Starting optimized yellow points movement...")
for i, pt in enumerate(optimized_yellow_path):
    print(f"Point {i+1}/{len(optimized_yellow_path)} at {pt}")

    # Move to start pose
    pose_start = middle_pose.copy()
    pose_start[:3] = pt
    robot.movel(pose=pose_start, a=acceleration, v=velocity, wait=True)

    # Move down 40mm in Z before drawing triangle (same as alignment points)
    pose_down = pose_start.copy()
    pose_down[2] -= 0.013
    robot.movel(pose=pose_down, a=acceleration, v=velocity, wait=True)

    s = 0.003  # 3mm

    # Vertex 1: start (pose_down)
    # Vertex 2: move straight towards robot base (-X)
    pose_vertex2 = pose_down.copy()
    pose_vertex2[0] -= s
    robot.movel(pose=pose_vertex2, a=acceleration, v=velocity, wait=True)

    # Vertex 3: from vertex 2, turn ±60° and move s
    pose_vertex3 = pose_vertex2.copy()
    angle = np.pi / 3 if selected_side == 'left' else -np.pi / 3
    pose_vertex3[0] += s * np.cos(angle)
    pose_vertex3[1] += s * np.sin(angle)
    robot.movel(pose=pose_vertex3, a=acceleration, v=velocity, wait=True)

    # Return to start (down position)
    robot.movel(pose=pose_down, a=acceleration, v=velocity, wait=True)

    # Retract (move up in Z by 40mm, same as alignment points)
    pose_retract = pose_start.copy()
    pose_retract[2] += 0.013
    robot.movel(pose=pose_retract, a=acceleration, v=velocity, wait=True)

print("All points completed!")
robot.close()