#!/usr/bin/env python3
import csv
import math
import os
import time
import yaml
import rospy
import moveit_commander
import tf2_ros
import tf2_geometry_msgs
from geometry_msgs.msg import PoseStamped
from ur10e_rg2_moveit.srv import HarvestPose, HarvestPoseRequest
from moveit_msgs.msg import RobotTrajectory
from visualization_msgs.msg import Marker


# ================= CONFIGURATION =================
# Path to the downloaded MotionBenchMaker bookshelf_tall_ur5 dataset folder
DATASET_DIR = "/mnt/d/Benchmark/motion_bench_maker/problems/bookshelf_tall_ur5"
OUTPUT_CSV = "/mnt/d/Benchmark/ur10e_mbm_bookshelf_tall_results.csv"

# Select every 5th scene: 0, 5, 10, ..., 95 (20 scenes total)
SCENE_INDICES = list(range(0, 101, 5))

# Limit how many cylinder targets are tested per scene (set to None to test all cylinders)
# bookshelf_tall_ur5 often contains several cylinders per shelf, so capping keeps runtime reasonable.
MAX_TARGETS_PER_SCENE = 3

# Set to True to animate trajectories in RViz; set to False for faster CSV-only benchmarking
EXECUTE_IN_RVIZ = True

# Scale the UR5 bookshelf up by 1.3x to match the UR10e's larger wrist and RG2 gripper
SCENE_SCALE = 1.3

# Adjusted slightly so the scaled-up shelf stays at a comfortable distance and height
SCENE_OFFSET = (0.30, 0.0, -0.60)

# RG2 gripper tip offset from wrist flange (meters)
TCP_OFFSET = 0.2022

# Front pre-grasp clearance from cylinder surface (meters) so the gripper approaches
# horizontally into the shelf without hitting the shelf board above or the cylinder itself.
FRONT_CLEARANCE = 0.01

# Fallback target poses (x, y, z) in base_link frame if a scene has no cylinders
TARGET_POSES = [
    (0.75,  0.15, 0.25),
    (0.75, -0.15, 0.55),
    (0.75,  0.00, 0.85),
]

RESET_SENTINEL = -999.0  # Matches harvest_pose_server.py (< -100.0)
# =================================================


def get_gripper_tip_pos(tf_buffer, tcp_offset=TCP_OFFSET):
    """Transform the RG2 gripper tip from tool0 (+Z) into base_link."""
    p = PoseStamped()
    p.header.frame_id = "tool0"
    p.header.stamp = rospy.Time(0)
    p.pose.position.z = tcp_offset
    p.pose.orientation.w = 1.0

    out = tf_buffer.transform(p, "base_link", rospy.Duration(1.0))
    return (out.pose.position.x, out.pose.position.y, out.pose.position.z)


def clear_scene(scene):
    """Remove all existing collision objects from MoveIt before loading a new scene."""
    for name in scene.get_known_object_names():
        scene.remove_world_object(name)
    rospy.sleep(0.5)


def count_scene_targets(yaml_path):
    """Count cylinder targets in a scene file (respecting MAX_TARGETS_PER_SCENE)."""
    with open(yaml_path, "r") as f:
        data = yaml.safe_load(f)
    count = 0
    for obj in data.get("world", {}).get("collision_objects", []):
        prims = obj.get("primitives", [])
        if prims and str(prims[0].get("type", "")).lower() in ("cylinder", "3"):
            if len(prims[0].get("dimensions", [])) == 2:
                count += 1
    if count == 0:
        return len(TARGET_POSES)
    if MAX_TARGETS_PER_SCENE is not None:
        return min(count, MAX_TARGETS_PER_SCENE)
    return count


def load_mbm_scene(scene, yaml_path, print_bounds=False):
    """Parse a MotionBenchMaker bookshelf_tall_ur5 YAML file, publish obstacles, and extract targets."""
    with open(yaml_path, "r") as f:
        data = yaml.safe_load(f)

    objects = data.get("world", {}).get("collision_objects", [])
    added = 0
    targets = []
    xs, ys, zs = [], [], []

    for obj in objects:
        obj_id = obj.get("id", f"obj_{added}")
        primitives = obj.get("primitives", [])
        poses = obj.get("primitive_poses", [])
        if not primitives or not poses:
            continue

        prim = primitives[0]
        pose_data = poses[0]
        p = PoseStamped()
        p.header.frame_id = "base_link"

        px, py, pz = pose_data["position"]
        tx = px * SCENE_SCALE + SCENE_OFFSET[0]
        ty = py * SCENE_SCALE + SCENE_OFFSET[1]
        tz = pz * SCENE_SCALE + SCENE_OFFSET[2]
        p.pose.position.x, p.pose.position.y, p.pose.position.z = tx, ty, tz

        (
            p.pose.orientation.x,
            p.pose.orientation.y,
            p.pose.orientation.z,
            p.pose.orientation.w,
        ) = pose_data["orientation"]

        xs.append(tx)
        ys.append(ty)
        zs.append(tz)

        ptype = str(prim.get("type", "")).lower()
        dims = [d * SCENE_SCALE for d in prim.get("dimensions", [])]

        if ptype in ("box", "1") and len(dims) == 3:
            scene.add_box(obj_id, p, size=tuple(dims))
            added += 1
        elif ptype in ("cylinder", "3") and len(dims) == 2:
            # MotionBenchMaker cylinder dims: [height, radius]
            height, radius = dims[0], dims[1]
            scene.add_cylinder(obj_id, p, height=height, radius=radius)
            added += 1

            # Offset along the direction from the cylinder toward base_link (0, 0)
            dist_xy = math.hypot(tx, ty)
            offset = radius + FRONT_CLEARANCE
            if dist_xy > 1e-4:
                gx = tx - (tx / dist_xy) * offset
                gy = ty - (ty / dist_xy) * offset
            else:
                gx, gy = tx - offset, ty
            targets.append((gx, gy, tz))

    # Add a floor pedestal directly under base_link
    pedestal = PoseStamped()
    pedestal.header.frame_id = "base_link"
    pedestal.pose.position.x = 0.0
    pedestal.pose.position.y = 0.0
    pedestal.pose.position.z = -0.235
    pedestal.pose.orientation.w = 1.0
    scene.add_box("robot_pedestal", pedestal, size=(0.25, 0.25, 0.42))

    if print_bounds and xs:
        print(
            f"[Scene Bounds] X: [{min(xs):.2f}, {max(xs):.2f}] m | "
            f"Y: [{min(ys):.2f}, {max(ys):.2f}] m | "
            f"Z: [{min(zs):.2f}, {max(zs):.2f}] m"
        )

    if MAX_TARGETS_PER_SCENE is not None and len(targets) > MAX_TARGETS_PER_SCENE:
        # Spread selection across shelf heights (sorted by Z) for diverse vertical testing
        targets.sort(key=lambda pt: pt[2])
        step = max(1, len(targets) // MAX_TARGETS_PER_SCENE)
        targets = targets[::step][:MAX_TARGETS_PER_SCENE]

    rospy.sleep(0.8)
    return added, targets


def compute_joint_path_length(trajectory):
    """Total Euclidean path length in 6-DOF joint space (radians)."""
    pts = trajectory.points
    if len(pts) < 2:
        return 0.0
    total = 0.0
    for p0, p1 in zip(pts, pts[1:]):
        sq_sum = sum((b - a) ** 2 for a, b in zip(p0.positions, p1.positions))
        total += math.sqrt(sq_sum)
    return total


def reset_server_state(harvest_srv):
    """Reset tracked state in harvest_pose_server.py so every trial starts identically."""
    req = HarvestPoseRequest()
    req.gripper_position = RESET_SENTINEL
    harvest_srv(req)


def publish_marker(pub, marker_id, pos, rgba):
    m = Marker()
    m.header.frame_id = "base_link"
    m.header.stamp = rospy.Time.now()
    m.ns = "mbm_points"
    m.id = marker_id
    m.type = Marker.SPHERE
    m.action = Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
    m.pose.orientation.w = 1.0
    m.scale.x = m.scale.y = m.scale.z = 0.06  # 6 cm sphere
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    pub.publish(m)


def main():
    rospy.init_node("mbm_ur10e_bookshelf_tall_benchmark")
    scene = moveit_commander.PlanningSceneInterface()
    arm_group = moveit_commander.MoveGroupCommander("arm_group")
    marker_pub = rospy.Publisher("/mbm_markers", Marker, queue_size=10)
    tf_buffer = tf2_ros.Buffer()
    tf_listener = tf2_ros.TransformListener(tf_buffer)
    rospy.sleep(0.5)

    # Stand the arm upright in RViz before starting
    upright_joints = [0.0, -1.5708, 0.0, -1.5708, 0.0, 0.0]
    arm_group.go(upright_joints, wait=True)
    arm_group.stop()
    rospy.sleep(1.0)

    rospy.loginfo("Waiting for /harvest_pose service...")
    rospy.wait_for_service("/harvest_pose", timeout=10.0)
    harvest_srv = rospy.ServiceProxy("/harvest_pose", HarvestPose)

    scene_files = [
        os.path.join(DATASET_DIR, f"scene{i:04d}.yaml")
        for i in SCENE_INDICES
        if os.path.exists(os.path.join(DATASET_DIR, f"scene{i:04d}.yaml"))
    ]

    rows = []
    trial_idx = 0

    if not scene_files:
        rospy.logwarn(
            "No scene*.yaml files found in %s. Falling back to fixed TARGET_POSES.",
            DATASET_DIR,
        )
        scene_files = [None]
        total_trials = len(TARGET_POSES)
        print(f"\nStarting benchmark: fallback mode (no scene files) = {total_trials} trials\n")
    else:
        total_trials = sum(count_scene_targets(p) for p in scene_files)
        print(
            f"\nStarting bookshelf_tall_ur5 benchmark: "
            f"{len(scene_files)} scenes = {total_trials} total trials\n"
        )

    for scene_idx, scene_path in enumerate(scene_files):
        clear_scene(scene)
        if scene_path is None:
            scene_name = "fixed_fallback"
            num_obs = 0
            scene_targets = TARGET_POSES
        else:
            scene_name = os.path.basename(scene_path)
            num_obs, scene_targets = load_mbm_scene(
                scene, scene_path, print_bounds=(scene_idx == 0)
            )
            if not scene_targets:
                scene_targets = TARGET_POSES

        print(f"--- Loaded {scene_name} ({num_obs} obstacles, {len(scene_targets)} targets) ---")

        for pose_idx, (x, y, z) in enumerate(scene_targets, start=1):
            trial_idx += 1
            reset_server_state(harvest_srv)

            # Offset target X back by TCP_OFFSET so the RG2 fingertips reach (x, y, z)
            req = HarvestPoseRequest()
            req.gripper_position = 0.0
            req.target_pose.position.x = x - TCP_OFFSET
            req.target_pose.position.y = y
            req.target_pose.position.z = z
            req.target_pose.orientation.w = 1.0

            # Move back to upright start pose before starting the planning timer
            arm_group.go(upright_joints, wait=True)
            arm_group.stop()

            # Publish Blue = RG2 gripper tip start, Red = target destination
            try:
                tip_pos = get_gripper_tip_pos(tf_buffer, tcp_offset=TCP_OFFSET)
                publish_marker(marker_pub, 0, tip_pos, (0.1, 0.4, 1.0, 1.0))
            except Exception as e:
                rospy.logwarn("TF lookup for gripper tip failed: %s", e)

            publish_marker(marker_pub, 1, (x, y, z), (1.0, 0.1, 0.1, 1.0))

            t0 = time.time()
            try:
                res = harvest_srv(req)
                plan_time = time.time() - t0
                success = bool(res.success)
                msg = res.message
                pts = len(res.trajectory.points) if success else 0
                joint_len = compute_joint_path_length(res.trajectory) if success else 0.0
                exec_time = (
                    res.trajectory.points[-1].time_from_start.to_sec()
                    if (success and pts > 0)
                    else 0.0
                )

                # Execute AFTER recording plan_time so animation does not skew planning_time_s
                if success and EXECUTE_IN_RVIZ:
                    robot_traj = RobotTrajectory()
                    robot_traj.joint_trajectory = res.trajectory
                    arm_group.execute(robot_traj, wait=True)
                    arm_group.stop()
            except rospy.ServiceException as e:
                plan_time = time.time() - t0
                success = False
                msg = f"ServiceException: {e}"
                pts, joint_len, exec_time = 0, 0.0, 0.0

            print(
                f"[{trial_idx:02d}/{total_trials}] {scene_name} | Pose {pose_idx} | "
                f"Target: ({x:.2f}, {y:.2f}, {z:.2f}) | "
                f"Success: {str(success):5s} | Time: {plan_time:.3f}s | "
                f"Pts: {pts:2d} | JointLen: {joint_len:.2f} rad | Exec: {exec_time:.2f}s"
            )

            rows.append({
                "scene": scene_name,
                "pose_id": pose_idx,
                "target_x": round(x, 4),
                "target_y": round(y, 4),
                "target_z": round(z, 4),
                "success": success,
                "planning_time_s": round(plan_time, 4),
                "waypoints": pts,
                "joint_path_length_rad": round(joint_len, 4),
                "execution_time_s": round(exec_time, 4),
                "message": msg,
            })

    # Save CSV
    fieldnames = [
        "scene", "pose_id", "target_x", "target_y", "target_z",
        "success", "planning_time_s", "waypoints",
        "joint_path_length_rad", "execution_time_s", "message",
    ]
    with open(OUTPUT_CSV, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    # Print summary metrics
    succeeded = [r for r in rows if r["success"]]
    n_ok = len(succeeded)
    rate = (100.0 * n_ok / len(rows)) if rows else 0.0

    print("\n================ BENCHMARK SUMMARY ================")
    print(f"Dataset:             {DATASET_DIR}")
    print(f"Total Trials:        {len(rows)}")
    print(f"Success Rate:        {n_ok}/{len(rows)} ({rate:.1f}%)")
    if n_ok > 0:
        print(f"Avg Planning Time:   {sum(r['planning_time_s'] for r in succeeded)/n_ok:.3f} s")
        print(f"Avg Waypoints:       {sum(r['waypoints'] for r in succeeded)/n_ok:.1f}")
        print(f"Avg Joint Path Len:  {sum(r['joint_path_length_rad'] for r in succeeded)/n_ok:.3f} rad")
        print(f"Avg Execution Time:  {sum(r['execution_time_s'] for r in succeeded)/n_ok:.3f} s")
    print(f"CSV Saved To:        {OUTPUT_CSV}")
    print("===================================================\n")


if __name__ == "__main__":
    main()
