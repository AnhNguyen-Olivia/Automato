#!/usr/bin/env python3
"""
3-Version Procedural Cluttered Tabletop Benchmark for UR10e + RG2 (/harvest_pose).
Adapts MotionBenchMaker's perturbed-scene methodology to the UR10e workspace.

Run each server version (one at a time):
  python3 benchmark_cluttered_tabletop.py --version V1 --scenarios 20 --trials 10
  python3 benchmark_cluttered_tabletop.py --version V2 --scenarios 20 --trials 10
  python3 benchmark_cluttered_tabletop.py --version V3 --scenarios 20 --trials 10

Compare all 3 CSVs side-by-side (overall + per-tier breakdown):
  python3 benchmark_cluttered_tabletop.py --compare benchmark_V1.csv benchmark_V2.csv benchmark_V3.csv
"""

import argparse
import csv
import math
import os
import random
import statistics
import sys
import time

import geometry_msgs.msg
import moveit_commander
import rospy
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene, GetPlanningSceneRequest
from tf.transformations import quaternion_from_euler
from ur10e_rg2_moveit.srv import HarvestPose, HarvestPoseRequest
from visualization_msgs.msg import Marker


# Must match harvest_pose_server_v*.py
TCP_OFFSET = 0.2022
RESET_SENTINEL_CMD = -999.0
GRIPPER_OPEN_CMD = -0.2284
BENCHMARK_SEED = 42

WRIST_JOINTS = {"wrist_1_joint", "wrist_2_joint", "wrist_3_joint"}
MOVING_ARM_LINKS = {
    "shoulder_link",
    "upper_arm_link",
    "forearm_link",
    "wrist_1_link",
    "wrist_2_link",
    "wrist_3_link",
}
TIER_ORDER = ["offset_clutter", "front_blocked", "tight_corridor"]


def generate_scenarios(num_scenarios=20, seed=BENCHMARK_SEED):
    """Deterministically generate 3-tier cluttered tabletop scenarios."""
    rng = random.Random(seed)
    scenarios = []

    n_tier1 = max(1, round(num_scenarios * 0.25))
    n_tier3 = max(1, round(num_scenarios * 0.25))
    n_tier2 = max(0, num_scenarios - n_tier1 - n_tier3)
    tier_list = (
        ["offset_clutter"] * n_tier1
        + ["front_blocked"] * n_tier2
        + ["tight_corridor"] * n_tier3
    )[:num_scenarios]

    for idx, tier in enumerate(tier_list):
        tx = rng.uniform(-0.18, 0.18)
        ty = rng.uniform(0.62, 0.78)
        tz = rng.uniform(0.26, 0.42)
        side = rng.choice([-1.0, 1.0])

        obstacles = []

        if tier == "offset_clutter":
            h_front = rng.uniform(0.50, 0.60)
            obstacles.append({
                "name": "front_blocker",
                "type": "box",
                "pos": (
                    tx + side * rng.uniform(0.15, 0.19),
                    ty - rng.uniform(0.20, 0.25),
                    h_front / 2.0,
                ),
                "size": (0.12, 0.10, h_front),
            })
            h_s1 = rng.uniform(0.50, 0.60)
            obstacles.append({
                "name": "side_pillar_1",
                "type": "cylinder",
                "pos": (
                    tx - side * rng.uniform(0.26, 0.34),
                    ty + rng.uniform(-0.06, 0.08),
                    h_s1 / 2.0,
                ),
                "height": h_s1,
                "radius": 0.045,
            })
            h_rear = rng.uniform(0.52, 0.62)
            obstacles.append({
                "name": "rear_pillar",
                "type": "cylinder",
                "pos": (
                    tx + side * rng.uniform(0.10, 0.24),
                    ty + rng.uniform(0.24, 0.32),
                    h_rear / 2.0,
                ),
                "height": h_rear,
                "radius": 0.05,
            })

        elif tier == "front_blocked":
            h_front = rng.uniform(0.54, 0.62)
            obstacles.append({
                "name": "front_blocker",
                "type": "box",
                "pos": (
                    tx + rng.uniform(-0.03, 0.03),
                    ty - rng.uniform(0.19, 0.23),
                    h_front / 2.0,
                ),
                "size": (0.14, 0.12, h_front),
            })
            h_s1 = rng.uniform(0.52, 0.62)
            obstacles.append({
                "name": "side_pillar_1",
                "type": "cylinder",
                "pos": (
                    tx + side * rng.uniform(0.22, 0.27),
                    ty + rng.uniform(-0.08, 0.06),
                    h_s1 / 2.0,
                ),
                "height": h_s1,
                "radius": 0.045,
            })
            h_rear = rng.uniform(0.54, 0.64)
            obstacles.append({
                "name": "rear_pillar",
                "type": "cylinder",
                "pos": (
                    tx - side * rng.uniform(0.24, 0.32),
                    ty + rng.uniform(0.20, 0.28),
                    h_rear / 2.0,
                ),
                "height": h_rear,
                "radius": 0.05,
            })

        else:  # tight_corridor
            h_front = rng.uniform(0.56, 0.64)
            obstacles.append({
                "name": "front_blocker",
                "type": "box",
                "pos": (
                    tx + rng.uniform(-0.02, 0.02),
                    ty - rng.uniform(0.19, 0.22),
                    h_front / 2.0,
                ),
                "size": (0.15, 0.12, h_front),
            })
            h_s1 = rng.uniform(0.54, 0.64)
            obstacles.append({
                "name": "side_pillar_1",
                "type": "cylinder",
                "pos": (
                    tx + side * rng.uniform(0.18, 0.22),
                    ty + rng.uniform(-0.05, 0.05),
                    h_s1 / 2.0,
                ),
                "height": h_s1,
                "radius": 0.05,
            })
            h_s2 = rng.uniform(0.54, 0.62)
            obstacles.append({
                "name": "side_pillar_2",
                "type": "cylinder",
                "pos": (
                    tx - side * rng.uniform(0.28, 0.34),
                    ty + rng.uniform(-0.14, -0.06),
                    h_s2 / 2.0,
                ),
                "height": h_s2,
                "radius": 0.045,
            })

        scenarios.append({
            "id": idx + 1,
            "tier": tier,
            "tomato_tcp": (tx, ty, tz),
            "obstacles": obstacles,
        })

    return scenarios


def make_nominal_flange_pose(tomato_tcp):
    """
    Build nominal horizontal approach flange pose (flange +X pointing along +Y).
    harvest_pose_server pivots around p_tcp = p_flange + R @ [TCP_OFFSET, 0, 0].
    """
    tx, ty, tz = tomato_tcp
    qx, qy, qz, qw = quaternion_from_euler(0.0, 0.0, math.pi / 2.0)

    pose = geometry_msgs.msg.Pose()
    pose.position.x = float(tx)
    pose.position.y = float(ty - TCP_OFFSET)
    pose.position.z = float(tz)
    pose.orientation.x = float(qx)
    pose.orientation.y = float(qy)
    pose.orientation.z = float(qz)
    pose.orientation.w = float(qw)
    return pose


def compute_trajectory_metrics(traj):
    """Compute unweighted joint path length (rad), wrist spin (deg), and waypoint count."""
    pts = traj.points
    names = list(traj.joint_names)
    if not pts:
        return 0.0, 0.0, 0.0, 0.0, 0

    total_rad = 0.0
    wrist_rad = 0.0
    wrist3_rad = 0.0
    per_joint_rad = {n: 0.0 for n in names}

    for p0, p1 in zip(pts, pts[1:]):
        for jname, q0, q1 in zip(names, p0.positions, p1.positions):
            dq = abs(q1 - q0)
            total_rad += dq
            per_joint_rad[jname] = per_joint_rad.get(jname, 0.0) + dq
            if jname in WRIST_JOINTS:
                wrist_rad += dq
            if jname == "wrist_3_joint":
                wrist3_rad += dq

    max_single_deg = math.degrees(max(per_joint_rad.values(), default=0.0))
    return (
        total_rad,
        math.degrees(wrist_rad),
        math.degrees(wrist3_rad),
        max_single_deg,
        len(pts),
    )


def check_acm_integrity(get_scene_srv):
    """Warn if the server accidentally disabled arm-link collisions with clutter obstacles."""
    try:
        req = GetPlanningSceneRequest()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        acm = get_scene_srv(req).scene.allowed_collision_matrix
        if "front_blocker" not in acm.entry_names:
            return True

        obs_idx = acm.entry_names.index("front_blocker")
        bypassed = []
        for link in MOVING_ARM_LINKS:
            if link in acm.entry_names:
                l_idx = acm.entry_names.index(link)
                if acm.entry_values[obs_idx].enabled[l_idx]:
                    bypassed.append(link)

        if bypassed:
            rospy.logerr(
                "[ACM WARNING] Collisions with 'front_blocker' are DISABLED for arm links: %s. "
                "Patch BASE_LINKS and prepare_scene() in this server before trusting results!",
                bypassed,
            )
            return False
        return True
    except Exception as e:
        rospy.logwarn("Could not inspect ACM: %s", e)
        return True


def wait_for_scene_objects(scene, expected_names, timeout=3.0):
    expected = set(expected_names)
    t0 = time.time()
    while time.time() - t0 < timeout:
        known = set(scene.get_known_object_names())
        if expected.issubset(known):
            return True
        rospy.sleep(0.05)
    return False


def load_scenario_into_scene(scene, frame_id, scenario, marker_pub):
    """Clear previous objects, spawn Table + 3 clutter obstacles, and publish tomato marker."""
    scene.remove_world_object()
    rospy.sleep(0.15)

    # 1. Table (named "Table" so server prepare_scene allows base contact)
    table_pose = geometry_msgs.msg.PoseStamped()
    table_pose.header.frame_id = frame_id
    table_pose.pose.position.x = 0.0
    table_pose.pose.position.y = 0.0
    table_pose.pose.position.z = -0.05
    table_pose.pose.orientation.w = 1.0
    scene.add_box("Table", table_pose, size=(2.2, 2.2, 0.10))

    expected = ["Table"]

    # 2. Clutter obstacles
    for obs in scenario["obstacles"]:
        ps = geometry_msgs.msg.PoseStamped()
        ps.header.frame_id = frame_id
        ps.pose.position.x = float(obs["pos"][0])
        ps.pose.position.y = float(obs["pos"][1])
        ps.pose.position.z = float(obs["pos"][2])
        ps.pose.orientation.w = 1.0

        if obs["type"] == "box":
            scene.add_box(obs["name"], ps, size=obs["size"])
        else:
            scene.add_cylinder(obs["name"], ps, obs["height"], obs["radius"])
        expected.append(obs["name"])

    wait_for_scene_objects(scene, expected, timeout=3.0)

    # 3. Publish tomato sphere marker for RViz inspection / screenshots
    m = Marker()
    m.header.frame_id = frame_id
    m.header.stamp = rospy.Time.now()
    m.ns = "benchmark_tomato"
    m.id = 0
    m.type = Marker.SPHERE
    m.action = Marker.ADD
    m.pose.position.x = scenario["tomato_tcp"][0]
    m.pose.position.y = scenario["tomato_tcp"][1]
    m.pose.position.z = scenario["tomato_tcp"][2]
    m.pose.orientation.w = 1.0
    m.scale.x = 0.06
    m.scale.y = 0.06
    m.scale.z = 0.06
    m.color.r = 0.95
    m.color.g = 0.15
    m.color.b = 0.15
    m.color.a = 1.0
    marker_pub.publish(m)


def fmt_mean_sd(mean_val, sd_val, decimals=2):
    if math.isnan(mean_val):
        return "-"
    return "{:.{d}f} +/- {:.{d}f}".format(mean_val, sd_val, d=decimals)


def fmt_val(val, decimals=2):
    if math.isnan(val):
        return "-"
    return "{:.{d}f}".format(val, d=decimals)


def summarize_csv(csv_path):
    """Compute overall metrics, per-tier success rates, and within-scenario stability."""
    rows = []
    with open(csv_path, "r", newline="") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows.append(r)

    if not rows:
        return None

    version = rows[0]["version"]
    total_runs = len(rows)
    ok_rows = [r for r in rows if r["success"] == "True"]
    success_rate = 100.0 * len(ok_rows) / total_runs

    def safe_stats(vals):
        if not vals:
            return float("nan"), float("nan")
        if len(vals) == 1:
            return vals[0], 0.0
        return statistics.mean(vals), statistics.stdev(vals)

    all_times = [float(r["planning_time_s"]) for r in rows]
    ok_times = [float(r["planning_time_s"]) for r in ok_rows]
    path_rads = [float(r["total_joint_path_rad"]) for r in ok_rows]
    wrist_degs = [float(r["wrist_spin_deg"]) for r in ok_rows]
    wrist3_degs = [float(r["wrist3_spin_deg"]) for r in ok_rows]
    waypoints = [int(r["num_waypoints"]) for r in ok_rows]

    # Within-scenario repeatability (average SD across repeated trials on the SAME scene)
    by_scene = {}
    for r in ok_rows:
        by_scene.setdefault(r["scenario_id"], []).append(r)

    scene_path_sds = [
        statistics.stdev([float(x["total_joint_path_rad"]) for x in grp])
        for grp in by_scene.values()
        if len(grp) >= 2
    ]

    # Per-tier success rate
    tier_success = {}
    for tier in TIER_ORDER:
        t_rows = [r for r in rows if r["tier"] == tier]
        if t_rows:
            t_ok = sum(1 for r in t_rows if r["success"] == "True")
            tier_success[tier] = 100.0 * t_ok / len(t_rows)
        else:
            tier_success[tier] = float("nan")

    t_ok_mean, t_ok_sd = safe_stats(ok_times)
    t_all_mean, _ = safe_stats(all_times)
    p_mean, p_sd = safe_stats(path_rads)
    w_mean, w_sd = safe_stats(wrist_degs)
    w3_mean, _ = safe_stats(wrist3_degs)
    wp_mean, _ = safe_stats(waypoints)

    return {
        "version": version,
        "runs": total_runs,
        "success_pct": success_rate,
        "time_ok_mean": t_ok_mean,
        "time_ok_sd": t_ok_sd,
        "time_all_mean": t_all_mean,
        "path_rad_mean": p_mean,
        "path_rad_sd": p_sd,
        "wrist_deg_mean": w_mean,
        "wrist_deg_sd": w_sd,
        "wrist3_deg_mean": w3_mean,
        "waypoints_mean": wp_mean,
        "stability_path_sd": statistics.mean(scene_path_sds) if scene_path_sds else float("nan"),
        "tier_success": tier_success,
    }


def print_comparison_table(csv_paths):
    summaries = []
    for path in csv_paths:
        if not os.path.exists(path):
            print("File not found: {}".format(path))
            continue
        s = summarize_csv(path)
        if s:
            summaries.append(s)

    if not summaries:
        print("No valid CSV data to display.")
        return

    # 1. Overall table
    header = (
        "{:<8} | {:>9} | {:>15} | {:>11} | {:>15} | {:>15} | {:>9} | {:>14}"
    ).format(
        "Version",
        "Success %",
        "Time OK (s)",
        "Time All(s)",
        "Path (rad)",
        "Wrist (deg)",
        "Waypoints",
        "Repeat SD(rad)",
    )
    print("\n=== OVERALL BENCHMARK COMPARISON ===")
    print("=" * len(header))
    print(header)
    print("-" * len(header))
    for s in summaries:
        print(
            "{:<8} | {:>8.1f}% | {:>15} | {:>11} | {:>15} | {:>15} | {:>9} | {:>14}".format(
                s["version"],
                s["success_pct"],
                fmt_mean_sd(s["time_ok_mean"], s["time_ok_sd"], 2),
                fmt_val(s["time_all_mean"], 2),
                fmt_mean_sd(s["path_rad_mean"], s["path_rad_sd"], 2),
                fmt_mean_sd(s["wrist_deg_mean"], s["wrist_deg_sd"], 1),
                fmt_val(s["waypoints_mean"], 1),
                fmt_val(s["stability_path_sd"], 3),
            )
        )
    print("=" * len(header))

    # 2. Per-tier success rate table
    t_header = "{:<8} | {:>16} | {:>16} | {:>16}".format(
        "Version", "Offset Clutter", "Front Blocked", "Tight Corridor"
    )
    print("\n=== SUCCESS RATE BY DIFFICULTY TIER ===")
    print("=" * len(t_header))
    print(t_header)
    print("-" * len(t_header))
    for s in summaries:
        ts = s["tier_success"]
        print(
            "{:<8} | {:>15} | {:>15} | {:>15}".format(
                s["version"],
                "{:.1f}%".format(ts["offset_clutter"]) if not math.isnan(ts["offset_clutter"]) else "-",
                "{:.1f}%".format(ts["front_blocked"]) if not math.isnan(ts["front_blocked"]) else "-",
                "{:.1f}%".format(ts["tight_corridor"]) if not math.isnan(ts["tight_corridor"]) else "-",
            )
        )
    print("=" * len(t_header) + "\n")


def run_benchmark(args):
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("cluttered_tabletop_benchmark", anonymous=True)

    arm_group = moveit_commander.MoveGroupCommander("arm_group")
    frame_id = arm_group.get_planning_frame()
    try:
        scene = moveit_commander.PlanningSceneInterface(synchronous=True)
    except TypeError:
        scene = moveit_commander.PlanningSceneInterface()

    marker_pub = rospy.Publisher("/tomato_marker", Marker, queue_size=1, latch=True)

    rospy.loginfo("Waiting for /harvest_pose and /get_planning_scene services...")
    rospy.wait_for_service("harvest_pose", timeout=15.0)
    rospy.wait_for_service("/get_planning_scene", timeout=10.0)
    harvest_srv = rospy.ServiceProxy("harvest_pose", HarvestPose)
    get_scene_srv = rospy.ServiceProxy("/get_planning_scene", GetPlanningScene)
    rospy.sleep(0.5)

    scenarios = generate_scenarios(num_scenarios=args.scenarios, seed=args.seed)
    out_csv = args.output or "benchmark_{}.csv".format(args.version)

    fieldnames = [
        "version",
        "scenario_id",
        "tier",
        "trial",
        "success",
        "planning_time_s",
        "total_joint_path_rad",
        "wrist_spin_deg",
        "wrist3_spin_deg",
        "max_single_joint_deg",
        "num_waypoints",
        "message",
    ]

    rospy.loginfo(
        "Starting benchmark [%s]: %d scenarios x %d trials = %d queries -> %s",
        args.version,
        len(scenarios),
        args.trials,
        len(scenarios) * args.trials,
        out_csv,
    )

    acm_checked = False

    with open(out_csv, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()

        for sc in scenarios:
            load_scenario_into_scene(scene, frame_id, sc, marker_pub)
            target_pose = make_nominal_flange_pose(sc["tomato_tcp"])

            for trial in range(1, args.trials + 1):
                reset_req = HarvestPoseRequest()
                reset_req.gripper_position = RESET_SENTINEL_CMD
                harvest_srv(reset_req)

                req = HarvestPoseRequest()
                req.target_pose = target_pose
                req.gripper_position = GRIPPER_OPEN_CMD

                t0 = time.perf_counter()
                try:
                    res = harvest_srv(req)
                    elapsed = time.perf_counter() - t0
                except rospy.ServiceException as e:
                    elapsed = time.perf_counter() - t0
                    writer.writerow({
                        "version": args.version,
                        "scenario_id": sc["id"],
                        "tier": sc["tier"],
                        "trial": trial,
                        "success": False,
                        "planning_time_s": round(elapsed, 4),
                        "total_joint_path_rad": "",
                        "wrist_spin_deg": "",
                        "wrist3_spin_deg": "",
                        "max_single_joint_deg": "",
                        "num_waypoints": 0,
                        "message": "ServiceException: {}".format(e),
                    })
                    continue

                if not acm_checked:
                    check_acm_integrity(get_scene_srv)
                    acm_checked = True

                if res.success and res.trajectory.points:
                    tot_rad, w_deg, w3_deg, max_deg, n_pts = compute_trajectory_metrics(
                        res.trajectory
                    )
                else:
                    tot_rad, w_deg, w3_deg, max_deg, n_pts = "", "", "", "", 0

                writer.writerow({
                    "version": args.version,
                    "scenario_id": sc["id"],
                    "tier": sc["tier"],
                    "trial": trial,
                    "success": bool(res.success),
                    "planning_time_s": round(elapsed, 4),
                    "total_joint_path_rad": round(tot_rad, 4) if tot_rad != "" else "",
                    "wrist_spin_deg": round(w_deg, 2) if w_deg != "" else "",
                    "wrist3_spin_deg": round(w3_deg, 2) if w3_deg != "" else "",
                    "max_single_joint_deg": round(max_deg, 2) if max_deg != "" else "",
                    "num_waypoints": n_pts,
                    "message": res.message,
                })
                f.flush()

                rospy.loginfo(
                    "[%s] Scene %02d (%s) Trial %02d/%02d | ok=%-5s | t=%.2fs | path=%s rad | wrist=%s deg",
                    args.version,
                    sc["id"],
                    sc["tier"],
                    trial,
                    args.trials,
                    res.success,
                    elapsed,
                    "{:.2f}".format(tot_rad) if tot_rad != "" else "-",
                    "{:.1f}".format(w_deg) if w_deg != "" else "-",
                )

    print_comparison_table([out_csv])


def main():
    parser = argparse.ArgumentParser(description="UR10e 3-Version Cluttered Tabletop Benchmark")
    parser.add_argument("--version", default="V3", help="Label for this server version (V1, V2, or V3)")
    parser.add_argument("--scenarios", type=int, default=20, help="Number of cluttered scenes (default: 20)")
    parser.add_argument("--trials", type=int, default=10, help="Repeated trials per scene (default: 10)")
    parser.add_argument("--seed", type=int, default=BENCHMARK_SEED, help="Random seed (default: 42)")
    parser.add_argument("--output", default=None, help="Output CSV path (default: benchmark_<version>.csv)")
    parser.add_argument(
        "--compare",
        nargs="+",
        default=None,
        help="Compare saved CSV files side-by-side instead of running ROS queries",
    )
    args = parser.parse_args()

    if args.compare:
        print_comparison_table(args.compare)
    else:
        run_benchmark(args)


if __name__ == "__main__":
    main()