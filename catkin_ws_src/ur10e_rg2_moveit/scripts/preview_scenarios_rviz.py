#!/usr/bin/env python3
"""
Interactive RViz Showcase for the 3-Tier Procedural Cluttered Tabletop Benchmark.
Visually demonstrates geometric approach freedom around the tomato (tx, ty, tz):
  - TCP-pivot orbit ring (radius = 0.2022 m)
  - 15-degree multi-angle approach fan (-90 deg to +90 deg):
      * Green rays = collision-free approach angles
      * Red rays   = blocked by clutter obstacles
  - Highlighted 0-deg nominal straight front arrow + cyan dot at the nominal
    0-deg wrist flange (ty - 0.2022 m), showing it clear in Tier 1 and inside/behind
    front_blocker in Tiers 2 & 3.

Uses the exact generate_scenarios(num_scenarios=20, seed=42) from
benchmark_cluttered_tabletop.py so every obstacle matches your real benchmark 1-to-1.

Usage:
  1. Launch MoveIt/RViz (demo.launch).
  2. In RViz:
       - Add -> MarkerArray -> Topic: /scenario_markers
       - Uncheck MotionPlanning -> Scene Geometry (hides flat green overlap)
  3. Run: python3 preview_scenarios_rviz-v2.py
  4. Press Enter to step through Tier 1, Tier 2, and Tier 3 from the same camera view.
"""

import math
import random
import sys
import rospy
import moveit_commander
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray


# ================= CONFIGURATION =================
BENCHMARK_SEED = 42
TCP_OFFSET = 0.2022

# Keep False to match the original benchmark's flat starting pose [0,0,0,0,0,0].
# Set True if you want the arm standing upright out of the way.
ARM_UPRIGHT = False

# Approach-freedom fan settings (15 deg steps matching V3 screening)
FAN_ANGLES_DEG = list(range(-90, 91, 15))
FAN_RAY_LENGTH = 0.30     # meters from tomato center
GRIPPER_MARGIN = 0.055    # half-width clearance margin for visual ray check (m)

TIER_META = {
    "offset_clutter": {
        "title": "Tier 1: Offset Clutter",
        "subtitle": "0 deg Front: CLEAR | Wide Side Clearance",
        "box_rgba":    (1.00, 0.78, 0.15, 0.90),  # Amber
        "pillar_rgba": (0.95, 0.88, 0.45, 0.85),  # Light Yellow
    },
    "front_blocked": {
        "title": "Tier 2: Front Blocked",
        "subtitle": "0 deg Front: BLOCKED | 1 Side Open for Yaw Swing",
        "box_rgba":    (1.00, 0.32, 0.12, 0.90),  # Orange-Red
        "pillar_rgba": (0.95, 0.60, 0.35, 0.85),  # Peach
    },
    "tight_corridor": {
        "title": "Tier 3: Tight Corridor",
        "subtitle": "0 deg Front: BLOCKED | Both Sides Pinched",
        "box_rgba":    (0.65, 0.28, 0.95, 0.90),  # Purple
        "pillar_rgba": (0.80, 0.55, 1.00, 0.85),  # Lavender
    },
}
# =================================================


def generate_scenarios(num_scenarios=20, seed=BENCHMARK_SEED):
    """Exact deterministic 3-tier generator from benchmark_cluttered_tabletop.py."""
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


def is_ray_blocked(tx, ty, angle_deg, obstacles, length=FAN_RAY_LENGTH, margin=GRIPPER_MARGIN, steps=30):
    """2D XY clearance check along an approach ray at angle_deg (0 deg = straight along +Y)."""
    rad = math.radians(angle_deg)
    for s in range(1, steps + 1):
        d = 0.04 + (length - 0.04) * (s / float(steps))
        px = tx + math.sin(rad) * d
        py = ty - math.cos(rad) * d
        for obs in obstacles:
            ox, oy, _ = obs["pos"]
            if obs["type"] == "box":
                hx = obs["size"][0] / 2.0 + margin
                hy = obs["size"][1] / 2.0 + margin
                if abs(px - ox) <= hx and abs(py - oy) <= hy:
                    return True
            else:
                r = obs["radius"] + margin
                if math.hypot(px - ox, py - oy) <= r:
                    return True
    return False


def clear_all(scene, marker_pub):
    scene.remove_world_object()
    m = Marker()
    m.action = Marker.DELETEALL
    marker_pub.publish(MarkerArray(markers=[m]))
    rospy.sleep(0.3)


def make_marker(frame_id, mid, mtype, pos, scale, rgba, text="", points=None):
    m = Marker()
    m.header.frame_id = frame_id
    m.header.stamp = rospy.Time.now()
    m.ns = "benchmark_showcase"
    m.id = mid
    m.type = mtype
    m.action = Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = scale
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    if text:
        m.text = text
    if points:
        m.points = points
    return m


def show_scenario(scene, frame_id, marker_pub, sc):
    clear_all(scene, marker_pub)
    markers = []
    mid = 0

    tier = sc["tier"]
    meta = TIER_META[tier]
    tx, ty, tz = sc["tomato_tcp"]

    # 1. Neutral Slate Table (marker only — no duplicate MoveIt box)
    markers.append(make_marker(
        frame_id, mid, Marker.CUBE, (0.0, 0.0, -0.05),
        (2.2, 2.2, 0.10), (0.24, 0.27, 0.30, 0.92)
    ))
    mid += 1

    # 2. Exact 3 Clutter Obstacles (markers only — no duplicate MoveIt meshes)
    for obs in sc["obstacles"]:
        if obs["type"] == "box":
            markers.append(make_marker(
                frame_id, mid, Marker.CUBE, obs["pos"], obs["size"], meta["box_rgba"]
            ))
        else:
            markers.append(make_marker(
                frame_id, mid, Marker.CYLINDER, obs["pos"],
                (obs["radius"] * 2.0, obs["radius"] * 2.0, obs["height"]),
                meta["pillar_rgba"],
            ))
        mid += 1

    # 3. Red Tomato Target Sphere (exact 0.06 m diameter)
    markers.append(make_marker(
        frame_id, mid, Marker.SPHERE, (tx, ty, tz),
        (0.06, 0.06, 0.06), (0.95, 0.10, 0.10, 1.0)
    ))
    mid += 1

    # 4. TCP-Pivot Orbit Ring (radius = 0.2022 m) at tomato height tz
    ring_pts = []
    for deg in range(-90, 91, 5):
        rad = math.radians(deg)
        ring_pts.append(Point(tx + math.sin(rad) * TCP_OFFSET, ty - math.cos(rad) * TCP_OFFSET, tz))
    markers.append(make_marker(
        frame_id, mid, Marker.LINE_STRIP, (0.0, 0.0, 0.0),
        (0.008, 0.0, 0.0), (0.85, 0.85, 0.85, 0.70), points=ring_pts
    ))
    mid += 1

    # 5. Multi-angle 15-deg approach fan (-90 deg to +90 deg)
    #    Green = open approach angle | Red = blocked by obstacle
    clear_count = 0
    front_blocked = is_ray_blocked(tx, ty, 0, sc["obstacles"])

    for deg in FAN_ANGLES_DEG:
        blocked = is_ray_blocked(tx, ty, deg, sc["obstacles"])
        if not blocked:
            clear_count += 1
        if deg == 0:
            continue  # Drawn separately as the thicker nominal 0-deg arrow below

        rad = math.radians(deg)
        start_pt = Point(tx + math.sin(rad) * FAN_RAY_LENGTH, ty - math.cos(rad) * FAN_RAY_LENGTH, tz)
        end_pt = Point(tx + math.sin(rad) * 0.035, ty - math.cos(rad) * 0.035, tz)
        rgba = (0.95, 0.20, 0.20, 0.45) if blocked else (0.15, 0.92, 0.35, 0.90)
        width = 0.006 if blocked else 0.011
        markers.append(make_marker(
            frame_id, mid, Marker.LINE_STRIP, (0.0, 0.0, 0.0),
            (width, 0.0, 0.0), rgba, points=[start_pt, end_pt]
        ))
        mid += 1

    # 6. Highlighted Nominal 0-deg Straight Front Arrow (length = TCP_OFFSET = 0.2022 m)
    flange_pos = (tx, ty - TCP_OFFSET, tz)
    front_rgba = (1.0, 0.15, 0.15, 1.0) if front_blocked else (0.10, 1.0, 0.30, 1.0)
    markers.append(make_marker(
        frame_id, mid, Marker.ARROW, (0.0, 0.0, 0.0),
        (0.016, 0.036, 0.045), front_rgba,
        points=[Point(*flange_pos), Point(tx, ty - 0.03, tz)]
    ))
    mid += 1

    # Cyan dot marking the exact nominal 0-deg wrist flange position (ty - 0.2022 m)
    markers.append(make_marker(
        frame_id, mid, Marker.SPHERE, flange_pos,
        (0.038, 0.038, 0.038), (0.0, 0.90, 1.0, 1.0)
    ))
    mid += 1

    # 7. Floating 3D Scene Name Only
    markers.append(make_marker(
        frame_id, mid, Marker.TEXT_VIEW_FACING, (tx, ty, 0.85),
        (0.0, 0.0, 0.09), (1.0, 1.0, 1.0, 1.0), text=meta["title"]
    ))
    mid += 1

    marker_pub.publish(MarkerArray(markers=markers))
    rospy.sleep(0.4)


def main():
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("benchmark_showcase_rviz", anonymous=True)

    arm_group = moveit_commander.MoveGroupCommander("arm_group")
    frame_id = arm_group.get_planning_frame()
    scene = moveit_commander.PlanningSceneInterface()
    marker_pub = rospy.Publisher("/scenario_markers", MarkerArray, queue_size=1, latch=True)
    rospy.sleep(0.5)

    if ARM_UPRIGHT:
        arm_group.go([0.0, -1.5708, 0.0, -1.5708, 0.0, 0.0], wait=True)
    else:
        arm_group.go([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], wait=True)
    arm_group.stop()

    all_scenarios = generate_scenarios(num_scenarios=20, seed=BENCHMARK_SEED)

    # First representative scene from each tier: Scene #1, Scene #6, Scene #16
    reps = [
        next(s for s in all_scenarios if s["tier"] == tier)
        for tier in ("offset_clutter", "front_blocked", "tight_corridor")
    ]

    print("\n=== 3-Tier Approach-Freedom RViz Showcase (seed=42) ===")
    print("In RViz:")
    print("  1. Add -> MarkerArray -> Topic: /scenario_markers")
    print("  2. Uncheck MotionPlanning -> Scene Geometry (hides flat green overlap)")
    print("Legend:")
    print("  - Red Sphere   = Tomato TCP target")
    print("  - Cyan Dot     = Nominal 0-deg wrist flange (0.2022 m in front)")
    print("  - White Arc    = TCP-pivot orbit (radius 0.2022 m)")
    print("  - Green Rays   = Clear 15-deg approach angles")
    print("  - Red Rays     = Blocked approach angles\n")

    for sc in reps:
        show_scenario(scene, frame_id, marker_pub, sc)
        input(
            "Showing [{} - Scene #{}]. Capture screenshot, then press Enter...".format(
                TIER_META[sc["tier"]]["title"], sc["id"]
            )
        )

    clear_all(scene, marker_pub)
    print("Done!")


if __name__ == "__main__":
    main()