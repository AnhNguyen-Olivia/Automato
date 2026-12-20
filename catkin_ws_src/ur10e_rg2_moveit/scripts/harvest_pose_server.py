#!/usr/bin/env python3

import rospy
import moveit_commander
import sys
import math
import geometry_msgs.msg
import numpy as np
import copy
from moveit_msgs.msg import (
    RobotState,
    PlanningScene,
    PlanningSceneComponents,
    AllowedCollisionEntry,
    OrientationConstraint,
    Constraints,
    MoveItErrorCodes,
)
from moveit_msgs.srv import (
    GetPlanningScene,
    GetPlanningSceneRequest,
    ApplyPlanningScene,
    GetStateValidity,
    GetStateValidityRequest,
    GetPositionIK,
    GetPositionIKRequest,
)
from ur10e_rg2_moveit.srv import HarvestPose, HarvestPoseResponse
from trajectory_msgs.msg import JointTrajectoryPoint
from tf.transformations import quaternion_from_euler, quaternion_multiply, quaternion_matrix
from sensor_msgs.msg import JointState

# Unity must send a gripper_position below this value to request a state reset
# (e.g. -999). Normal finger angles (grip_open = -0.2284, grip_close = 0.7853)
# are all above it, so they no longer trigger a reset by accident.
RESET_SENTINEL = -100.0

# Max allowed joint change between two consecutive Cartesian points (rad).
# With 5 mm steps anything bigger than this is almost certainly an IK flip.
MAX_JOINT_JUMP = 0.2

BASE_LINKS = ["base_link", "base_link_inertia", "base"]

ARM_JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# Bent-elbow "rest-ready" pose (radians) for the next harvest cycle.
# Adjust shoulder_pan_joint if your workspace is rotated relative to base_link.
REST_READY_JOINTS = {
    "shoulder_pan_joint":  0.0,      #   0 deg: faces forward toward workspace
    "shoulder_lift_joint": -2.18,    # -125 deg: upper arm angled back ~35 deg from vertical
    "elbow_joint":          1.92,    # +110 deg: forearm bent forward/upward
    "wrist_1_joint":       -1.31,    #  -75 deg: levels the wrist
    "wrist_2_joint":       -1.5708,  #  -90 deg: points tool flange out/down
    "wrist_3_joint":        0.0,     #    0 deg: neutral gripper roll
}

JOINT_SPIN_WEIGHTS = {
    "shoulder_pan_joint": 1.4,
    "shoulder_lift_joint": 1.0,
    "elbow_joint": 1.0,
    "wrist_1_joint": 1.2,
    "wrist_2_joint": 1.2,
    "wrist_3_joint": 1.5,
}

ANGLE_TIEBREAKER_WEIGHT = 0.008


def normalize_joint_state(robot_state):
    """Ensure joint_state.position matches joint_state.name length (avoids 12 vs 6 errors)."""
    names = list(robot_state.joint_state.name)
    positions = list(robot_state.joint_state.position)
    if len(positions) != len(names):
        pos_map = {n: p for n, p in zip(names, positions)}
        robot_state.joint_state.position = [pos_map.get(n, 0.0) for n in names]
    return robot_state


def pose_distance(p1, p2):
    return math.sqrt(
        (p1.x - p2.x) ** 2 + (p1.y - p2.y) ** 2 + (p1.z - p2.z) ** 2
    )


def max_joint_jump(traj):
    """Largest single-joint change between consecutive trajectory points."""
    pts = traj.joint_trajectory.points
    return max(
        (max(abs(a - b) for a, b in zip(p1.positions, p0.positions))
         for p0, p1 in zip(pts, pts[1:])),
        default=0.0,
    )


def compute_ik_spin_cost(start_arm_map, goal_arm_map, angle_deg=0.0):
    """Lower-bound spin cost from direct weighted joint distance between start and IK goal."""
    joint_travel = 0.0
    for jname in ARM_JOINT_NAMES:
        q0 = start_arm_map.get(jname, 0.0)
        q1 = goal_arm_map.get(jname, 0.0)
        joint_travel += JOINT_SPIN_WEIGHTS.get(jname, 1.0) * abs(q1 - q0)
    return joint_travel + ANGLE_TIEBREAKER_WEIGHT * abs(angle_deg)


def compute_spin_cost(traj, angle_deg=0.0):
    """Score a trajectory by weighted joint rotation (lower = smoother, less spinning)."""
    pts = traj.joint_trajectory.points
    if len(pts) == 0:
        return float("inf")
    if len(pts) == 1:
        return ANGLE_TIEBREAKER_WEIGHT * abs(angle_deg)

    names = traj.joint_trajectory.joint_names
    joint_travel = 0.0
    for p0, p1 in zip(pts, pts[1:]):
        for jname, q0, q1 in zip(names, p0.positions, p1.positions):
            joint_travel += JOINT_SPIN_WEIGHTS.get(jname, 1.0) * abs(q1 - q0)

    return joint_travel + ANGLE_TIEBREAKER_WEIGHT * abs(angle_deg)


def set_allowed(acm, a, b, allowed=True):
    for n in (a, b):
        if n not in acm.entry_names:
            acm.entry_names.append(n)
            for row in acm.entry_values:
                row.enabled.append(False)
            acm.entry_values.append(
                AllowedCollisionEntry(enabled=[False] * len(acm.entry_names)))
    i, j = acm.entry_names.index(a), acm.entry_names.index(b)
    acm.entry_values[i].enabled[j] = allowed
    acm.entry_values[j].enabled[i] = allowed


def allow_base_on_objects(object_ids):
    """Let the robot base touch the given scene objects (e.g. the table)."""
    if not object_ids:
        return
    rospy.wait_for_service("/get_planning_scene", timeout=5.0)
    rospy.wait_for_service("/apply_planning_scene", timeout=5.0)
    get = rospy.ServiceProxy("/get_planning_scene", GetPlanningScene)
    apply_scene = rospy.ServiceProxy("/apply_planning_scene", ApplyPlanningScene)

    req = GetPlanningSceneRequest()
    req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
    acm = get(req).scene.allowed_collision_matrix

    for obj in object_ids:
        for link in BASE_LINKS:
            set_allowed(acm, obj, link, True)

    scene = PlanningScene(is_diff=True, allowed_collision_matrix=acm)
    apply_scene(scene)


class HarvestPoseServer:
    def generate_new_node_birrt_apf(self, x_near, x_rand, x_goal, rho, k_p):
        """
        BiRRT-APF Node Generation integrating the attraction function.
        Based on Eq. (10): x_new = x_near + rho * unit(x_rand - x_near) + rho * k_p * unit(x_goal - x_near)
        """
        x_near_np = np.array(x_near)
        x_rand_np = np.array(x_rand)
        x_goal_np = np.array(x_goal)

        # Random growth vector
        rand_dist = np.linalg.norm(x_rand_np - x_near_np)
        if rand_dist > 0:
            r_n = rho * ((x_rand_np - x_near_np) / rand_dist)
        else:
            r_n = np.zeros(len(x_near))

        # APF Target attraction vector
        goal_dist = np.linalg.norm(x_goal_np - x_near_np)
        if goal_dist > 0:
            g_n = rho * k_p * ((x_goal_np - x_near_np) / goal_dist)
        else:
            g_n = np.zeros(len(x_near))

        # Calculate new node configuration
        x_new = x_near_np + r_n + g_n
        return x_new.tolist()

    def check_line_validity(self, q1, q2, start_state, steps=None):
        """Collision detection for the path pruning algorithm."""
        q1_np = np.array(q1)
        q2_np = np.array(q2)

        if steps is None:
            steps = max(20, int(np.linalg.norm(q2_np - q1_np) / 0.02))

        base_st = copy.deepcopy(start_state)
        normalize_joint_state(base_st)

        name_to_idx = {n: idx for idx, n in enumerate(base_st.joint_state.name)}

        for i in range(1, steps + 1):
            interpolated_q = q1_np + (q2_np - q1_np) * (i / float(steps))

            st = copy.deepcopy(base_st)
            positions = list(st.joint_state.position)
            for jname, val in zip(ARM_JOINT_NAMES, interpolated_q):
                if jname in name_to_idx:
                    positions[name_to_idx[jname]] = float(val)
            st.joint_state.position = positions

            r = GetStateValidityRequest()
            r.robot_state = st
            r.group_name = "arm_group"

            # Use the persistent proxy initialized in __init__
            try:
                res = self.state_validity_srv(r)
                if not res.valid:
                    return False
            except rospy.ServiceException as e:
                rospy.logwarn("Service call failed: %s", e)
                return False

        return True  # Collision-free path

    def _joint_state_cb(self, msg):
        for name, pos in zip(msg.name, msg.position):
            if name in ARM_JOINT_NAMES:
                self.live_joint_map[name] = float(pos)

    def has_live_arm_joints(self):
        return all(j in self.live_joint_map for j in ARM_JOINT_NAMES)

    def make_live_start_state(self):
        """Build a MoveIt RobotState using the latest live /joint_states from Unity."""
        state = self.arm_group.get_current_state()
        normalize_joint_state(state)
        names = list(state.joint_state.name)
        positions = list(state.joint_state.position)
        for jname, val in self.live_joint_map.items():
            if jname in names:
                positions[names.index(jname)] = val
        state.joint_state.position = positions
        return state

    def get_key_points_pruning(self, trajectory_points, start_state):
        """
        Path pruning based on the triangle inequality principle (Algorithm 5).
        Connects nodes that can be directly connected and removes intermediate redundant nodes.
        """
        if len(trajectory_points) <= 2:
            return trajectory_points

        # Extract joint positions from the MoveIt trajectory points
        path = [list(pt.positions) for pt in trajectory_points]

        keypoints = [path[-1]]  # Start from x_goal
        x1_idx = len(path) - 1
        x2_idx = x1_idx

        while x2_idx > 0:
            if x2_idx == x1_idx:
                # Adjacent points from MoveIt's plan: always step forward to prevent an infinite loop
                x2_idx -= 1
                continue

            # Check if the line from current keypoint to a previous node is collision-free
            if not self.check_line_validity(path[x1_idx], path[x2_idx - 1], start_state):
                keypoints.append(path[x2_idx])
                x1_idx = x2_idx
            else:
                x2_idx -= 1

        keypoints.append(path[0])  # Add x_init
        keypoints.reverse()  # Reverse to go from start to goal

        # Reconstruct trajectory messages from the pruned joint configurations
        pruned_trajectory = []
        for i, q in enumerate(keypoints):
            pt = JointTrajectoryPoint()
            pt.positions = q
            # Time constraints will need recalculating; simplified here
            pt.time_from_start = rospy.Duration(i * 0.5)
            pruned_trajectory.append(pt)

        return pruned_trajectory

    def __init__(self):
        moveit_commander.roscpp_initialize(sys.argv)

        self.arm_group = moveit_commander.MoveGroupCommander("arm_group")
        self.arm_group.set_planner_id("RRTConnect")
        self.arm_group.set_planning_time(1.0)
        self.arm_group.set_num_planning_attempts(5)
        self.arm_group.set_max_velocity_scaling_factor(0.3)
        self.arm_group.set_max_acceleration_scaling_factor(0.3)
        self.scene = moveit_commander.PlanningSceneInterface()

        self.last_joint_names = None
        self.last_joint_positions = None
        self.last_pose = None
        self.original_joint_positions = None

        self.live_joint_map = {}
        self.joint_state_sub = rospy.Subscriber(
            "/joint_states", JointState, self._joint_state_cb, queue_size=1
        )

        rospy.loginfo("Waiting for /check_state_validity service...")
        rospy.wait_for_service("/check_state_validity", timeout=5.0)
        self.state_validity_srv = rospy.ServiceProxy(
            "/check_state_validity", GetStateValidity, persistent=True
        )

        rospy.loginfo("Waiting for /compute_ik service...")
        rospy.wait_for_service("/compute_ik", timeout=5.0)
        self.ik_srv = rospy.ServiceProxy(
            "/compute_ik", GetPositionIK, persistent=True
        )

        self.service = rospy.Service(
            "harvest_pose", HarvestPose, self.handle_request
        )
        rospy.loginfo("HarvestPose service ready.")

    def solve_ik_for_pose(self, candidate_pose, start_state, timeout_sec=0.05):
        """Compute a collision-free IK solution seeded from start_state."""
        seed_state = copy.deepcopy(start_state)
        normalize_joint_state(seed_state)

        ps = geometry_msgs.msg.PoseStamped()
        ps.header.frame_id = self.arm_group.get_planning_frame()
        ps.header.stamp = rospy.Time.now()
        ps.pose = candidate_pose

        ik_req = GetPositionIKRequest()
        ik_req.ik_request.group_name = "arm_group"
        ik_req.ik_request.robot_state = seed_state
        ik_req.ik_request.avoid_collisions = True
        ik_req.ik_request.ik_link_name = self.arm_group.get_end_effector_link()
        ik_req.ik_request.pose_stamped = ps
        ik_req.ik_request.timeout = rospy.Duration(timeout_sec)

        try:
            res = self.ik_srv(ik_req)
        except rospy.ServiceException as e:
            rospy.logwarn("IK service call failed: %s", e)
            return None

        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None

        sol_map = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        if not all(j in sol_map for j in ARM_JOINT_NAMES):
            return None
        return {j: float(sol_map[j]) for j in ARM_JOINT_NAMES}

    def make_tracked_start_state(self):
        """Current robot state, with the arm joints overridden by the tracked values."""
        state = self.arm_group.get_current_state()
        normalize_joint_state(state)
        names = list(state.joint_state.name)
        positions = list(state.joint_state.position)
        for n, p in zip(self.last_joint_names, self.last_joint_positions):
            if n in names:
                positions[names.index(n)] = p
        state.joint_state.position = positions
        return state

    def diagnose_cartesian_failure(self, target_pose, start_state, fraction, plan):
        """Explain WHY a Cartesian path stopped early. Log lines are prefixed [Diag].
        Wrapped so it can never break the request."""
        try:
            rospy.logwarn("[Diag] Cartesian with collisions: fraction %.2f, %d points",
                          fraction, len(plan.joint_trajectory.points))

            # 1) Same path with collision checking OFF
            plan_nc, frac_nc = self.arm_group.compute_cartesian_path(
                [target_pose], 0.005, avoid_collisions=False)
            rospy.logwarn("[Diag] Cartesian WITHOUT collision check: fraction %.2f, %d points",
                          frac_nc, len(plan_nc.joint_trajectory.points))
            if frac_nc < 0.999:
                rospy.logwarn("[Diag] -> Not a collision: IK / reach / joint limit.")
                if plan.joint_trajectory.points:
                    rospy.logwarn("[Diag] Last reachable joints: %s",
                                  [round(q, 3) for q in plan.joint_trajectory.points[-1].positions])
                return
            rospy.logwarn("[Diag] -> Collision-related. Looking for the colliding bodies...")

            # 2) Table as MoveIt sees it
            for name, o in self.scene.get_objects(['Table']).items():
                if o.primitives and o.primitive_poses:
                    p = o.primitive_poses[0].position
                    d = o.primitives[0].dimensions
                    rospy.logwarn("[Diag] %s: centre=(%.3f, %.3f, %.3f) dims=%s top z=%.3f frame=%s",
                                  name, p.x, p.y, p.z, [round(x, 3) for x in d],
                                  p.z + d[2] / 2.0, o.header.frame_id)
            rospy.logwarn("[Diag] Target flange pos=(%.3f, %.3f, %.3f)",
                          target_pose.position.x, target_pose.position.y, target_pose.position.z)

            # 3) Ask MoveIt which bodies collide at the first invalid point
            rospy.wait_for_service("/check_state_validity", timeout=3.0)
            check = rospy.ServiceProxy("/check_state_validity", GetStateValidity)
            jt = plan_nc.joint_trajectory
            first_bad = None
            for idx, pt in enumerate(jt.points):
                st = RobotState()
                st.joint_state = copy.deepcopy(start_state.joint_state)
                normalize_joint_state(st)
                names = list(st.joint_state.name)
                positions = list(st.joint_state.position)
                for n, q in zip(jt.joint_names, pt.positions):
                    if n in names:
                        positions[names.index(n)] = q
                st.joint_state.position = positions
                r = GetStateValidityRequest()
                r.robot_state = st
                r.group_name = "arm_group"
                res = check(r)
                if not res.valid:
                    first_bad = idx
                    rospy.logwarn("[Diag] First invalid point: %d of %d", idx, len(jt.points))
                    for c in res.contacts:
                        rospy.logwarn("[Diag]   contact: %s <-> %s  depth=%.4f  at (%.3f, %.3f, %.3f)",
                                      c.contact_body_1, c.contact_body_2, c.depth,
                                      c.position.x, c.position.y, c.position.z)
                    break
            if first_bad is None:
                rospy.logwarn("[Diag] Every point of the no-check path is valid; "
                              "the planner's own check disagrees (padding?).")
        except Exception as e:
            rospy.logwarn("[Diag] diagnostics failed: %s", e)

    def handle_request(self, req):
        response = HarvestPoseResponse()
        try:
            return self._handle(req, response)
        except Exception as e:
            rospy.logerr("handle_request crashed: %s", e)
            response.success = False
            response.message = "Server error: {}".format(e)
            return response

    def _handle(self, req, response):
        if req.gripper_position < RESET_SENTINEL:   # Unity restarted: forget tracked state
            self.last_joint_names = None
            self.last_joint_positions = None
            self.last_pose = None
            self.original_joint_positions = None
            response.success = True
            response.message = "Tracked state reset."
            rospy.loginfo(response.message)
            return response

        try:
            self.prepare_scene()
        except Exception as e:
            rospy.logwarn("Could not prepare scene: %s", e)

        rospy.loginfo(
            "Received request: pos=(%.3f, %.3f, %.3f) gripper=%.3f",
            req.target_pose.position.x,
            req.target_pose.position.y,
            req.target_pose.position.z,
            req.gripper_position,
        )

        # =========================================================
        # 1. ISOLATED RETURN HOME INTERCEPT -> REST-READY POSE
        # =========================================================
        RETURN_HOME_SENTINEL = -50.0
        if req.gripper_position <= RETURN_HOME_SENTINEL and req.gripper_position > RESET_SENTINEL:
            rospy.loginfo("Commanded to return to rest-ready pose.")

            if self.has_live_arm_joints():
                start_state = self.make_live_start_state()
                self.arm_group.set_start_state(start_state)
            elif self.last_joint_positions is not None:
                start_state = self.make_tracked_start_state()
                self.arm_group.set_start_state(start_state)
            else:
                self.arm_group.set_start_state_to_current_state()
                start_state = self.arm_group.get_current_state()

            self.arm_group.set_joint_value_target(REST_READY_JOINTS)

            plan_success = False
            arm_plan = None
            error_code = None
            for attempt in (1, 2):
                plan_success, arm_plan, _, error_code = self.arm_group.plan()
                if plan_success:
                    break
                rospy.sleep(0.5)

            self.arm_group.clear_pose_targets()

            if plan_success:
                pruned_points = self.get_key_points_pruning(arm_plan.joint_trajectory.points, start_state)
                arm_plan.joint_trajectory.points = pruned_points
                arm_plan = self.arm_group.retime_trajectory(
                    start_state, arm_plan, velocity_scaling_factor=0.3, acceleration_scaling_factor=0.3
                )

                response.trajectory = arm_plan.joint_trajectory
                self.last_joint_names = list(arm_plan.joint_trajectory.joint_names)
                self.last_joint_positions = list(arm_plan.joint_trajectory.points[-1].positions)
                self.last_pose = req.target_pose
                response.success = True
                response.message = "Returned to rest-ready pose."
                return response
            else:
                response.success = False
                response.message = "Return to rest-ready pose failed (error_code={}).".format(error_code)
                return response

        # =========================================================
        # 2. MAIN PLANNING LOGIC
        # =========================================================
        if self.has_live_arm_joints():
            start_state = self.make_live_start_state()
            self.arm_group.set_start_state(start_state)
            start_pos = self.arm_group.get_current_pose().pose.position
            rospy.loginfo("Planning from LIVE /joint_states.")
            if self.original_joint_positions is None:
                self.original_joint_positions = dict(self.live_joint_map)
        elif self.last_joint_positions is not None:
            start_state = self.make_tracked_start_state()
            self.arm_group.set_start_state(start_state)
            start_pos = self.last_pose.position
            rospy.loginfo("Planning from tracked state.")
        else:
            self.arm_group.set_start_state_to_current_state()
            start_state = self.arm_group.get_current_state()
            normalize_joint_state(start_state)
            start_pos = self.arm_group.get_current_pose().pose.position

            names = list(start_state.joint_state.name)
            positions = list(start_state.joint_state.position)

            # Check if joints are stuck flat at 0.0 (WSL sync drop)
            if all(abs(p) < 0.01 for p in positions[:4]):
                rospy.logwarn("WSL dropped connection. Forcing upright start state.")

                # Safely set joints by exact name to avoid gripper conflicts
                if 'shoulder_lift_joint' in names:
                    positions[names.index('shoulder_lift_joint')] = -1.5708
                if 'wrist_1_joint' in names:
                    positions[names.index('wrist_1_joint')] = -1.5708

                start_state.joint_state.position = positions
                self.arm_group.set_start_state(start_state)

                # Force a large starting distance so MoveIt correctly defaults to the RRTConnect planner
                start_pos.x += 1.0

            rospy.loginfo("Planning from initial state.")

            # Save the exact UR10e arm joints silently in the background
            self.original_joint_positions = {
                n: p for n, p in zip(names, positions) if n in ARM_JOINT_NAMES
            }

        dist = pose_distance(start_pos, req.target_pose.position)
        rospy.loginfo("Move distance: %.3fm", dist)

        arm_plan = None
        plan_success = False
        error_code = None

        # Always try a straight line first: it keeps the tool orientation and is dense (5 mm steps).
        short_move = dist < 0.15
        cartesian_plan, fraction = self.arm_group.compute_cartesian_path(
            [req.target_pose], 0.005, avoid_collisions=True)   # Noetic: no jump_threshold argument
        rospy.loginfo("Cartesian path fraction: %.2f", fraction)

        # Reject paths where the IK flipped between two neighbouring points.
        if fraction > 0:
            jump = max_joint_jump(cartesian_plan)
            rospy.loginfo("Max joint jump: %.3f rad", jump)
            if jump > MAX_JOINT_JUMP:
                rospy.logwarn("IK flip detected, rejecting Cartesian path.")
                fraction = 0.0

        # Short moves must be straight. Long moves must be almost complete, otherwise fall back to RRTConnect.
        min_fraction = 0.9 if short_move else 0.99

        if short_move and fraction < min_fraction:
            rospy.logwarn("Short Cartesian path incomplete (%.0f%%), trying RRTConnect fallback.", fraction * 100)
            self.diagnose_cartesian_failure(req.target_pose, start_state, fraction, cartesian_plan)

        chosen_pose = req.target_pose

        if fraction >= min_fraction:
            scale = 0.3
            arm_plan = self.arm_group.retime_trajectory(
                start_state,
                cartesian_plan,
                velocity_scaling_factor=scale,
                acceleration_scaling_factor=scale,
            )
            plan_success = True
        else:
            rospy.logwarn("Straight line not possible (%.2f), falling back to IK-first RRTConnect (Bi-RRT).", fraction)

            constraints = Constraints()
            oc = OrientationConstraint()
            oc.header.frame_id = self.arm_group.get_planning_frame()
            oc.link_name = self.arm_group.get_end_effector_link()
            oc.orientation = req.target_pose.orientation

            oc.absolute_x_axis_tolerance = 0.3
            oc.absolute_y_axis_tolerance = 0.3
            oc.absolute_z_axis_tolerance = 0.3
            oc.weight = 1.0
            constraints.orientation_constraints.append(oc)

            # self.arm_group.set_path_constraints(constraints)

            # Unity flange local +Z (Tool Approach Local) maps to ROS flange local +X
            TCP_OFFSET = 0.2022
            tcp_local = np.array([TCP_OFFSET, 0.0, 0.0])

            base_q = [
                req.target_pose.orientation.x,
                req.target_pose.orientation.y,
                req.target_pose.orientation.z,
                req.target_pose.orientation.w,
            ]
            p_flange = np.array([
                req.target_pose.position.x,
                req.target_pose.position.y,
                req.target_pose.position.z,
            ])
            R_base = quaternion_matrix(base_q)[:3, :3]
            p_tcp = p_flange + R_base.dot(tcp_local)

            def make_pivoted_pose(q_delta):
                q_new = quaternion_multiply(q_delta, base_q)
                R_new = quaternion_matrix(q_new)[:3, :3]
                p_new = p_tcp - R_new.dot(tcp_local)
                pose = copy.deepcopy(req.target_pose)
                pose.position.x = float(p_new[0])
                pose.position.y = float(p_new[1])
                pose.position.z = float(p_new[2])
                pose.orientation.x = float(q_new[0])
                pose.orientation.y = float(q_new[1])
                pose.orientation.z = float(q_new[2])
                pose.orientation.w = float(q_new[3])
                return pose

            normalize_joint_state(start_state)
            start_js_map = dict(zip(start_state.joint_state.name, start_state.joint_state.position))
            start_arm_map = {j: float(start_js_map.get(j, 0.0)) for j in ARM_JOINT_NAMES}

            def rank_candidates_by_ik(candidate_specs, group_label):
                """Solve collision-free IK for every angle and sort by lowest joint spin."""
                ranked = []
                for label, cand_pose, angle_deg in candidate_specs:
                    goal_arm_map = self.solve_ik_for_pose(cand_pose, start_state, timeout_sec=0.05)
                    if goal_arm_map is None:
                        continue
                    ik_cost = compute_ik_spin_cost(start_arm_map, goal_arm_map, angle_deg)
                    ranked.append((ik_cost, label, cand_pose, goal_arm_map, angle_deg))

                ranked.sort(key=lambda item: item[0])
                if ranked:
                    top_preview = ", ".join(
                        "{}: {:.2f}".format(lbl, cost) for cost, lbl, _, _, _ in ranked[:3]
                    )
                    rospy.loginfo(
                        "[IK-First] %s: %d/%d angles reachable. Top IK spin costs -> %s",
                        group_label, len(ranked), len(candidate_specs), top_preview,
                    )
                else:
                    rospy.logwarn(
                        "[IK-First] %s: 0/%d angles had collision-free IK.",
                        group_label, len(candidate_specs),
                    )
                return ranked

            def plan_ranked_candidates(ranked_candidates):
                """Plan RRTConnect + pruning in sorted IK order with lower-bound early exit."""
                MAX_CANDIDATES_TO_TRY = 6
                MAX_VALID_PLANS = 3
                NEAR_OPTIMAL_RATIO = 1.15

                best_plan = None
                best_pose = req.target_pose
                best_cost = float("inf")
                best_label = None
                last_err = MoveItErrorCodes.NO_IK_SOLUTION
                valid_plans = 0

                for idx, (ik_cost, label, cand_pose, goal_arm_map, angle_deg) in enumerate(
                    ranked_candidates[:MAX_CANDIDATES_TO_TRY]
                ):
                    # Lower-bound branch-and-bound: no remaining candidate can beat best_cost
                    if best_plan is not None and ik_cost >= best_cost:
                        rospy.loginfo(
                            "[IK-First] Stopping early: next IK lower bound (%.2f) >= best path cost (%.2f).",
                            ik_cost, best_cost,
                        )
                        break

                    self.arm_group.set_planning_time(0.6 if idx == 0 else 0.4)
                    self.arm_group.set_joint_value_target(goal_arm_map)
                    rospy.loginfo(
                        "[IK-First] Planning to %s (ik_cost=%.2f)...", label, ik_cost
                    )
                    ok, plan, _, err = self.arm_group.plan()
                    self.arm_group.clear_pose_targets()
                    last_err = err

                    if not ok or not plan.joint_trajectory.points:
                        rospy.loginfo("[IK-First] %s planning failed (error_code=%s).", label, err)
                        continue

                    pruned_pts = self.get_key_points_pruning(
                        plan.joint_trajectory.points, start_state
                    )
                    plan.joint_trajectory.points = pruned_pts
                    plan = self.arm_group.retime_trajectory(
                        start_state,
                        plan,
                        velocity_scaling_factor=0.3,
                        acceleration_scaling_factor=0.3,
                    )
                    if not plan.joint_trajectory.points:
                        continue

                    traj_cost = compute_spin_cost(plan, angle_deg)
                    valid_plans += 1
                    rospy.loginfo(
                        "[IK-First] %s planned OK: traj_cost=%.2f (ik_cost=%.2f, %d waypoints).",
                        label, traj_cost, ik_cost, len(plan.joint_trajectory.points),
                    )

                    if traj_cost < best_cost:
                        best_cost = traj_cost
                        best_plan = plan
                        best_pose = cand_pose
                        best_label = label

                    # If the pruned trajectory is already near straight-line joint distance, stop now
                    if best_cost <= ik_cost * NEAR_OPTIMAL_RATIO or valid_plans >= MAX_VALID_PLANS:
                        break

                return best_plan, best_pose, best_cost, best_label, last_err

            # 1) Evaluate IK across ALL 14 yaw angles first, then plan from best to worst
            yaw_offsets_deg = [0, 15, -15, 30, -30, 45, -45, 60, -60, 90, -90, 135, -135, 180]
            yaw_specs = [
                (
                    "yaw={}deg".format(deg),
                    make_pivoted_pose(quaternion_from_euler(0.0, 0.0, math.radians(deg))),
                    deg,
                )
                for deg in yaw_offsets_deg
            ]
            ranked_yaw = rank_candidates_by_ik(yaw_specs, "Yaw")
            best_plan, best_pose, best_cost, best_label, error_code = plan_ranked_candidates(ranked_yaw)

            # 2) Only if all yaw angles fail IK or planning, evaluate ALL 12 gentle tilts
            if best_plan is None:
                rospy.logwarn("All yaw angles blocked. Evaluating IK across TCP-pivoted tilt approaches...")
                tilt_candidates = [
                    (0, 10), (0, -10), (10, 0), (-10, 0),
                    (0, 18), (0, -18), (18, 0), (-18, 0),
                    (0, 25), (0, -25), (25, 0), (-25, 0),
                ]
                tilt_specs = [
                    (
                        "tilt=({},{})deg".format(r_deg, p_deg),
                        make_pivoted_pose(
                            quaternion_from_euler(math.radians(r_deg), math.radians(p_deg), 0.0)
                        ),
                        math.hypot(r_deg, p_deg),
                    )
                    for r_deg, p_deg in tilt_candidates
                ]
                ranked_tilts = rank_candidates_by_ik(tilt_specs, "Tilt")
                best_plan, best_pose, best_cost, best_label, error_code = plan_ranked_candidates(ranked_tilts)

            self.arm_group.set_planning_time(1.0)
            self.arm_group.clear_path_constraints()

            if best_plan is not None:
                plan_success = True
                arm_plan = best_plan
                chosen_pose = best_pose
                rospy.loginfo(
                    "Selected %s with spin_cost=%.2f (%d waypoints).",
                    best_label, best_cost, len(arm_plan.joint_trajectory.points),
                )

        if not plan_success:
            response.success = False
            response.message = "Arm planning failed (error_code={}).".format(error_code)
            rospy.logwarn(response.message)
            return response

        response.trajectory = arm_plan.joint_trajectory
        n = len(arm_plan.joint_trajectory.points)
        rospy.loginfo("Trajectory has %d points", n)
        if n == 0:
            response.success = False
            response.message = "Planner returned an empty trajectory."
            rospy.logwarn(response.message)
            return response

        self.last_joint_names = list(arm_plan.joint_trajectory.joint_names)
        self.last_joint_positions = list(arm_plan.joint_trajectory.points[-1].positions)
        self.last_pose = chosen_pose

        # The gripper is driven in Unity (ApplyGripper); nothing to plan here.
        response.success = True
        response.message = "Arm plan OK (gripper handled in Unity)."
        rospy.loginfo("Request complete: %s", response.message)
        return response

    def prepare_scene(self, timeout=3.0):
        """Wait until Unity's obstacles are in MoveIt, then let the base touch the table."""
        t0 = rospy.Time.now()
        ids = []
        while (rospy.Time.now() - t0).to_sec() < timeout:
            ids = self.scene.get_known_object_names()
            if ids:
                break
            rospy.sleep(0.1)
        rospy.loginfo("Scene objects: %s", ids)
        base_support = [obj for obj in ids if obj == "Table"]
        if base_support:
            allow_base_on_objects(base_support)
        return ids


if __name__ == "__main__":
    rospy.init_node("harvest_pose_server")
    HarvestPoseServer()
    rospy.spin()