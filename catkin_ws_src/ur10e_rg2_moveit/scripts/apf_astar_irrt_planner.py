#!/usr/bin/env python3
import heapq
import itertools
import numpy as np
from scipy.interpolate import splprep, splev

import rospy
import moveit_commander
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


# ---------------------------------------------------------------------------
# 1. Forward Kinematics via Standard D-H Parameters
#    Replace with your robot arm's exact D-H table: [(a, alpha, d, theta_offset), ...]
# ---------------------------------------------------------------------------
DH_PARAMS = [
    # (a,        alpha,        d,       theta_offset)  -- Example 6-DOF (UR10e standard D-H)
    (0.0,       np.pi / 2,   0.1807,  0.0),
    (-0.6127,   0.0,         0.0,     0.0),
    (-0.57155,  0.0,         0.0,     0.0),
    (0.0,       np.pi / 2,   0.17415, 0.0),
    (0.0,      -np.pi / 2,   0.11985, 0.0),
    (0.0,       0.0,         0.11655, 0.0),
]


def forward_kinematics_joints(q, dh_params=DH_PARAMS):
    """Returns 3D positions (shape: 6 x 3) of joints 1..6 in the base frame."""
    T = np.eye(4)
    positions = np.zeros((6, 3))
    for i, (a, alpha, d, offset) in enumerate(dh_params):
        theta = q[i] + offset
        ct, st = np.cos(theta), np.sin(theta)
        ca, sa = np.cos(alpha), np.sin(alpha)
        A = np.array([
            [ct, -st * ca,  st * sa, a * ct],
            [st,  ct * ca, -ct * sa, a * st],
            [0.0,      sa,       ca,      d],
            [0.0,     0.0,      0.0,    1.0],
        ])
        T = T @ A
        positions[i] = T[:3, 3]
    return positions


# ---------------------------------------------------------------------------
# 2. Improved APF Potential Field (Equations 6, 11, 12 in Zhuang et al.)
# ---------------------------------------------------------------------------
class APFAStarIRRTPlanner:
    def __init__(
        self,
        obstacles,           # list of tuples: (np.array([x, y, z]), radius)
        step_size=0.05,      # joint step in radians
        k_att=1.0,
        k_rep=0.5,
        d0=0.25,             # repulsive influence radius (meters)
        eta=0.08,            # local-extremum oscillation threshold
        trap_window=6,       # lookback window n
        goal_tol=0.10,       # joint-space goal tolerance (radians)
        joint_limits=(-2 * np.pi, 2 * np.pi),
    ):
        self.obstacles = obstacles
        self.step_size = step_size
        self.k_att = k_att
        self.k_rep = k_rep
        self.d0 = d0
        self.eta = eta
        self.trap_window = trap_window
        self.goal_tol = goal_tol
        self.joint_limits = joint_limits

        # Precompute 3^6 = 729 neighbor offsets in 6-DOF joint space
        self.neighbor_offsets = np.array(
            list(itertools.product([-step_size, 0.0, step_size], repeat=6))
        )
        # Remove the all-zero offset so the arm must move
        nonzero_mask = np.any(self.neighbor_offsets != 0.0, axis=1)
        self.neighbor_offsets = self.neighbor_offsets[nonzero_mask]

    def is_collision(self, joint_positions, safety_margin=0.03):
        """Checks if any joint (or link midpoint) intersects an obstacle sphere."""
        for obs_center, obs_r in self.obstacles:
            # Check joints
            dists = np.linalg.norm(joint_positions - obs_center, axis=1)
            if np.any(dists <= obs_r + safety_margin):
                return True
            # Check link midpoints for better link-body coverage
            midpoints = 0.5 * (joint_positions[:-1] + joint_positions[1:])
            mid_dists = np.linalg.norm(midpoints - obs_center, axis=1)
            if np.any(mid_dists <= obs_r + safety_margin):
                return True
        return False

    def total_potential(self, q, goal_positions):
        """Computes U_tot = sum(U_att) + sum(U_rep) across all 6 joints."""
        joint_pos = forward_kinematics_joints(q)
        if self.is_collision(joint_pos):
            return np.inf

        d_goal = np.linalg.norm(joint_pos - goal_positions, axis=1)
        u_att = 0.5 * self.k_att * np.sum(d_goal ** 2)

        u_rep = 0.0
        for obs_center, obs_r in self.obstacles:
            d_obs = np.linalg.norm(joint_pos - obs_center, axis=1) - obs_r
            d_obs = np.maximum(d_obs, 1e-4)

            # Zone 1: d0/2 < d_obs <= d0 (outer warning zone, goal-scaled)
            z1 = (d_obs > self.d0 / 2.0) & (d_obs <= self.d0)
            if np.any(z1):
                term = (d_goal[z1] / d_obs[z1]) - (d_goal[z1] / self.d0)
                u_rep += 0.5 * self.k_rep * np.sum(term ** 2)

            # Zone 2: 0 < d_obs <= d0/2 (inner danger zone, stronger goal-scaled push)
            z2 = d_obs <= self.d0 / 2.0
            if np.any(z2):
                term = (d_goal[z2] / d_obs[z2]) - (d_goal[z2] / (self.d0 / 2.0))
                u_rep += self.k_rep * np.sum(term ** 2)

        return u_att + u_rep

    # -----------------------------------------------------------------------
    # 3. Trap Detection & Temporary Target + A* Escape (Equations 9, 10, 13)
    # -----------------------------------------------------------------------
    def is_trapped(self, path, q_goal):
        if len(path) <= self.trap_window:
            return False
        q_curr = path[-1]
        q_prev = path[-1 - self.trap_window]
        barely_moved = np.linalg.norm(q_curr - q_prev) <= self.eta
        not_at_goal = np.linalg.norm(q_curr - q_goal) > self.goal_tol
        return barely_moved and not_at_goal

    def compute_temp_target(self, q_curr, q_goal, scale_m=1.5):
        """
        Generates a collision-free temporary joint-space detour target C_temp
        perturbed perpendicular to the line between q_curr and q_goal.
        """
        direction = q_goal - q_curr
        norm = np.linalg.norm(direction)
        if norm < 1e-6:
            return q_goal
        unit_dir = direction / norm

        for _ in range(50):
            rand_vec = np.random.randn(6)
            # Project perpendicular to the blocked direction
            perp = rand_vec - np.dot(rand_vec, unit_dir) * unit_dir
            perp_norm = np.linalg.norm(perp)
            if perp_norm < 1e-6:
                continue
            perp /= perp_norm
            q_temp = q_curr + scale_m * self.step_size * 4.0 * perp + 0.5 * self.step_size * 4.0 * unit_dir
            q_temp = np.clip(q_temp, self.joint_limits[0], self.joint_limits[1])
            if not self.is_collision(forward_kinematics_joints(q_temp)):
                return q_temp
        return None

    def astar_escape(self, q_start, q_temp, max_expansions=300):
        """Joint-space A* search from q_start to temporary target q_temp."""
        def key(q):
            return tuple(np.round(q / self.step_size).astype(int))

        def heuristic(q):
            # Eq. 13: max Euclidean distance to target across joint coordinates
            return float(np.max(np.abs(q - q_temp)))

        start_k = key(q_start)
        open_heap = [(heuristic(q_start), 0.0, start_k, q_start)]
        g_score = {start_k: 0.0}
        came_from = {}
        closed = set()

        # Use 12 axis-aligned neighbors (+/- step per joint) so A* stays fast
        axis_steps = np.vstack([np.eye(6) * self.step_size, -np.eye(6) * self.step_size])

        expansions = 0
        while open_heap and expansions < max_expansions:
            _, g_curr, curr_k, q_curr = heapq.heappop(open_heap)
            if curr_k in closed:
                continue
            closed.add(curr_k)
            expansions += 1

            if np.linalg.norm(q_curr - q_temp) <= self.step_size * 1.8:
                # Reconstruct path
                escape_path = [q_curr]
                k = curr_k
                while k in came_from:
                    k, q_parent = came_from[k]
                    escape_path.append(q_parent)
                escape_path.reverse()
                return escape_path[1:]  # exclude q_start

            for delta in axis_steps:
                q_next = np.clip(q_curr + delta, self.joint_limits[0], self.joint_limits[1])
                next_k = key(q_next)
                if next_k in closed:
                    continue
                if self.is_collision(forward_kinematics_joints(q_next)):
                    continue

                g_new = g_curr + float(np.linalg.norm(q_next - q_curr))
                if g_new < g_score.get(next_k, np.inf):
                    g_score[next_k] = g_new
                    came_from[next_k] = (curr_k, q_curr)
                    f_new = g_new + heuristic(q_next)
                    heapq.heappush(open_heap, (f_new, g_new, next_k, q_next))

        return None

    # -----------------------------------------------------------------------
    # 4. Guided RRT-APF Bypass Step (Section III-C)
    # -----------------------------------------------------------------------
    def irrt_guided_step(self, q_curr, q_goal, samples=40):
        """Samples goal-biased random nodes and picks the lowest-cost collision-free step."""
        best_q = None
        best_score = np.inf
        for _ in range(samples):
            if np.random.rand() < 0.35:
                q_rand = q_goal
            else:
                q_rand = q_curr + np.random.uniform(-0.5, 0.5, size=6)
            vec = q_rand - q_curr
            norm = np.linalg.norm(vec)
            if norm < 1e-6:
                continue
            q_new = q_curr + (vec / norm) * (self.step_size * 2.0)
            q_new = np.clip(q_new, self.joint_limits[0], self.joint_limits[1])
            if not self.is_collision(forward_kinematics_joints(q_new)):
                score = np.linalg.norm(q_new - q_goal)
                if score < best_score:
                    best_score = score
                    best_q = q_new
        return best_q

    # -----------------------------------------------------------------------
    # 5. Main Hybrid Planning Loop + 4th-Degree B-Spline Smoothing (Eq. 14)
    # -----------------------------------------------------------------------
    def smooth_bspline(self, path, num_points=60):
        pts = np.array(path)
        if len(pts) < 5:
            return pts
        # Remove consecutive duplicates
        diffs = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        pts = np.vstack([pts[0], pts[1:][diffs > 1e-5]])
        if len(pts) < 5:
            return pts

        k = min(4, len(pts) - 1)  # 4th-degree B-spline per Eq. (14)
        tck, _ = splprep(pts.T, k=k, s=0.002)
        u_fine = np.linspace(0.0, 1.0, num_points)
        smooth_pts = np.array(splev(u_fine, tck)).T

        # Keep raw path if smoothing pulls any point into collision
        for q in smooth_pts:
            if self.is_collision(forward_kinematics_joints(q)):
                return pts
        return smooth_pts

    def plan(self, q_start, q_goal, max_iters=300):
        q_start = np.array(q_start, dtype=float)
        q_goal = np.array(q_goal, dtype=float)
        goal_positions = forward_kinematics_joints(q_goal)

        path = [q_start.copy()]
        q_curr = q_start.copy()

        for _ in range(max_iters):
            if np.linalg.norm(q_curr - q_goal) <= self.goal_tol:
                path.append(q_goal.copy())
                return self.smooth_bspline(path)

            # Step A: Evaluate 3^6 neighborhood using Improved APF
            best_u = np.inf
            best_q = None
            for offset in self.neighbor_offsets:
                q_cand = np.clip(q_curr + offset, self.joint_limits[0], self.joint_limits[1])
                u = self.total_potential(q_cand, goal_positions)
                if u < best_u:
                    best_u = u
                    best_q = q_cand

            # Step B: If all APF neighbors collide, invoke Improved RRT bypass
            if best_q is None:
                q_bypass = self.irrt_guided_step(q_curr, q_goal)
                if q_bypass is None:
                    rospy.logwarn("APF-A*-IRRT: No collision-free step found.")
                    return None
                q_curr = q_bypass
                path.append(q_curr.copy())
                continue

            q_curr = best_q
            path.append(q_curr.copy())

            # Step C: Check for local extremum trap -> Temporary Target + A*
            if self.is_trapped(path, q_goal):
                q_temp = self.compute_temp_target(q_curr, q_goal)
                if q_temp is not None:
                    escape_segment = self.astar_escape(q_curr, q_temp)
                    if escape_segment:
                        path.extend(escape_segment)
                        q_curr = escape_segment[-1].copy()
                        continue
                # Fallback to guided RRT step if A* cannot reach C_temp
                q_bypass = self.irrt_guided_step(q_curr, q_goal)
                if q_bypass is not None:
                    q_curr = q_bypass
                    path.append(q_curr.copy())

        rospy.logwarn("APF-A*-IRRT: Exceeded max_iters before reaching goal.")
        return None


# ---------------------------------------------------------------------------
# 6. Execute Planned Joint Path Directly Through MoveIt
# ---------------------------------------------------------------------------
def build_robot_trajectory(joint_names, waypoints, dt=0.1):
    traj = RobotTrajectory()
    jt = JointTrajectory()
    jt.joint_names = joint_names
    for idx, q in enumerate(waypoints):
        pt = JointTrajectoryPoint()
        pt.positions = q.tolist()
        pt.time_from_start = rospy.Duration(idx * dt)
        jt.points.append(pt)
    traj.joint_trajectory = jt
    return traj


def main():
    moveit_commander.roscpp_initialize([])
    rospy.init_node("apf_astar_irrt_executor")

    arm_group = moveit_commander.MoveGroupCommander("arm_group")
    joint_names = arm_group.get_active_joints()
    q_start = arm_group.get_current_joint_values()

    # Example target joint values (in practice, obtain from MoveIt's /compute_ik service)
    q_goal = [0.4, -1.2, 1.5, -1.8, -1.57, 0.0]

    # Example obstacle spheres in base frame: (np.array([x, y, z]), radius_m)
    obstacles = [
        (np.array([0.45, 0.15, 0.55]), 0.12),
    ]

    planner = APFAStarIRRTPlanner(obstacles=obstacles)
    waypoints = planner.plan(q_start, q_goal)

    if waypoints is not None:
        raw_traj = build_robot_trajectory(joint_names, waypoints, dt=0.1)
        # Use MoveIt's built-in time parameterization for smooth velocity/acceleration limits
        timed_traj = arm_group.retime_trajectory(
            arm_group.get_current_state(),
            raw_traj,
            velocity_scaling_factor=0.3,
            acceleration_scaling_factor=0.3,
        )
        arm_group.execute(timed_traj, wait=True)
    else:
        rospy.logerr("Planning failed.")


if __name__ == "__main__":
    main()