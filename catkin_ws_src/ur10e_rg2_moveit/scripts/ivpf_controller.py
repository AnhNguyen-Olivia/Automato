#!/usr/bin/env python3
"""
Real-time VPF / IVPF dynamic obstacle avoidance controller for UR10e + RG2 + Held Tomato.
Implements Xia et al. (Sensors 2023, 23, 3754) with:
  - Exact Oriented Bounding Box (OBB) signed distance using box quaternions from Unity
  - SVD-based adaptive DLS (handles 6x6, 3x6, 3x5, 3x3, and tall 3x2 link Jacobians cleanly)
  - Whole-body joint-space velocity barrier (protects upper_arm, forearm, wrist, gripper, held_tomato)
  - Goal-envelope static tapering (rho0, k_rep, barrier, v_rep_max) for surrounding boxes (e.g., basket walls)
  - Tangential local-minimum escape restricted to mid-path obstacles with auto-timeout (ignores basket walls)
  - Speed-aware dynamic barrier + held-tomato rigid collision sphere + RViz OBB debug markers
  - Exact + settled arrival detection + reliable REACHED:<seq> republishing
"""

import json
import math
import xml.etree.ElementTree as ET
import numpy as np
import rospy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from tf.transformations import quaternion_matrix

ARM_JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]

# Inflated slightly to cover UR10e joint housings and RG2 fingers
LINK_CAPSULE_RADII = {
    "upper_arm": 0.075,
    "forearm":   0.060,
    "wrist":     0.055,
    "gripper":   0.055,
}
TCP_OFFSET = 0.2022  # m along tool0/flange approach axis


def rpy_to_mat(r, p, y):
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return Rz @ Ry @ Rx


def axis_angle_mat(axis, theta):
    ax = np.asarray(axis, dtype=float)
    n = np.linalg.norm(ax)
    if n < 1e-12:
        return np.eye(3)
    x, y, z = ax / n
    c, s = math.cos(theta), math.sin(theta)
    C = 1.0 - c
    return np.array([
        [c + x * x * C,     x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C,     y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])


def make_tf(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = rpy_to_mat(*rpy)
    T[:3, 3] = xyz
    return T


def obs_box_rotation(obs):
    """Return 3x3 rotation matrix (box local -> base_link) from obstacle's ROS quaternion."""
    q = obs.get("quat", None)
    if q is None or len(q) != 4:
        return np.eye(3)
    qn = np.asarray(q, dtype=float)
    norm = float(np.linalg.norm(qn))
    if norm < 1e-8:
        return np.eye(3)
    return quaternion_matrix((qn / norm).tolist())[:3, :3]


def rotation_error_vec(R_cur, R_des):
    """Axis-angle rotation error vector in base_link frame rotating R_cur -> R_des."""
    R_err = R_des @ R_cur.T
    trace = np.clip((np.trace(R_err) - 1.0) * 0.5, -1.0, 1.0)
    angle = math.acos(trace)
    if angle < 1e-6:
        return np.zeros(3)
    axis = np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1],
    ]) / (2.0 * math.sin(angle))
    return axis * angle


def closest_point_on_segment(a, b, p):
    ab = b - a
    denom = float(np.dot(ab, ab))
    if denom < 1e-12:
        return a.copy()
    t = np.clip(float(np.dot(p - a, ab)) / denom, 0.0, 1.0)
    return a + t * ab


def signed_segment_to_sphere(a, b, center, radius):
    """Return (P_on_seg, O_on_surface, u_outward, signed_surface_dist)."""
    P = closest_point_on_segment(a, b, center)
    vec = P - center
    d = float(np.linalg.norm(vec))
    if d < 1e-6:
        u_out = np.array([0.0, 0.0, 1.0])
        O = center + u_out * radius
        return P, O, u_out, -radius
    u_out = vec / d
    O = center + u_out * radius
    return P, O, u_out, d - radius


def signed_segment_to_box(a, b, box_center, box_size, R_box=None, samples=13):
    """Exact oriented bounding box (OBB) signed distance & outward normal in base_link frame.
    Returns (P_on_seg, O_on_surface, u_outward, signed_surface_dist)."""
    if R_box is None:
        R_box = np.eye(3)
    half = 0.5 * box_size
    bmin = -half
    bmax = half

    a_loc = R_box.T @ (a - box_center)
    b_loc = R_box.T @ (b - box_center)

    best_signed_d = float("inf")
    best_p_loc = a_loc.copy()
    best_o_loc = np.zeros(3)
    best_u_loc = np.array([0.0, 0.0, 1.0])

    n_samples = 1 if float(np.linalg.norm(b_loc - a_loc)) < 1e-9 else samples
    for s in np.linspace(0.0, 1.0, n_samples):
        p = a_loc + s * (b_loc - a_loc)
        inside = bool(np.all((p >= bmin) & (p <= bmax)))
        if not inside:
            o = np.clip(p, bmin, bmax)
            diff = p - o
            d = float(np.linalg.norm(diff))
            u = diff / d if d > 1e-9 else np.array([0.0, 0.0, 1.0])
            signed_d = d
        else:
            d_min = p - bmin
            d_max = bmax - p
            faces = [
                (d_min[0], np.array([-1.0,  0.0,  0.0]), np.array([bmin[0], p[1], p[2]])),
                (d_max[0], np.array([ 1.0,  0.0,  0.0]), np.array([bmax[0], p[1], p[2]])),
                (d_min[1], np.array([ 0.0, -1.0,  0.0]), np.array([p[0], bmin[1], p[2]])),
                (d_max[1], np.array([ 0.0,  1.0,  0.0]), np.array([p[0], bmax[1], p[2]])),
                (d_min[2], np.array([ 0.0,  0.0, -1.0]), np.array([p[0], p[1], bmin[2]])),
                (d_max[2], np.array([ 0.0,  0.0,  1.0]), np.array([p[0], p[1], bmax[2]])),
            ]
            pen_depth, u, o = min(faces, key=lambda x: x[0])
            signed_d = -float(pen_depth)

        if signed_d < best_signed_d:
            best_signed_d = signed_d
            best_p_loc, best_o_loc, best_u_loc = p, o, u

    P = box_center + R_box @ best_p_loc
    O = box_center + R_box @ best_o_loc
    u_out = R_box @ best_u_loc
    return P, O, u_out, best_signed_d


class URDFChainKinematics:
    """Builds exact FK and geometric link Jacobians directly from /robot_description."""

    def __init__(self, urdf_xml, base_link="base_link", tip_link="tool0", tcp_axis=None):
        root = ET.fromstring(urdf_xml)
        parent_map = {}
        for j in root.findall("joint"):
            parent = j.find("parent").attrib["link"]
            child = j.find("child").attrib["link"]
            origin_el = j.find("origin")
            xyz = [float(x) for x in origin_el.attrib.get("xyz", "0 0 0").split()] if origin_el is not None else [0.0, 0.0, 0.0]
            rpy = [float(x) for x in origin_el.attrib.get("rpy", "0 0 0").split()] if origin_el is not None else [0.0, 0.0, 0.0]
            axis_el = j.find("axis")
            axis = [float(x) for x in axis_el.attrib.get("xyz", "0 0 1").split()] if axis_el is not None else [0.0, 0.0, 1.0]
            parent_map[child] = {
                "name": j.attrib["name"],
                "type": j.attrib["type"],
                "parent": parent,
                "child": child,
                "xyz": xyz,
                "rpy": rpy,
                "axis": axis,
            }

        if tip_link not in parent_map and "flange" in parent_map:
            tip_link = "flange"

        chain = []
        cur = tip_link
        while cur != base_link:
            if cur not in parent_map:
                raise RuntimeError(f"Link '{cur}' has no parent reaching '{base_link}' in URDF.")
            chain.append(parent_map[cur])
            cur = parent_map[cur]["parent"]
        chain.reverse()
        self.chain = chain
        self.tip_link = tip_link

        if tcp_axis is not None:
            ax = np.asarray(tcp_axis, dtype=float)
            self.tcp_axis = ax / max(1e-9, float(np.linalg.norm(ax)))
        else:
            self.tcp_axis = np.array([0.0, 0.0, 1.0]) if tip_link == "tool0" else np.array([1.0, 0.0, 0.0])

        rospy.loginfo("[IVPF] Loaded URDF chain %s -> %s (%d joints), tcp_axis=%s.",
                      base_link, tip_link, len(chain), self.tcp_axis.tolist())

    def fk(self, q):
        """Return end-effector (p_ee, R_ee), p_tcp, joint origins/axes, and link collision segments."""
        T = np.eye(4)
        joint_origins = [None] * 6
        joint_axes = [None] * 6
        joint_positions_3d = [None] * 6

        for j in self.chain:
            T = T @ make_tf(j["xyz"], j["rpy"])
            if j["name"] in ARM_JOINT_NAMES:
                idx = ARM_JOINT_NAMES.index(j["name"])
                joint_origins[idx] = T[:3, 3].copy()
                joint_axes[idx] = (T[:3, :3] @ np.asarray(j["axis"], dtype=float)).copy()
                R_rot = np.eye(4)
                R_rot[:3, :3] = axis_angle_mat(j["axis"], q[idx])
                T = T @ R_rot
                joint_positions_3d[idx] = T[:3, 3].copy()

        p_ee = T[:3, 3].copy()
        R_ee = T[:3, :3].copy()
        p_tcp = p_ee + R_ee @ (self.tcp_axis * TCP_OFFSET)

        segments = [
            ("upper_arm", joint_positions_3d[1], joint_positions_3d[2], 2, LINK_CAPSULE_RADII["upper_arm"]),
            ("forearm",   joint_positions_3d[2], joint_positions_3d[3], 3, LINK_CAPSULE_RADII["forearm"]),
            ("wrist",     joint_positions_3d[3], p_ee,                  5, LINK_CAPSULE_RADII["wrist"]),
            ("gripper",   p_ee,                  p_tcp,                 6, LINK_CAPSULE_RADII["gripper"]),
        ]
        return p_ee, R_ee, p_tcp, joint_origins, joint_axes, segments

    @staticmethod
    def jacobian_6x6(p_point, joint_origins, joint_axes):
        J = np.zeros((6, 6))
        for k in range(6):
            J[0:3, k] = np.cross(joint_axes[k], p_point - joint_origins[k])
            J[3:6, k] = joint_axes[k]
        return J

    @staticmethod
    def link_linear_jacobian(p_point, active_joints, joint_origins, joint_axes):
        Ji = np.zeros((3, active_joints))
        for k in range(active_joints):
            Ji[:, k] = np.cross(joint_axes[k], p_point - joint_origins[k])
        return Ji


def dls_solve(J, x_dot, lam_min=0.02, lam_max=0.25, sv_thresh=0.10):
    """Adaptive SVD-based Damped Least Squares.
    Avoids crushing 3x2 (upper_arm) and 3x3 (forearm) link repulsions while protecting singularities."""
    svs = np.linalg.svd(J, compute_uv=False)
    s_min = float(svs[-1]) if len(svs) > 0 else 0.0
    if s_min >= sv_thresh:
        lam = lam_min
    else:
        ratio = s_min / max(1e-6, sv_thresh)
        lam = lam_min + (lam_max - lam_min) * (1.0 - ratio * ratio)

    m, n = J.shape
    if m <= n:
        return J.T @ np.linalg.solve(J @ J.T + (lam ** 2) * np.eye(m), x_dot)
    return np.linalg.solve(J.T @ J + (lam ** 2) * np.eye(n), J.T @ x_dot)


def project_inward_link_vel(q_dot, Ji, active_j, u_out, V_obs, raw_rho_b,
                            barrier_dist=0.06, min_escape_vel=0.18, hard_margin=0.015):
    """Whole-body joint-space velocity barrier (protects upper_arm, forearm, wrist, gripper, held_tomato)."""
    if raw_rho_b >= barrier_dist:
        return q_dot

    v_link = Ji @ q_dot[:active_j]
    v_obs_n = max(0.0, float(np.dot(V_obs, u_out)))
    v_rel_n = float(np.dot(v_link, u_out)) - v_obs_n

    alpha = float(np.clip((barrier_dist - raw_rho_b) / max(1e-4, barrier_dist - hard_margin), 0.0, 1.0))
    if raw_rho_b <= hard_margin:
        v_req = min_escape_vel * float(np.clip((hard_margin - raw_rho_b) / 0.025, 0.0, 1.0))
    else:
        v_req = 0.0

    if v_rel_n < v_req:
        needed_dv = alpha * (v_req - v_rel_n)
        g = u_out @ Ji
        denom = float(np.dot(g, g)) + 2e-3
        q_dot = q_dot.copy()
        q_dot[:active_j] += (needed_dv / denom) * g
    return q_dot


class IvpfControllerNode:
    def __init__(self):
        self.mode = rospy.get_param("~mode", "ivpf").lower()
        self.rate_hz = rospy.get_param("~rate_hz", 40.0)
        self.base_link = rospy.get_param("~base_link", "base_link")
        self.tip_link = rospy.get_param("~tip_link", "tool0")
        tcp_axis = rospy.get_param("~tcp_axis", None)

        # Attractive parameters (Sec. 2.2)
        self.zeta = rospy.get_param("~zeta", 2.6)
        self.rho_g0 = rospy.get_param("~rho_g0", 0.20)
        self.zeta_a = rospy.get_param("~zeta_a", 2.6)
        self.max_lin_vel = rospy.get_param("~max_lin_vel", 0.55)
        self.min_lin_vel = rospy.get_param("~min_lin_vel", 0.06)
        self.max_ang_vel = rospy.get_param("~max_ang_vel", 1.6)

        # Repulsive parameters (Sec. 2.3)
        self.k_rep = rospy.get_param("~k_rep", 0.0045)
        self.rho01 = rospy.get_param("~rho01", 0.16)
        self.rho02 = rospy.get_param("~rho02", 0.48)
        self.v_obs0 = rospy.get_param("~v_obs0", 0.35)
        self.m_order = rospy.get_param("~m", 1.0)
        self.n_order = rospy.get_param("~n", 10.0)
        self.a_coef = rospy.get_param("~a", 0.6)
        self.b_coef = rospy.get_param("~b", 2.5)
        self.r_coef = rospy.get_param("~r", 200.0)
        self.v_rep_max = rospy.get_param("~v_rep_max", 0.95)
        self.barrier_dist = rospy.get_param("~barrier_dist", 0.06)

        # Held tomato collision parameters
        self.tomato_margin = rospy.get_param("~tomato_margin", 0.015)
        self.default_tomato_radius = rospy.get_param("~default_tomato_radius", 0.07)
        self.default_tomato_drop = rospy.get_param("~default_tomato_drop", 0.09)

        # Tangential local-minimum escape (Sec. 2.4)
        self.tan_mu = rospy.get_param("~tan_mu", 1.0)
        self.tan_delta = rospy.get_param("~tan_delta", 0.16)
        self.tan_margin = rospy.get_param("~tan_margin", 0.14)

        # Safety & arrival tolerances (exact + settled fallback)
        self.max_joint_speed = rospy.get_param("~max_joint_speed", 1.6)
        self.max_cmd_lead = rospy.get_param("~max_cmd_lead", 0.15)
        self.pos_tol = rospy.get_param("~pos_tol", 0.025)
        self.ori_tol = rospy.get_param("~ori_tol", 0.25)
        self.settle_pos_tol = rospy.get_param("~settle_pos_tol", 0.045)
        self.settle_ori_tol = rospy.get_param("~settle_ori_tol", 0.40)
        self.settle_time_req = rospy.get_param("~settle_time_req", 0.6)
        self.table_z_min = rospy.get_param("~table_z_min", 0.06)

        urdf_xml = rospy.get_param("/robot_description")
        self.kin = URDFChainKinematics(urdf_xml, self.base_link, self.tip_link, tcp_axis=tcp_axis)

        self.q_live = None
        self.q_cmd = None
        self.target_pos = None
        self.target_rot = None
        self.obstacles = []
        self.active = False
        self.p_tan_active = None
        self.p_tan_start_time = 0.0
        self.stall_counter = 0
        self.prev_ee_pos = None

        self.target_seq = 0
        self.reached_seq = None
        self.settle_counter = 0
        self.prev_q_live = None
        self.idle_pub_counter = 0

        self.holding = False
        self.held_radius = self.default_tomato_radius
        self.held_offset_ee = None

        joint_topic = rospy.get_param("~joint_topic", "/joint_states")
        rospy.Subscriber(joint_topic, JointState, self._joint_cb, queue_size=1)
        rospy.Subscriber("/ivpf/target_pose", PoseStamped, self._target_cb, queue_size=1)
        rospy.Subscriber("/ivpf/obstacles", String, self._obstacles_cb, queue_size=1)
        rospy.Subscriber("/ivpf/held_object", String, self._held_cb, queue_size=1)

        self.cmd_pub = rospy.Publisher("/ivpf/joint_cmd", JointState, queue_size=1)
        self.status_pub = rospy.Publisher("/ivpf/status", String, queue_size=1)
        self.debug_pub = rospy.Publisher("/ivpf/debug_markers", MarkerArray, queue_size=1)

        rospy.loginfo("[IVPF] Ready in mode='%s' at %.0f Hz (OBB enabled, pos_tol=%.3fm, ori_tol=%.2frad).",
                      self.mode.upper(), self.rate_hz, self.pos_tol, self.ori_tol)

    def _joint_cb(self, msg):
        jmap = dict(zip(msg.name, msg.position))
        if all(j in jmap for j in ARM_JOINT_NAMES):
            self.q_live = np.array([float(jmap[j]) for j in ARM_JOINT_NAMES], dtype=float)
            if self.q_cmd is None:
                self.q_cmd = self.q_live.copy()

    def _target_cb(self, msg):
        p = msg.pose.position
        o = msg.pose.orientation
        self.target_pos = np.array([p.x, p.y, p.z], dtype=float)
        self.target_rot = quaternion_matrix([o.x, o.y, o.z, o.w])[:3, :3]

        fid = msg.header.frame_id or ""
        if "#" in fid:
            try:
                self.target_seq = int(fid.rsplit("#", 1)[1])
            except ValueError:
                self.target_seq += 1
        else:
            self.target_seq += 1

        self.reached_seq = None
        self.active = True
        self.p_tan_active = None
        self.p_tan_start_time = 0.0
        self.stall_counter = 0
        self.settle_counter = 0
        self.prev_q_live = None
        if self.q_live is not None:
            self.q_cmd = self.q_live.copy()
        rospy.loginfo("[IVPF] New target #%d: (%.3f, %.3f, %.3f) | holding=%s",
                      self.target_seq, p.x, p.y, p.z, self.holding)

    def _obstacles_cb(self, msg):
        try:
            data = json.loads(msg.data)
            self.obstacles = data.get("obstacles", [])
        except Exception as e:
            rospy.logwarn_throttle(2.0, "[IVPF] Obstacle JSON parse error: %s", e)

    def _held_cb(self, msg):
        try:
            data = json.loads(msg.data)
            if data.get("reset", False):
                self.active = False
                self.reached_seq = None
                self.p_tan_active = None
                self.p_tan_start_time = 0.0
                self.stall_counter = 0
                self.settle_counter = 0
                self.holding = False
                self.held_offset_ee = None
                if self.q_live is not None:
                    self.q_cmd = self.q_live.copy()
                rospy.loginfo("[IVPF] Controller reset by Unity Play startup.")
                return

            holding = bool(data.get("holding", False))
            if not holding:
                self.holding = False
                self.held_offset_ee = None
                rospy.loginfo("[IVPF] Held object detached.")
                return

            self.holding = True
            self.held_radius = float(data.get("radius", self.default_tomato_radius)) + self.tomato_margin
            pos = data.get("pos", None)
            if pos is not None and self.q_live is not None:
                p_ee, R_ee, _, _, _, _ = self.kin.fk(self.q_live)
                p_tom = np.array(pos, dtype=float)
                self.held_offset_ee = R_ee.T @ (p_tom - p_ee)
                rospy.loginfo("[IVPF] Held tomato attached: radius=%.3fm, tool0_offset=%s",
                              self.held_radius, np.round(self.held_offset_ee, 3).tolist())
            else:
                self.held_offset_ee = None
                rospy.loginfo("[IVPF] Held tomato attached (fallback drop=%.3fm, radius=%.3fm).",
                              self.default_tomato_drop, self.held_radius)
        except Exception as e:
            rospy.logwarn_throttle(2.0, "[IVPF] Held-object JSON parse error: %s", e)

    def _is_goal_surrounding_box(self, p_tcp_goal, box_center, box_size, R_box=None, thresh=0.35):
        """True if a static box sits near the target TCP (e.g., basket walls enclosing the destination)."""
        _, _, _, d = signed_segment_to_box(p_tcp_goal, p_tcp_goal, box_center, box_size, R_box=R_box, samples=1)
        return d < thresh

    def compute_attractive_vel(self, p_ee, R_ee):
        err_p = self.target_pos - p_ee
        rho_g = float(np.linalg.norm(err_p))
        if rho_g > 1e-6:
            u_g = err_p / rho_g
            if self.mode == "ivpf" and rho_g >= self.rho_g0:
                v_lin = self.zeta * self.rho_g0 * u_g
            else:
                v_lin = self.zeta * err_p
        else:
            v_lin = np.zeros(3)

        lin_mag = float(np.linalg.norm(v_lin))
        if lin_mag > self.max_lin_vel:
            v_lin = v_lin * (self.max_lin_vel / lin_mag)
        elif rho_g > self.pos_tol and 1e-6 < lin_mag < self.min_lin_vel:
            v_lin = v_lin * (self.min_lin_vel / lin_mag)

        err_w = rotation_error_vec(R_ee, self.target_rot)
        v_ang = self.zeta_a * err_w
        ang_mag = float(np.linalg.norm(v_ang))
        if ang_mag > self.max_ang_vel:
            v_ang = v_ang * (self.max_ang_vel / ang_mag)

        return v_lin, v_ang, rho_g, float(np.linalg.norm(err_w))

    def compute_repulsive_vel(self, O, T, u_OP, signed_surface_dist, V_obs, link_radius,
                              rho0_override=None, k_rep_override=None, hard_margin=0.015,
                              v_rep_max_override=None):
        v_mag = float(np.linalg.norm(V_obs))
        if rho0_override is not None:
            rho0 = rho0_override
        elif self.mode == "vpf" or v_mag <= 1e-6:
            rho0 = self.rho01
        elif v_mag >= self.v_obs0:
            rho0 = self.rho02
        else:
            rho0 = self.rho01 + ((self.rho02 - self.rho01) / self.v_obs0) * v_mag

        k_rep = self.k_rep if k_rep_override is None else k_rep_override
        v_cap = self.v_rep_max if v_rep_max_override is None else v_rep_max_override

        raw_rho_b = signed_surface_dist - link_radius
        if raw_rho_b >= rho0:
            return np.zeros(3), raw_rho_b

        rho_b = max(0.008, raw_rho_b)

        if self.mode == "vpf":
            s1 = k_rep * (1.0 / rho_b - 1.0 / rho0) / (rho_b ** 2)
            v_rep = s1 * u_OP
            mag = float(np.linalg.norm(v_rep))
            return (v_rep * (v_cap / mag) if mag > v_cap else v_rep), raw_rho_b

        vec_OT = T - O
        ot_norm = float(np.linalg.norm(vec_OT))
        u_OT = vec_OT / ot_norm if ot_norm > 1e-6 else u_OP

        cos_tar = float(np.clip(np.dot(u_OP, u_OT), -0.9999, 0.9999))
        theta_tar = math.acos(cos_tar)
        sin_tar = math.sqrt(max(1e-8, 1.0 - cos_tar * cos_tar))
        grad_theta_tar = -(u_OT - cos_tar * u_OP) / (rho_b * sin_tar)

        if v_mag > 1e-6:
            u_V = V_obs / v_mag
            cos_v = float(np.clip(np.dot(-u_OP, u_V), -0.9999, 0.9999))
            theta_v = math.acos(cos_v)
            sin_v = math.sqrt(max(1e-8, 1.0 - cos_v * cos_v))
            grad_theta_v = (u_V + cos_v * u_OP) / (rho_b * sin_v)
        else:
            theta_v = 0.0
            grad_theta_v = np.zeros(3)

        rv = self.r_coef * v_mag
        denom_pow = (1.0 + rv) ** self.n_order
        ratio_pow = (rv / (1.0 + rv)) ** self.n_order if rv > 0.0 else 0.0
        sigma_s = (self.a_coef * theta_tar) / denom_pow + ratio_pow
        sigma_d = self.b_coef * v_mag * theta_v

        exp_term = math.exp(float(np.clip(self.m_order * (sigma_s + sigma_d), -10.0, 5.0)))
        s1 = k_rep * (1.0 / rho_b - 1.0 / rho0) / (rho_b ** 2)
        s2 = 0.5 * k_rep * ((1.0 / rho_b - 1.0 / rho0) ** 2)

        w1 = s1 * exp_term
        w2 = (s2 * self.a_coef * self.m_order / denom_pow) * exp_term
        w3 = (s2 * self.m_order * self.b_coef * v_mag) * exp_term

        v_rep = w1 * u_OP - w2 * grad_theta_tar - w3 * grad_theta_v

        if raw_rho_b <= hard_margin:
            v_rep = v_cap * u_OP
        else:
            mag = float(np.linalg.norm(v_rep))
            if mag > v_cap:
                v_rep = v_rep * (v_cap / mag)

        return v_rep, raw_rho_b

    def pick_tangent_point(self, p_ee, p_tcp_goal, p_tomato=None):
        """Find nearest mid-path static box blocking the EE/tomato (excludes basket walls around goal)."""
        check_pt = p_tomato if p_tomato is not None else p_ee
        best_d, best_box = float("inf"), None
        best_id = ""
        for obs in self.obstacles:
            if obs.get("type") != "box":
                continue
            c = np.array(obs["pos"], dtype=float)
            s = np.array(obs["size"], dtype=float)
            R_box = obs_box_rotation(obs)
            if self._is_goal_surrounding_box(p_tcp_goal, c, s, R_box=R_box):
                continue
            _, _, _, d = signed_segment_to_box(check_pt, check_pt, c, s, R_box=R_box, samples=1)
            if d < best_d:
                best_d, best_box, best_id = d, (c, s, R_box), obs.get("id", "box")
        if best_box is None or best_d > self.rho01 + 0.18:
            return None, ""

        c, s, R_box = best_box
        half = 0.5 * s + self.tan_margin
        extra_z = (float(p_ee[2] - p_tomato[2]) + self.held_radius) if p_tomato is not None else 0.0
        extra_xy = self.held_radius if p_tomato is not None else 0.0

        local_offsets = [
            np.array([0.0,  half[1] + extra_xy, max(0.0, extra_z * 0.5)]),
            np.array([0.0, -half[1] - extra_xy, max(0.0, extra_z * 0.5)]),
            np.array([0.0,  0.0,                half[2] + max(0.0, extra_z)]),
        ]
        candidates = [c + R_box @ off for off in local_offsets]
        pt = min(candidates, key=lambda p: np.linalg.norm(p - p_ee) + 0.5 * np.linalg.norm(self.target_pos - p))
        return pt, best_id

    def publish_debug_arrows(self, p_ee, p_tcp, p_tomato, v_att, rep_arrows):
        ma = MarkerArray()
        clear_m = Marker()
        clear_m.action = Marker.DELETEALL
        ma.markers.append(clear_m)

        def make_arrow(mid, p0, vec, rgba):
            m = Marker()
            m.header.frame_id = self.base_link
            m.header.stamp = rospy.Time.now()
            m.ns = "ivpf_vectors"
            m.id = mid
            m.type = Marker.ARROW
            m.action = Marker.ADD
            p1 = p0 + vec * 0.4
            m.points = [Point(*p0), Point(*p1)]
            m.scale.x = 0.012
            m.scale.y = 0.025
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            return m

        def make_sphere(mid, ns, center, radius, rgba):
            m = Marker()
            m.header.frame_id = self.base_link
            m.header.stamp = rospy.Time.now()
            m.ns = ns
            m.id = mid
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position = Point(*center)
            m.pose.orientation.w = 1.0
            d = 2.0 * radius
            m.scale.x = d
            m.scale.y = d
            m.scale.z = d
            m.color.r, m.color.g, m.color.b, m.color.a = rgba
            return m

        ma.markers.append(make_arrow(0, p_ee, v_att, (0.1, 0.9, 0.2, 0.95)))
        ma.markers.append(make_sphere(100, "ivpf_tcp", p_tcp, 0.02, (1.0, 0.9, 0.1, 0.8)))
        if p_tomato is not None:
            ma.markers.append(make_sphere(101, "ivpf_held_tomato", p_tomato, self.held_radius, (1.0, 0.5, 0.0, 0.45)))

        # Visualize exact IVPF OBB boxes in translucent blue so RViz confirms alignment with green walls
        for b_idx, obs in enumerate(self.obstacles):
            if obs.get("type") != "box":
                continue
            m = Marker()
            m.header.frame_id = self.base_link
            m.header.stamp = rospy.Time.now()
            m.ns = "ivpf_obs_boxes"
            m.id = 200 + b_idx
            m.type = Marker.CUBE
            m.action = Marker.ADD
            pos = obs["pos"]
            size = obs["size"]
            q = obs.get("quat", [0.0, 0.0, 0.0, 1.0])
            m.pose.position = Point(pos[0], pos[1], pos[2])
            m.pose.orientation.x = q[0]
            m.pose.orientation.y = q[1]
            m.pose.orientation.z = q[2]
            m.pose.orientation.w = q[3]
            m.scale.x = size[0]
            m.scale.y = size[1]
            m.scale.z = size[2]
            m.color.r, m.color.g, m.color.b, m.color.a = (0.1, 0.45, 1.0, 0.28)
            ma.markers.append(m)

        for idx, (pt, rv) in enumerate(rep_arrows, start=1):
            ma.markers.append(make_arrow(idx, pt, rv, (1.0, 0.2, 0.1, 0.95)))
        self.debug_pub.publish(ma)

    def step(self, dt):
        if not self.active:
            if self.reached_seq is not None:
                self.idle_pub_counter += 1
                if self.idle_pub_counter >= max(1, int(self.rate_hz / 5.0)):
                    self.idle_pub_counter = 0
                    self.status_pub.publish(String(f"REACHED:{self.reached_seq}"))
            return

        if self.q_live is None or self.target_pos is None:
            return

        lead = np.clip(self.q_cmd - self.q_live, -self.max_cmd_lead, self.max_cmd_lead)
        q = self.q_live + lead
        p_ee, R_ee, p_tcp, j_origins, j_axes, segments = self.kin.fk(q)

        p_ee_live, R_ee_live, _, _, _, _ = self.kin.fk(self.q_live)
        live_pos_err = float(np.linalg.norm(self.target_pos - p_ee_live))
        live_ori_err = float(np.linalg.norm(rotation_error_vec(R_ee_live, self.target_rot)))

        joint_speed = 999.0
        if self.prev_q_live is not None:
            joint_speed = float(np.max(np.abs(self.q_live - self.prev_q_live))) / max(dt, 1e-4)
        self.prev_q_live = self.q_live.copy()

        exact_reached = (live_pos_err < self.pos_tol and live_ori_err < self.ori_tol)

        if (live_pos_err < self.settle_pos_tol
                and live_ori_err < self.settle_ori_tol
                and joint_speed < 0.04):
            self.settle_counter += 1
        else:
            self.settle_counter = 0

        settled_reached = (self.settle_counter >= int(self.settle_time_req * self.rate_hz))

        if exact_reached or settled_reached:
            reason = "exact" if exact_reached else "settled"
            self.active = False
            self.p_tan_active = None
            self.p_tan_start_time = 0.0
            self.settle_counter = 0
            self.reached_seq = self.target_seq
            self.idle_pub_counter = 0
            self.status_pub.publish(String(f"REACHED:{self.reached_seq}"))
            rospy.loginfo(
                "[IVPF] Target #%d reached (%s: pos_err=%.3fm, ori_err=%.2frad).",
                self.reached_seq, reason, live_pos_err, live_ori_err
            )
            return

        if live_pos_err < self.pos_tol and live_ori_err >= self.ori_tol:
            rospy.logwarn_throttle(
                1.5,
                "[IVPF] At target position (pos_err=%.3fm) but waiting on orientation (ori_err=%.2frad > %.2f)!",
                live_pos_err, live_ori_err, self.ori_tol
            )

        p_tomato = None
        if self.holding:
            if self.held_offset_ee is not None:
                p_tomato = p_ee + R_ee @ self.held_offset_ee
            else:
                p_tomato = p_tcp + np.array([0.0, 0.0, -self.default_tomato_drop])
            segments.append(("held_tomato", p_tomato, p_tomato, 6, self.held_radius))

        v_att_lin, v_att_ang, pos_err, ori_err = self.compute_attractive_vel(p_ee, R_ee)

        p_tcp_goal = self.target_pos + self.target_rot @ (self.kin.tcp_axis * TCP_OFFSET)

        # Local-minimum detection -> Tangential velocity (Sec. 2.4, IVPF only, mid-path obstacles only)
        att_weight = 1.0
        v_tan = np.zeros(3)
        if self.mode == "ivpf":
            if self.p_tan_active is None and pos_err > 0.18:
                if self.prev_ee_pos is not None and np.linalg.norm(p_ee - self.prev_ee_pos) < 0.001:
                    self.stall_counter += 1
                else:
                    self.stall_counter = max(0, self.stall_counter - 1)

                if self.stall_counter >= 30:
                    pt, box_id = self.pick_tangent_point(p_ee, p_tcp_goal, p_tomato)
                    if pt is not None:
                        self.p_tan_active = pt
                        self.p_tan_start_time = rospy.get_time()
                        rospy.loginfo("[IVPF] Local minimum on '%s' -> tangent escape %s",
                                      box_id, np.round(pt, 3).tolist())
                    else:
                        self.stall_counter = 0
            else:
                self.stall_counter = 0

            if self.p_tan_active is not None:
                to_tan = self.p_tan_active - p_ee
                rho_t = float(np.linalg.norm(to_tan))
                timed_out = (rospy.get_time() - self.p_tan_start_time) > 3.0
                if rho_t < 0.05 or pos_err < 0.12 or timed_out:
                    rospy.loginfo("[IVPF] Clearing tangent escape (rho_t=%.3f, timed_out=%s).",
                                  rho_t, timed_out)
                    self.p_tan_active = None
                    self.stall_counter = 0
                else:
                    att_weight = 0.2
                    v_tan = (self.tan_mu * rho_t + self.tan_delta) * (to_tan / rho_t)

        self.prev_ee_pos = p_ee.copy()

        # 1) Attractive (+ tangential) joint velocity
        V_att = np.concatenate([att_weight * v_att_lin + v_tan, v_att_ang])
        J_ee = self.kin.jacobian_6x6(p_ee, j_origins, j_axes)
        q_dot = dls_solve(J_ee, V_att)

        # 2) Repulsive joint velocity + whole-body barrier constraints across ALL 5 segments
        rep_arrows = []
        barrier_constraints = []
        min_clearance = float("inf")
        min_pair = ""

        # Precompute box rotation matrices & goal-surrounding flags once per tick
        obs_cache = []
        for obs in self.obstacles:
            otype = obs.get("type", "sphere")
            V_obs = np.array(obs.get("vel", [0.0, 0.0, 0.0]), dtype=float)
            obs_speed = float(np.linalg.norm(V_obs))
            is_static = (otype != "sphere") and (obs_speed <= 1e-6)
            is_moving = obs_speed > 0.02
            c = np.array(obs["pos"], dtype=float)
            if otype == "sphere":
                obs_cache.append((obs, otype, V_obs, is_static, is_moving, c, float(obs.get("radius", 0.06)), None, False))
            else:
                s = np.array(obs["size"], dtype=float)
                R_box = obs_box_rotation(obs)
                is_goal_box = is_static and self._is_goal_surrounding_box(p_tcp_goal, c, s, R_box=R_box)
                obs_cache.append((obs, otype, V_obs, is_static, is_moving, c, s, R_box, is_goal_box))

        xy_err = float(np.linalg.norm(self.target_pos[:2] - p_ee[:2]))

        for seg_name, a, b, active_j, link_r in segments:
            for obs, otype, V_obs, is_static, is_moving, c, dim, R_box, is_goal_box in obs_cache:
                rho0_ov = None
                k_rep_ov = None
                v_rep_max_ov = None
                b_dist = self.barrier_dist + (0.04 if is_moving else 0.0)
                hard_m = 0.015

                if otype == "sphere":
                    P, O, u_out, signed_d = signed_segment_to_sphere(a, b, c, dim)
                else:
                    P, O, u_out, signed_d = signed_segment_to_box(a, b, c, dim, R_box=R_box)

                    # Tighten bubble & cap repulsion ONLY for boxes surrounding the current target (basket walls)
                    if is_goal_box and (pos_err < 0.30 or xy_err < 0.14):
                        t = float(np.clip((min(pos_err, xy_err * 1.5) - 0.04) / 0.22, 0.0, 1.0))
                        rho0_ov = 0.040 + t * (self.rho01 - 0.040)
                        b_dist = 0.018 + t * (self.barrier_dist - 0.018)
                        k_rep_ov = self.k_rep * (0.20 + 0.80 * t)
                        v_rep_max_ov = 0.16 + t * (self.v_rep_max - 0.16)
                        hard_m = 0.008 + t * (0.015 - 0.008)

                v_rep, raw_rho_b = self.compute_repulsive_vel(
                    O, self.target_pos, u_out, signed_d, V_obs, link_r,
                    rho0_override=rho0_ov, k_rep_override=k_rep_ov,
                    hard_margin=hard_m, v_rep_max_override=v_rep_max_ov
                )
                if raw_rho_b < min_clearance:
                    min_clearance = raw_rho_b
                    min_pair = f"{seg_name}<->{obs.get('id', otype)}"

                Ji = self.kin.link_linear_jacobian(P, active_j, j_origins, j_axes)
                if float(np.linalg.norm(v_rep)) > 1e-4:
                    q_dot[:active_j] += dls_solve(Ji, v_rep)
                    rep_arrows.append((P, v_rep))

                if raw_rho_b < b_dist:
                    barrier_constraints.append((raw_rho_b, Ji, active_j, u_out, V_obs, b_dist, hard_m))

            # Table-floor guard for wrist, gripper, and held tomato
            if seg_name in ("wrist", "gripper", "held_tomato"):
                lowest_p = a if a[2] < b[2] else b
                eff_z = lowest_p[2] - (link_r if seg_name == "held_tomato" else 0.0)
                if eff_z < self.table_z_min + 0.06:
                    push_z = 0.40 * (self.table_z_min + 0.06 - eff_z) / 0.06
                    Ji = self.kin.link_linear_jacobian(lowest_p, active_j, j_origins, j_axes)
                    q_dot[:active_j] += dls_solve(Ji, np.array([0.0, 0.0, min(0.55, push_z)]))

        # 3) Enforce whole-body velocity barriers (closest constraints first, 2 passes for multi-contact)
        if barrier_constraints:
            barrier_constraints.sort(key=lambda item: item[0])
            for _ in range(2):
                for raw_rho_b, Ji, active_j, u_out, V_obs, b_dist, hard_m in barrier_constraints:
                    q_dot = project_inward_link_vel(q_dot, Ji, active_j, u_out, V_obs, raw_rho_b,
                                                    barrier_dist=b_dist, hard_margin=hard_m)

        max_qd = float(np.max(np.abs(q_dot)))
        if max_qd > self.max_joint_speed:
            q_dot = q_dot * (self.max_joint_speed / max_qd)

        self.q_cmd = q + q_dot * dt

        rospy.loginfo_throttle(
            1.0,
            "[IVPF] #%d pos_err=%.3fm | ori_err=%.2frad | min_gap=%.3fm (%s) | tan=%s | settle=%d",
            self.target_seq, live_pos_err, live_ori_err,
            min_clearance if min_clearance < 99.0 else -1.0,
            min_pair or "none",
            self.p_tan_active is not None,
            self.settle_counter,
        )

        cmd = JointState()
        cmd.header.stamp = rospy.Time.now()
        cmd.name = ARM_JOINT_NAMES
        cmd.position = self.q_cmd.tolist()
        cmd.velocity = q_dot.tolist()
        self.cmd_pub.publish(cmd)
        self.status_pub.publish(String("MOVING"))
        self.publish_debug_arrows(p_ee, p_tcp, p_tomato, v_att_lin, rep_arrows)

    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        dt = 1.0 / self.rate_hz
        while not rospy.is_shutdown():
            self.step(dt)
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("ivpf_controller")
    IvpfControllerNode().spin()