"""
Trajectory planning: joint-space 5th-order polynomial, Cartesian linear/arc paths,
singularity-robust resolved-rate control with adaptive damping.
"""
import numpy as np
from typing import List, Tuple, Optional
from .kinematics import (
    forward_kinematics, inverse_kinematics_numerical, jacobian,
    check_singularity, normalize_angles, get_all_joint_transforms,
    check_joint_limits, JOINT_LIMITS, DEFAULT_DH_PARAMS
)


def quintic_polynomial_coeffs(q0: float, qf: float, T: float,
                              v0: float = 0, vf: float = 0,
                              a0: float = 0, af: float = 0) -> np.ndarray:
    """Compute 5th-order polynomial coefficients (precompute once per segment)."""
    T2 = T * T
    T3 = T2 * T
    T4 = T3 * T
    T5 = T4 * T
    A = np.array([
        [1, 0, 0, 0, 0, 0],
        [0, 1, 0, 0, 0, 0],
        [0, 0, 2, 0, 0, 0],
        [1, T, T2, T3, T4, T5],
        [0, 1, 2*T, 3*T2, 4*T3, 5*T4],
        [0, 0, 2, 6*T, 12*T2, 20*T3],
    ])
    b = np.array([q0, v0, a0, qf, vf, af])
    return np.linalg.solve(A, b)


def eval_quintic(coeffs: np.ndarray, t: float) -> Tuple[float, float, float]:
    """Evaluate quintic polynomial and its derivatives at time t."""
    pos = coeffs[0] + coeffs[1]*t + coeffs[2]*t**2 + coeffs[3]*t**3 + coeffs[4]*t**4 + coeffs[5]*t**5
    vel = coeffs[1] + 2*coeffs[2]*t + 3*coeffs[3]*t**2 + 4*coeffs[4]*t**3 + 5*coeffs[5]*t**4
    acc = 2*coeffs[2] + 6*coeffs[3]*t + 12*coeffs[4]*t**2 + 20*coeffs[5]*t**3
    return pos, vel, acc


def joint_space_trajectory(q_start: List[float], q_end: List[float],
                           duration: float = 2.0, num_points: int = 100,
                           v_start: List[float] = None,
                           v_end: List[float] = None,
                           a_start: List[float] = None,
                           a_end: List[float] = None) -> dict:
    """
    Plan joint-space trajectory using 5th order polynomial.
    Guarantees continuous velocity and acceleration at start/end.
    """
    n_joints = len(q_start)
    if v_start is None:
        v_start = [0.0] * n_joints
    if v_end is None:
        v_end = [0.0] * n_joints
    if a_start is None:
        a_start = [0.0] * n_joints
    if a_end is None:
        a_end = [0.0] * n_joints

    # Precompute coefficients for each joint
    all_coeffs = []
    for j in range(n_joints):
        c = quintic_polynomial_coeffs(q_start[j], q_end[j], duration,
                                      v_start[j], v_end[j], a_start[j], a_end[j])
        all_coeffs.append(c)

    times = np.linspace(0, duration, num_points)
    positions = np.zeros((num_points, n_joints))
    velocities = np.zeros((num_points, n_joints))
    accelerations = np.zeros((num_points, n_joints))

    for j in range(n_joints):
        for i, t in enumerate(times):
            p, v, a = eval_quintic(all_coeffs[j], t)
            positions[i, j] = p
            velocities[i, j] = v
            accelerations[i, j] = a

    ee_poses = []
    for i in range(num_points):
        T = forward_kinematics(positions[i].tolist())
        ee_poses.append(T[:3, 3].tolist())

    return {
        "times": times.tolist(),
        "positions": positions.tolist(),
        "velocities": velocities.tolist(),
        "accelerations": accelerations.tolist(),
        "ee_positions": ee_poses,
        "duration": duration,
        "type": "joint_space_quintic"
    }


def slerp_rotation(R_start: np.ndarray, R_end: np.ndarray, t: float) -> np.ndarray:
    """Spherical linear interpolation between two rotation matrices."""
    R_diff = R_start.T @ R_end
    trace_val = np.clip((np.trace(R_diff) - 1) / 2, -1, 1)
    angle = np.arccos(trace_val)
    if abs(angle) < 1e-10:
        return R_start.copy()

    sin_angle = np.sin(angle)
    if abs(sin_angle) < 1e-10:
        return R_start.copy()

    log_R = (angle / (2 * sin_angle)) * (R_diff - R_diff.T)
    axis = np.array([log_R[2, 1], log_R[0, 2], log_R[1, 0]])
    axis_norm = np.linalg.norm(axis)
    if axis_norm < 1e-10:
        return R_start.copy()
    axis = axis / axis_norm
    theta = angle * t

    K = np.array([
        [0, -axis[2], axis[1]],
        [axis[2], 0, -axis[0]],
        [-axis[1], axis[0], 0]
    ])
    R_interp = np.eye(3) + np.sin(theta) * K + (1 - np.cos(theta)) * (K @ K)
    return R_start @ R_interp


# =========================================================================
# Singularity-robust resolved-rate IK for Cartesian paths
# Uses adaptive DLS + feedback correction + iterative refinement per step
# =========================================================================

def _compute_cartesian_error(T_current: np.ndarray, T_target: np.ndarray) -> np.ndarray:
    """Compute 6D task-space error (position + orientation)."""
    pos_err = T_target[:3, 3] - T_current[:3, 3]
    R_err = T_target[:3, :3] @ T_current[:3, :3].T
    trace_val = np.clip((np.trace(R_err) - 1) / 2, -1, 1)
    angle = np.arccos(trace_val)
    if abs(angle) < 1e-10:
        rot_err = np.zeros(3)
    else:
        sin_a = np.sin(angle)
        if abs(sin_a) < 1e-10:
            rot_err = np.zeros(3)
        else:
            rot_err = (angle / (2 * sin_a)) * np.array([
                R_err[2, 1] - R_err[1, 2],
                R_err[0, 2] - R_err[2, 0],
                R_err[1, 0] - R_err[0, 1]
            ])
    return np.concatenate([pos_err, rot_err])


def _adaptive_dls_step(q: np.ndarray, x_dot: np.ndarray,
                        manip_threshold: float = 0.015) -> Tuple[np.ndarray, float]:
    """
    Damped least squares with continuously adaptive damping.
    Returns (joint velocity/correction, manipulability).
    Damping: λ² = λ_max² * (1 - (w/w0)²) when w < w0, else 0.
    Zero damping far from singularity → undistorted Jacobian pseudoinverse → exact tracking.
    """
    J = jacobian(q.tolist())
    JJT = J @ J.T
    det_val = np.linalg.det(JJT)
    manip = float(np.sqrt(max(det_val, 0.0)))

    lambda_max = 0.06
    if manip < manip_threshold:
        ratio = manip / manip_threshold
        lam_sq = lambda_max**2 * (1.0 - ratio * ratio)
    else:
        lam_sq = 0.0

    q_dot = J.T @ np.linalg.solve(JJT + lam_sq * np.eye(6), x_dot)

    # Null-space singularity repulsion
    if manip < manip_threshold:
        JJT_reg = JJT + lam_sq * np.eye(6)
        Jinv = J.T @ np.linalg.inv(JJT_reg)
        N = np.eye(6) - Jinv @ J
        grad = np.zeros(6)
        if abs(q[4]) < 0.15:
            grad[4] = 0.6 * (0.15 - abs(q[4])) * (1 if q[4] >= 0 else -1)
        if abs(q[3]) < 0.1:
            grad[3] = 0.3 * (0.1 - abs(q[3])) * (1 if q[3] >= 0 else -1)
        q_dot += N @ grad

    return q_dot, manip


def _cartesian_path_follow(q_start: np.ndarray, poses: List[np.ndarray],
                           dt: float) -> Tuple[np.ndarray, List[dict]]:
    """
    Follow a Cartesian path using resolved-rate control with:
    1. Adaptive DLS (zero damping away from singularity → full precision)
    2. Newton-Raphson iterative correction at each waypoint
    3. Smooth joint-space clamping to prevent discontinuities
    """
    num_points = len(poses)
    joint_positions = np.zeros((num_points, 6))
    singularity_flags = []
    q = q_start.copy()
    joint_positions[0] = q

    max_joint_step = 0.25  # rad per timestep

    # First point singularity info
    _, m0 = _adaptive_dls_step(q, np.zeros(6))
    singularity_flags.append({
        "index": 0,
        "is_singular": bool(m0 < 0.02),
        "manipulability": m0
    })

    for i in range(1, num_points):
        T_target = poses[i]
        q_candidate = q.copy()

        # Newton-Raphson iterations to converge q to match T_target
        manip_here = m0
        max_iters = 8 if manip_here < 0.02 else 5

        for iteration in range(max_iters):
            T_current = forward_kinematics(q_candidate.tolist())
            error = _compute_cartesian_error(T_current, T_target)
            pos_err = np.linalg.norm(error[:3])
            rot_err = np.linalg.norm(error[3:])

            if pos_err < 5e-6 and rot_err < 5e-5:
                break  # Converged to ~5μm position accuracy

            # Use DLS to compute correction (acts as a Newton step)
            q_dot, manip_here = _adaptive_dls_step(q_candidate, error, manip_threshold=0.015)

            # Adaptive step size: full step when non-singular, smaller when singular
            if manip_here >= 0.015:
                alpha = 1.0
            else:
                alpha = 0.4 + 0.6 * (manip_here / 0.015)

            q_candidate = q_candidate + alpha * q_dot

            # Joint limits
            for j in range(6):
                lo, hi = JOINT_LIMITS[j]
                q_candidate[j] = np.clip(q_candidate[j], lo, hi)

        # Smoothness: limit total step from previous configuration
        delta = q_candidate - q
        max_delta = np.max(np.abs(delta))
        if max_delta > max_joint_step:
            q_candidate = q + delta * (max_joint_step / max_delta)

        q = q_candidate
        joint_positions[i] = q

        singularity_flags.append({
            "index": i,
            "is_singular": bool(manip_here < 0.02),
            "manipulability": float(manip_here)
        })

    return joint_positions, singularity_flags

    return joint_positions, singularity_flags


def cartesian_linear_trajectory(T_start: np.ndarray, T_end: np.ndarray,
                                 q_current: List[float],
                                 duration: float = 2.0,
                                 num_points: int = 100) -> dict:
    """
    Cartesian linear path: end-effector moves in a straight line.
    Uses resolved-rate control with adaptive damping for singularity robustness.
    """
    times = np.linspace(0, duration, num_points)
    dt = duration / (num_points - 1)
    p_start = T_start[:3, 3]
    p_end = T_end[:3, 3]
    R_start = T_start[:3, :3]
    R_end = T_end[:3, :3]

    # Generate target pose sequence
    poses = []
    for t_norm in np.linspace(0, 1, num_points):
        p_interp = (1 - t_norm) * p_start + t_norm * p_end
        R_interp = slerp_rotation(R_start, R_end, t_norm)
        T_target = np.eye(4)
        T_target[:3, :3] = R_interp
        T_target[:3, 3] = p_interp
        poses.append(T_target)

    q_start = np.array(q_current, dtype=float)
    joint_positions, singularity_flags = _cartesian_path_follow(q_start, poses, dt)

    # Compute actual EE positions (from resulting joint angles, not desired)
    ee_positions = []
    for i in range(num_points):
        T = forward_kinematics(joint_positions[i].tolist())
        ee_positions.append(T[:3, 3].tolist())

    velocities = np.gradient(joint_positions, dt, axis=0)
    accelerations = np.gradient(velocities, dt, axis=0)

    return {
        "times": times.tolist(),
        "positions": joint_positions.tolist(),
        "velocities": velocities.tolist(),
        "accelerations": accelerations.tolist(),
        "ee_positions": ee_positions,
        "singularity_flags": singularity_flags,
        "duration": duration,
        "type": "cartesian_linear"
    }


def _fit_circle_3points(p1, p2, p3) -> Tuple[Optional[np.ndarray], float, Optional[np.ndarray]]:
    """
    Fit a circle through 3 points in 3D space.
    Uses the circumcenter formula in the plane defined by the three points.
    Returns (center, radius, normal) or (None, 0, None) if points are collinear.
    """
    v1 = p2 - p1
    v2 = p3 - p1
    normal = np.cross(v1, v2)
    norm_len = np.linalg.norm(normal)
    if norm_len < 1e-10:
        return None, 0, None
    normal = normal / norm_len

    # Use the circumcenter in the local 2D frame
    # |p - p1|^2 = |p - p2|^2  and  |p - p1|^2 = |p - p3|^2
    # This gives two linear constraints on center coordinates
    d11 = np.dot(v1, v1)
    d22 = np.dot(v2, v2)
    d12 = np.dot(v1, v2)

    denom = 2 * (d11 * d22 - d12 * d12)
    if abs(denom) < 1e-12:
        return None, 0, None

    s = (d11 * d22 - d22 * d12) / denom
    t = (d22 * d11 - d11 * d12) / denom

    center = p1 + s * v1 + t * v2
    radius = float(np.linalg.norm(center - p1))
    return center, radius, normal


def _unwrap_arc_angles(angle_start: float, angle_via: float, angle_end: float) -> Tuple[float, float]:
    """
    Ensure via and end angles are in the correct order for continuous traversal.
    Returns (angle_via_unwrapped, angle_end_unwrapped) relative to angle_start=0.
    """
    # Normalize via to [0, 2*pi) relative to start
    via = (angle_via - angle_start) % (2 * np.pi)
    end = (angle_end - angle_start) % (2 * np.pi)

    # The arc must pass through via on the way to end.
    # If end < via, we need to go the "long way" (more than via angle)
    if end < via:
        end += 2 * np.pi

    return via, end


def cartesian_arc_trajectory(T_start: np.ndarray, T_via: np.ndarray, T_end: np.ndarray,
                              q_current: List[float],
                              duration: float = 3.0,
                              num_points: int = 150) -> dict:
    """
    Cartesian circular arc path through three points.
    Angle parameterization is continuous (no wraparound jumps).
    """
    p1 = T_start[:3, 3].copy()
    p2 = T_via[:3, 3].copy()
    p3 = T_end[:3, 3].copy()

    center, radius, normal = _fit_circle_3points(p1, p2, p3)
    if center is None:
        return cartesian_linear_trajectory(T_start, T_end, q_current, duration, num_points)

    # Build local orthonormal frame on the circle plane
    e1 = p1 - center
    e1_norm = np.linalg.norm(e1)
    if e1_norm < 1e-12:
        return cartesian_linear_trajectory(T_start, T_end, q_current, duration, num_points)
    e1 = e1 / e1_norm
    e2 = np.cross(normal, e1)
    e2 = e2 / np.linalg.norm(e2)

    # Compute angles in local frame
    def to_angle(p):
        v = p - center
        return np.arctan2(np.dot(v, e2), np.dot(v, e1))

    angle_start = to_angle(p1)  # Should be 0 by construction
    angle_via_raw = to_angle(p2)
    angle_end_raw = to_angle(p3)

    # Unwrap for continuity
    angle_via_unwrapped, angle_end_unwrapped = _unwrap_arc_angles(angle_start, angle_via_raw, angle_end_raw)

    # Linearly interpolate angle from 0 to angle_end_unwrapped
    times = np.linspace(0, duration, num_points)
    angles = np.linspace(0, angle_end_unwrapped, num_points)

    R_start = T_start[:3, :3]
    R_end = T_end[:3, :3]

    # Generate target poses along arc
    poses = []
    ee_desired = []
    for i, (angle, t_norm) in enumerate(zip(angles, np.linspace(0, 1, num_points))):
        p_interp = center + radius * (np.cos(angle) * e1 + np.sin(angle) * e2)
        R_interp = slerp_rotation(R_start, R_end, t_norm)
        T_target = np.eye(4)
        T_target[:3, :3] = R_interp
        T_target[:3, 3] = p_interp
        poses.append(T_target)
        ee_desired.append(p_interp.tolist())

    # Use resolved-rate path following
    dt = duration / (num_points - 1)
    q_start = np.array(q_current, dtype=float)
    joint_positions, singularity_flags = _cartesian_path_follow(q_start, poses, dt)

    # Actual EE positions from joint angles
    ee_positions = []
    for i in range(num_points):
        T = forward_kinematics(joint_positions[i].tolist())
        ee_positions.append(T[:3, 3].tolist())

    velocities = np.gradient(joint_positions, dt, axis=0)
    accelerations = np.gradient(velocities, dt, axis=0)

    return {
        "times": times.tolist(),
        "positions": joint_positions.tolist(),
        "velocities": velocities.tolist(),
        "accelerations": accelerations.tolist(),
        "ee_positions": ee_positions,
        "ee_desired": ee_desired,
        "singularity_flags": singularity_flags,
        "arc_info": {
            "center": center.tolist(),
            "radius": float(radius),
            "normal": normal.tolist(),
            "arc_angle_deg": float(np.degrees(angle_end_unwrapped))
        },
        "duration": duration,
        "type": "cartesian_arc"
    }


def multi_segment_joint_trajectory(waypoints: List[List[float]],
                                    durations: List[float] = None,
                                    num_points_per_seg: int = 50) -> dict:
    """Multi-segment trajectory with velocity continuity at waypoints."""
    n_segments = len(waypoints) - 1
    if durations is None:
        durations = [2.0] * n_segments

    all_times = []
    all_positions = []
    all_velocities = []
    all_accelerations = []
    all_ee = []

    t_offset = 0
    for seg in range(n_segments):
        q_start = waypoints[seg]
        q_end = waypoints[seg + 1]
        dur = durations[seg]

        if seg == 0:
            v_start = [0.0] * 6
        else:
            v_start = [(waypoints[seg+1][j] - waypoints[seg-1][j]) / (durations[seg-1] + durations[seg])
                       for j in range(6)]

        if seg == n_segments - 1:
            v_end = [0.0] * 6
        else:
            v_end = [(waypoints[seg+2][j] - waypoints[seg][j]) / (durations[seg] + durations[seg+1])
                     for j in range(6)]

        seg_traj = joint_space_trajectory(q_start, q_end, dur, num_points_per_seg,
                                          v_start=v_start, v_end=v_end)

        times_shifted = [t + t_offset for t in seg_traj["times"]]
        if seg > 0:
            times_shifted = times_shifted[1:]
            seg_traj["positions"] = seg_traj["positions"][1:]
            seg_traj["velocities"] = seg_traj["velocities"][1:]
            seg_traj["accelerations"] = seg_traj["accelerations"][1:]
            seg_traj["ee_positions"] = seg_traj["ee_positions"][1:]

        all_times.extend(times_shifted)
        all_positions.extend(seg_traj["positions"])
        all_velocities.extend(seg_traj["velocities"])
        all_accelerations.extend(seg_traj["accelerations"])
        all_ee.extend(seg_traj["ee_positions"])
        t_offset += dur

    return {
        "times": all_times,
        "positions": all_positions,
        "velocities": all_velocities,
        "accelerations": all_accelerations,
        "ee_positions": all_ee,
        "duration": sum(durations),
        "type": "multi_segment_joint"
    }
