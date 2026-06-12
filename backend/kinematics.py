"""
6-DOF serial robot kinematics: DH modeling, FK, IK (numerical, all solutions).
"""
import numpy as np
from typing import List, Tuple, Optional

# Standard DH parameters for a typical 6-axis industrial robot (similar to PUMA 560)
# Each row: [theta_offset, d, a, alpha] (angles in radians)
DEFAULT_DH_PARAMS = [
    # joint 1
    {"theta_offset": 0, "d": 0.4,   "a": 0.025, "alpha": -np.pi/2},
    # joint 2
    {"theta_offset": 0, "d": 0,     "a": 0.455, "alpha": 0},
    # joint 3
    {"theta_offset": 0, "d": 0,     "a": 0.035, "alpha": -np.pi/2},
    # joint 4
    {"theta_offset": 0, "d": 0.42,  "a": 0,     "alpha": np.pi/2},
    # joint 5
    {"theta_offset": 0, "d": 0,     "a": 0,     "alpha": -np.pi/2},
    # joint 6
    {"theta_offset": 0, "d": 0.08,  "a": 0,     "alpha": 0},
]

JOINT_LIMITS = [
    (-np.pi, np.pi),
    (-np.pi/2, np.pi*2/3),
    (-np.pi*2/3, np.pi*2/3),
    (-np.pi, np.pi),
    (-2*np.pi/3, 2*np.pi/3),
    (-np.pi, np.pi),
]


def dh_transform(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    """Compute the 4x4 homogeneous transform from DH parameters."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st*ca,  st*sa, a*ct],
        [st,  ct*ca, -ct*sa, a*st],
        [0,   sa,     ca,    d],
        [0,   0,      0,     1]
    ])


def forward_kinematics(joint_angles: List[float],
                        dh_params: List[dict] = None) -> np.ndarray:
    """Compute end-effector pose (4x4 homogeneous transform) from joint angles."""
    if dh_params is None:
        dh_params = DEFAULT_DH_PARAMS
    T = np.eye(4)
    for i, (q, dh) in enumerate(zip(joint_angles, dh_params)):
        theta = q + dh["theta_offset"]
        T = T @ dh_transform(theta, dh["d"], dh["a"], dh["alpha"])
    return T


def get_all_joint_transforms(joint_angles: List[float],
                             dh_params: List[dict] = None) -> List[np.ndarray]:
    """Return cumulative transforms for each joint frame (for visualization)."""
    if dh_params is None:
        dh_params = DEFAULT_DH_PARAMS
    transforms = [np.eye(4)]
    T = np.eye(4)
    for q, dh in zip(joint_angles, dh_params):
        theta = q + dh["theta_offset"]
        T = T @ dh_transform(theta, dh["d"], dh["a"], dh["alpha"])
        transforms.append(T.copy())
    return transforms


def rotation_to_euler_zyx(R: np.ndarray) -> np.ndarray:
    """Extract ZYX Euler angles from rotation matrix."""
    if abs(R[2, 0]) < 1.0 - 1e-6:
        pitch = np.arcsin(-R[2, 0])
        roll = np.arctan2(R[2, 1], R[2, 2])
        yaw = np.arctan2(R[1, 0], R[0, 0])
    else:
        pitch = np.pi/2 * (-1 if R[2, 0] > 0 else 1)
        roll = np.arctan2(-R[0, 1], R[0, 2])
        yaw = 0
    return np.array([roll, pitch, yaw])


def pose_to_dict(T: np.ndarray) -> dict:
    """Convert 4x4 homogeneous transform to position + euler angles dict."""
    pos = T[:3, 3].tolist()
    euler = rotation_to_euler_zyx(T[:3, :3]).tolist()
    return {
        "position": {"x": pos[0], "y": pos[1], "z": pos[2]},
        "orientation": {"roll": euler[0], "pitch": euler[1], "yaw": euler[2]},
        "matrix": T.tolist()
    }


def jacobian(joint_angles: List[float], dh_params: List[dict] = None) -> np.ndarray:
    """Compute 6x6 geometric Jacobian."""
    if dh_params is None:
        dh_params = DEFAULT_DH_PARAMS
    transforms = get_all_joint_transforms(joint_angles, dh_params)
    T_end = transforms[-1]
    p_end = T_end[:3, 3]
    J = np.zeros((6, 6))
    for i in range(6):
        T_i = transforms[i]
        z_i = T_i[:3, 2]
        p_i = T_i[:3, 3]
        J[:3, i] = np.cross(z_i, p_end - p_i)
        J[3:, i] = z_i
    return J


def check_singularity(joint_angles: List[float], threshold: float = 0.01) -> Tuple[bool, float]:
    """Check if configuration is near singularity. Returns (is_singular, manipulability)."""
    J = jacobian(joint_angles)
    manipulability = abs(np.linalg.det(J))
    return manipulability < threshold, manipulability


def inverse_kinematics_numerical(target_pose: np.ndarray,
                                  q_init: List[float] = None,
                                  dh_params: List[dict] = None,
                                  max_iter: int = 200,
                                  tol: float = 1e-6) -> Optional[np.ndarray]:
    """Numerical IK using damped least squares (Levenberg-Marquardt)."""
    if dh_params is None:
        dh_params = DEFAULT_DH_PARAMS
    if q_init is None:
        q_init = [0.0] * 6
    q = np.array(q_init, dtype=float)
    target_pos = target_pose[:3, 3]
    target_rot = target_pose[:3, :3]

    for _ in range(max_iter):
        T_curr = forward_kinematics(q.tolist(), dh_params)
        pos_err = target_pos - T_curr[:3, 3]
        R_err = target_rot @ T_curr[:3, :3].T
        angle = np.arccos(np.clip((np.trace(R_err) - 1) / 2, -1, 1))
        if abs(angle) < 1e-10:
            rot_err = np.zeros(3)
        else:
            rot_err = (angle / (2 * np.sin(angle))) * np.array([
                R_err[2, 1] - R_err[1, 2],
                R_err[0, 2] - R_err[2, 0],
                R_err[1, 0] - R_err[0, 1]
            ])

        error = np.concatenate([pos_err, rot_err])
        if np.linalg.norm(error) < tol:
            q = normalize_angles(q)
            if check_joint_limits(q):
                return q
            return None

        J = jacobian(q.tolist(), dh_params)
        lambda_sq = 0.01
        dq = J.T @ np.linalg.solve(J @ J.T + lambda_sq * np.eye(6), error)
        q += dq

    q = normalize_angles(q)
    T_final = forward_kinematics(q.tolist(), dh_params)
    pos_err = np.linalg.norm(target_pose[:3, 3] - T_final[:3, 3])
    if pos_err < 1e-3 and check_joint_limits(q):
        return q
    return None


def normalize_angles(q: np.ndarray) -> np.ndarray:
    """Normalize angles to [-pi, pi]."""
    return np.arctan2(np.sin(q), np.cos(q))


def check_joint_limits(q: np.ndarray) -> bool:
    """Check if all joints are within limits."""
    for i, (lo, hi) in enumerate(JOINT_LIMITS):
        if q[i] < lo - 0.01 or q[i] > hi + 0.01:
            return False
    return True


def inverse_kinematics_all_solutions(target_pose: np.ndarray,
                                      dh_params: List[dict] = None,
                                      num_seeds: int = 32) -> List[np.ndarray]:
    """Find multiple IK solutions by trying different initial seeds."""
    if dh_params is None:
        dh_params = DEFAULT_DH_PARAMS
    solutions = []
    seeds = []
    for _ in range(num_seeds):
        seed = []
        for lo, hi in JOINT_LIMITS:
            seed.append(np.random.uniform(lo, hi))
        seeds.append(seed)
    seeds.append([0.0] * 6)

    for seed in seeds:
        sol = inverse_kinematics_numerical(target_pose, seed, dh_params)
        if sol is not None:
            is_duplicate = False
            for existing in solutions:
                if np.allclose(sol, existing, atol=0.05):
                    is_duplicate = True
                    break
            if not is_duplicate:
                solutions.append(sol)
    return solutions


def select_best_solution(solutions: List[np.ndarray],
                          current_angles: List[float]) -> Optional[np.ndarray]:
    """Select solution with minimum joint travel from current configuration."""
    if not solutions:
        return None
    current = np.array(current_angles)
    best = None
    best_cost = float('inf')
    for sol in solutions:
        cost = np.sum(np.abs(sol - current))
        if cost < best_cost:
            best_cost = cost
            best = sol
    return best
