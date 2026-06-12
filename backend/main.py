"""
FastAPI application: REST API for robot kinematics, trajectory planning, and collision detection.
"""
import numpy as np
from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel
from typing import List, Optional
import os

from .kinematics import (
    forward_kinematics, inverse_kinematics_all_solutions,
    select_best_solution, pose_to_dict, get_all_joint_transforms,
    check_singularity, jacobian, DEFAULT_DH_PARAMS, JOINT_LIMITS
)
from .trajectory import (
    joint_space_trajectory, cartesian_linear_trajectory,
    cartesian_arc_trajectory, multi_segment_joint_trajectory
)
from .collision import (
    check_collision, check_trajectory_collision,
    DEFAULT_OBSTACLES, SAFETY_MARGIN
)
from .database import (
    init_db, save_trajectory, get_trajectories, get_trajectory,
    save_obstacle_set, get_obstacle_sets, save_pose, get_saved_poses,
    delete_trajectory
)

app = FastAPI(title="6-DOF Robot Kinematics & Trajectory Planner")

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.on_event("startup")
def startup():
    init_db()


# --- Request/Response Models ---

class JointAnglesRequest(BaseModel):
    joint_angles: List[float]

class IKRequest(BaseModel):
    target_pose: List[List[float]]  # 4x4 matrix
    current_angles: Optional[List[float]] = None

class JointTrajectoryRequest(BaseModel):
    q_start: List[float]
    q_end: List[float]
    duration: float = 2.0
    num_points: int = 100
    name: Optional[str] = "joint_trajectory"

class CartesianLinearRequest(BaseModel):
    start_angles: List[float]
    target_pose: List[List[float]]  # 4x4 matrix
    duration: float = 2.0
    num_points: int = 100
    name: Optional[str] = "cartesian_linear"

class CartesianArcRequest(BaseModel):
    start_angles: List[float]
    via_pose: List[List[float]]
    end_pose: List[List[float]]
    duration: float = 3.0
    num_points: int = 150
    name: Optional[str] = "cartesian_arc"

class MultiSegmentRequest(BaseModel):
    waypoints: List[List[float]]
    durations: Optional[List[float]] = None
    num_points_per_seg: int = 50
    name: Optional[str] = "multi_segment"

class ObstacleSetRequest(BaseModel):
    name: str
    obstacles: List[dict]

class SavePoseRequest(BaseModel):
    name: str
    joint_angles: List[float]

class CollisionCheckRequest(BaseModel):
    joint_angles: List[float]
    obstacles: Optional[List[dict]] = None
    safety_margin: float = 0.05


# --- Kinematics Endpoints ---

@app.get("/api/robot/info")
def get_robot_info():
    """Get robot DH parameters and joint limits."""
    return {
        "dh_params": DEFAULT_DH_PARAMS,
        "joint_limits": [{"min": lo, "max": hi} for lo, hi in JOINT_LIMITS],
        "num_joints": 6
    }


@app.post("/api/kinematics/forward")
def compute_forward_kinematics(req: JointAnglesRequest):
    """Compute end-effector pose from joint angles."""
    if len(req.joint_angles) != 6:
        raise HTTPException(400, "Exactly 6 joint angles required")
    T = forward_kinematics(req.joint_angles)
    transforms = get_all_joint_transforms(req.joint_angles)
    is_sing, manip = check_singularity(req.joint_angles)
    return {
        "ee_pose": pose_to_dict(T),
        "joint_transforms": [t.tolist() for t in transforms],
        "singularity": {"is_singular": bool(is_sing), "manipulability": float(manip)}
    }


@app.post("/api/kinematics/inverse")
def compute_inverse_kinematics(req: IKRequest):
    """Compute all IK solutions and select best one."""
    target = np.array(req.target_pose)
    if target.shape != (4, 4):
        raise HTTPException(400, "Target pose must be 4x4 matrix")

    current = req.current_angles if req.current_angles else [0.0] * 6
    solutions = inverse_kinematics_all_solutions(target)

    if not solutions:
        raise HTTPException(404, "No IK solution found")

    best = select_best_solution(solutions, current)
    solutions_list = [sol.tolist() for sol in solutions]

    # Compute cost for each solution
    solutions_with_cost = []
    for sol in solutions:
        cost = float(np.sum(np.abs(sol - np.array(current))))
        T_verify = forward_kinematics(sol.tolist())
        pos_error = float(np.linalg.norm(target[:3, 3] - T_verify[:3, 3]))
        solutions_with_cost.append({
            "angles": sol.tolist(),
            "travel_cost": cost,
            "position_error": pos_error
        })

    solutions_with_cost.sort(key=lambda x: x["travel_cost"])

    return {
        "best_solution": best.tolist() if best is not None else None,
        "all_solutions": solutions_with_cost,
        "num_solutions": len(solutions)
    }


@app.post("/api/kinematics/jacobian")
def compute_jacobian(req: JointAnglesRequest):
    """Compute Jacobian matrix at given configuration."""
    if len(req.joint_angles) != 6:
        raise HTTPException(400, "Exactly 6 joint angles required")
    J = jacobian(req.joint_angles)
    is_sing, manip = check_singularity(req.joint_angles)
    return {
        "jacobian": J.tolist(),
        "manipulability": float(manip),
        "is_singular": bool(is_sing)
    }


# --- Trajectory Planning Endpoints ---

@app.post("/api/trajectory/joint-space")
def plan_joint_trajectory(req: JointTrajectoryRequest):
    """Plan joint-space trajectory with quintic polynomial."""
    if len(req.q_start) != 6 or len(req.q_end) != 6:
        raise HTTPException(400, "Start and end must have 6 joint angles")

    traj = joint_space_trajectory(req.q_start, req.q_end, req.duration, req.num_points)
    collision = check_trajectory_collision(traj)
    traj_id = save_trajectory(req.name, "joint_space", traj, collision)

    return {
        "trajectory_id": traj_id,
        "trajectory": traj,
        "collision": collision
    }


@app.post("/api/trajectory/cartesian-linear")
def plan_cartesian_linear(req: CartesianLinearRequest):
    """Plan Cartesian linear trajectory."""
    if len(req.start_angles) != 6:
        raise HTTPException(400, "Start angles must have 6 values")

    T_start = forward_kinematics(req.start_angles)
    T_end = np.array(req.target_pose)
    if T_end.shape != (4, 4):
        raise HTTPException(400, "Target pose must be 4x4 matrix")

    traj = cartesian_linear_trajectory(T_start, T_end, req.start_angles,
                                        req.duration, req.num_points)
    collision = check_trajectory_collision(traj)
    traj_id = save_trajectory(req.name, "cartesian_linear", traj, collision)

    return {
        "trajectory_id": traj_id,
        "trajectory": traj,
        "collision": collision
    }


@app.post("/api/trajectory/cartesian-arc")
def plan_cartesian_arc(req: CartesianArcRequest):
    """Plan Cartesian circular arc trajectory."""
    if len(req.start_angles) != 6:
        raise HTTPException(400, "Start angles must have 6 values")

    T_start = forward_kinematics(req.start_angles)
    T_via = np.array(req.via_pose)
    T_end = np.array(req.end_pose)

    traj = cartesian_arc_trajectory(T_start, T_via, T_end, req.start_angles,
                                     req.duration, req.num_points)
    collision = check_trajectory_collision(traj)
    traj_id = save_trajectory(req.name, "cartesian_arc", traj, collision)

    return {
        "trajectory_id": traj_id,
        "trajectory": traj,
        "collision": collision
    }


@app.post("/api/trajectory/multi-segment")
def plan_multi_segment(req: MultiSegmentRequest):
    """Plan multi-segment joint-space trajectory."""
    for wp in req.waypoints:
        if len(wp) != 6:
            raise HTTPException(400, "Each waypoint must have 6 angles")

    traj = multi_segment_joint_trajectory(req.waypoints, req.durations, req.num_points_per_seg)
    collision = check_trajectory_collision(traj)
    traj_id = save_trajectory(req.name, "multi_segment", traj, collision)

    return {
        "trajectory_id": traj_id,
        "trajectory": traj,
        "collision": collision
    }


@app.get("/api/trajectory/list")
def list_trajectories():
    """List all saved trajectories."""
    return get_trajectories()


@app.get("/api/trajectory/{traj_id}")
def get_trajectory_by_id(traj_id: int):
    """Get a saved trajectory by ID."""
    traj = get_trajectory(traj_id)
    if not traj:
        raise HTTPException(404, "Trajectory not found")
    return traj


@app.delete("/api/trajectory/{traj_id}")
def delete_trajectory_by_id(traj_id: int):
    """Delete a trajectory."""
    if not delete_trajectory(traj_id):
        raise HTTPException(404, "Trajectory not found")
    return {"ok": True}


# --- Collision Detection Endpoints ---

@app.post("/api/collision/check")
def collision_check(req: CollisionCheckRequest):
    """Check collision for a single configuration."""
    if len(req.joint_angles) != 6:
        raise HTTPException(400, "Exactly 6 joint angles required")
    obstacles = req.obstacles if req.obstacles else DEFAULT_OBSTACLES
    return check_collision(req.joint_angles, obstacles, req.safety_margin)


@app.get("/api/obstacles")
def get_obstacles():
    """Get default obstacles."""
    return {"obstacles": DEFAULT_OBSTACLES, "safety_margin": SAFETY_MARGIN}


@app.post("/api/obstacles")
def create_obstacle_set(req: ObstacleSetRequest):
    """Save a custom obstacle set."""
    obs_id = save_obstacle_set(req.name, req.obstacles)
    return {"id": obs_id}


@app.get("/api/obstacles/sets")
def list_obstacle_sets():
    """List saved obstacle sets."""
    return get_obstacle_sets()


# --- Pose Storage ---

@app.post("/api/poses")
def save_robot_pose(req: SavePoseRequest):
    """Save a named robot pose."""
    if len(req.joint_angles) != 6:
        raise HTTPException(400, "Exactly 6 joint angles required")
    T = forward_kinematics(req.joint_angles)
    ee_pose = pose_to_dict(T)
    pose_id = save_pose(req.name, req.joint_angles, ee_pose)
    return {"id": pose_id, "ee_pose": ee_pose}


@app.get("/api/poses")
def list_saved_poses():
    """List saved poses."""
    return get_saved_poses()


# Mount static files for frontend (if built)
frontend_dist = os.path.join(os.path.dirname(os.path.dirname(__file__)), "frontend", "dist")
if os.path.isdir(frontend_dist):
    app.mount("/", StaticFiles(directory=frontend_dist, html=True), name="frontend")
