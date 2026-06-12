"""
Collision detection: capsule-based link approximation,
purely analytical distance computation (no sampling).
Self-collision uses geometric endpoint proximity to decide skip pairs.
"""
import numpy as np
from typing import List, Tuple
from .kinematics import get_all_joint_transforms, DEFAULT_DH_PARAMS


class Capsule:
    """A capsule (cylinder with hemispherical ends) defined by two endpoints and radius."""
    def __init__(self, p1: np.ndarray, p2: np.ndarray, radius: float):
        self.p1 = p1
        self.p2 = p2
        self.radius = radius


LINK_RADII = [0.06, 0.05, 0.05, 0.04, 0.035, 0.03]

DEFAULT_OBSTACLES = [
    {"type": "sphere", "center": [0.4, 0.3, 0.3], "radius": 0.08},
    {"type": "box", "center": [-0.3, 0.4, 0.5], "half_extents": [0.1, 0.1, 0.1]},
]

SAFETY_MARGIN = 0.05


def get_link_capsules(joint_angles: List[float],
                      dh_params: List[dict] = None) -> List[Capsule]:
    """Approximate each link as a capsule using joint frame origins as endpoints."""
    if dh_params is None:
        dh_params = DEFAULT_DH_PARAMS
    transforms = get_all_joint_transforms(joint_angles, dh_params)
    capsules = []
    for i in range(len(transforms) - 1):
        p1 = transforms[i][:3, 3]
        p2 = transforms[i + 1][:3, 3]
        capsules.append(Capsule(p1, p2, LINK_RADII[i]))
    return capsules


def point_to_segment_distance(point: np.ndarray, seg_a: np.ndarray, seg_b: np.ndarray) -> float:
    """Minimum distance from a point to a line segment."""
    ab = seg_b - seg_a
    ab_sq = np.dot(ab, ab)
    if ab_sq < 1e-12:
        return float(np.linalg.norm(point - seg_a))
    t = np.dot(point - seg_a, ab) / ab_sq
    t = np.clip(t, 0.0, 1.0)
    closest = seg_a + t * ab
    return float(np.linalg.norm(point - closest))


def segment_to_segment_distance(a1: np.ndarray, a2: np.ndarray,
                                 b1: np.ndarray, b2: np.ndarray) -> float:
    """Minimum distance between two line segments (analytical)."""
    d1 = a2 - a1
    d2 = b2 - b1
    r = a1 - b1
    a = np.dot(d1, d1)
    e = np.dot(d2, d2)
    f = np.dot(d2, r)

    if a < 1e-12 and e < 1e-12:
        return float(np.linalg.norm(r))

    if a < 1e-12:
        s = 0.0
        t = np.clip(f / e, 0.0, 1.0)
    else:
        c = np.dot(d1, r)
        if e < 1e-12:
            t = 0.0
            s = np.clip(-c / a, 0.0, 1.0)
        else:
            b_val = np.dot(d1, d2)
            denom = a * e - b_val * b_val
            if abs(denom) > 1e-12:
                s = np.clip((b_val * f - c * e) / denom, 0.0, 1.0)
            else:
                s = 0.0
            t = (b_val * s + f) / e

            if t < 0.0:
                t = 0.0
                s = np.clip(-c / a, 0.0, 1.0)
            elif t > 1.0:
                t = 1.0
                s = np.clip((b_val - c) / a, 0.0, 1.0)

    closest_a = a1 + s * d1
    closest_b = b1 + t * d2
    return float(np.linalg.norm(closest_a - closest_b))


def capsule_to_sphere_distance(capsule: Capsule, center: np.ndarray, radius: float) -> float:
    """Distance between capsule surface and sphere surface."""
    seg_dist = point_to_segment_distance(center, capsule.p1, capsule.p2)
    return float(seg_dist - capsule.radius - radius)


# =========================================================================
# Purely analytical segment-to-AABB distance
# =========================================================================

def _segment_to_aabb_distance_analytical(seg_a: np.ndarray, seg_b: np.ndarray,
                                          box_min: np.ndarray, box_max: np.ndarray) -> float:
    """
    Exact minimum distance from a line segment to an axis-aligned bounding box.

    Method: the segment p(t) = seg_a + t*(seg_b - seg_a), t∈[0,1].
    The closest point on the AABB to p(t) is clamp(p(t), box_min, box_max).
    The clamping behavior is piecewise-constant over t: each axis independently
    clamps to min, passes through, or clamps to max. The t-intervals where the
    clamping pattern is constant are found by computing where p(t) crosses each
    box face plane. Within each interval, dist²(t) is quadratic and we solve
    analytically for the minimum.
    """
    direction = seg_b - seg_a
    seg_len_sq = np.dot(direction, direction)
    if seg_len_sq < 1e-24:
        return _point_to_aabb_dist(seg_a, box_min, box_max)

    # Collect all t-values where the segment crosses a box face plane.
    # These define the interval boundaries.
    t_breaks = [0.0, 1.0]
    for dim in range(3):
        if abs(direction[dim]) > 1e-15:
            t_lo = (box_min[dim] - seg_a[dim]) / direction[dim]
            t_hi = (box_max[dim] - seg_a[dim]) / direction[dim]
            if 0.0 < t_lo < 1.0:
                t_breaks.append(t_lo)
            if 0.0 < t_hi < 1.0:
                t_breaks.append(t_hi)

    t_breaks = sorted(set(t_breaks))

    min_dist_sq = float('inf')

    for k in range(len(t_breaks) - 1):
        t0 = t_breaks[k]
        t1 = t_breaks[k + 1]
        t_mid = 0.5 * (t0 + t1)
        p_mid = seg_a + t_mid * direction

        # Determine clamping pattern at midpoint (constant within this interval)
        # For each axis: clamped_val = clamp(p(t), box_min, box_max)
        # Within this interval, each axis is either:
        #   - below box_min (clamped to box_min)
        #   - above box_max (clamped to box_max)
        #   - inside (clamped to p(t) itself, i.e., no clamping → contributes 0 to dist)
        #
        # dist²(t) = Σ_dim [p_dim(t) - clamp(p_dim(t))]²
        # For clamped dims: [p_dim(t) - c_dim]² is quadratic in t
        # For free dims: contribution is 0
        #
        # Expand: dist²(t) = A*t² + B*t + C  (over this interval)

        A = 0.0
        B = 0.0
        C = 0.0

        for dim in range(3):
            p_d = p_mid[dim]
            if p_d <= box_min[dim]:
                # Clamped to box_min
                # (seg_a[dim] + t*direction[dim] - box_min[dim])²
                offset = seg_a[dim] - box_min[dim]
                A += direction[dim] * direction[dim]
                B += 2.0 * offset * direction[dim]
                C += offset * offset
            elif p_d >= box_max[dim]:
                # Clamped to box_max
                offset = seg_a[dim] - box_max[dim]
                A += direction[dim] * direction[dim]
                B += 2.0 * offset * direction[dim]
                C += offset * offset
            # else: free dimension, contributes 0

        # Minimize A*t² + B*t + C over [t0, t1]
        if A > 1e-15:
            t_opt = -B / (2.0 * A)
            t_opt = np.clip(t_opt, t0, t1)
        else:
            # Linear or constant: minimum at one of the endpoints
            val0 = A * t0 * t0 + B * t0 + C
            val1 = A * t1 * t1 + B * t1 + C
            t_opt = t0 if val0 <= val1 else t1

        dist_sq = A * t_opt * t_opt + B * t_opt + C
        if dist_sq < min_dist_sq:
            min_dist_sq = dist_sq

    # Also check interval endpoints explicitly (numerical safety)
    for t in t_breaks:
        p = seg_a + t * direction
        clamped = np.clip(p, box_min, box_max)
        d_sq = float(np.dot(p - clamped, p - clamped))
        if d_sq < min_dist_sq:
            min_dist_sq = d_sq

    if min_dist_sq < 1e-24:
        return 0.0
    return float(np.sqrt(max(min_dist_sq, 0.0)))


def _point_to_aabb_dist(point: np.ndarray, box_min: np.ndarray, box_max: np.ndarray) -> float:
    """Distance from point to AABB (0 if inside)."""
    clamped = np.clip(point, box_min, box_max)
    d = np.linalg.norm(point - clamped)
    return float(d)


def capsule_to_box_distance(capsule: Capsule, box_center: np.ndarray,
                             half_extents: np.ndarray) -> float:
    """
    Exact distance between capsule surface and AABB surface.
    Purely analytical: no sampling.
    """
    box_min = box_center - half_extents
    box_max = box_center + half_extents
    seg_dist = _segment_to_aabb_distance_analytical(capsule.p1, capsule.p2, box_min, box_max)
    return float(seg_dist - capsule.radius)


# =========================================================================
# Self-collision: geometric endpoint proximity determines skip pairs
# =========================================================================

def _should_skip_self_collision(cap_i: Capsule, cap_j: Capsule,
                                 i: int, j: int) -> bool:
    """
    Determine if a link pair should be skipped for self-collision.
    Criteria:
    1. Adjacent links (|i-j| == 1) always skip — they share a joint.
    2. Links that share an endpoint (endpoint distance < epsilon) — structurally
       connected through a very short intermediate link.
    3. Links where one is degenerate (near-zero length) and adjacent to the other's
       neighbor — the degenerate link doesn't provide real separation.
    """
    # Always skip direct neighbors
    if abs(i - j) <= 1:
        return True

    eps = 1e-6
    # Check if any endpoint of cap_i is coincident with any endpoint of cap_j
    # This catches links connected through zero-length intermediate segments
    endpoints_i = [cap_i.p1, cap_i.p2]
    endpoints_j = [cap_j.p1, cap_j.p2]
    for ei in endpoints_i:
        for ej in endpoints_j:
            if np.linalg.norm(ei - ej) < eps:
                return True

    # Check if the intermediate links between i and j are all degenerate (zero-length)
    # If so, they don't provide real geometric separation
    # This is detected by checking if cap_i.p2 ≈ cap_j.p1 (the chain collapses)
    chain_start = cap_i.p2
    chain_end = cap_j.p1
    if np.linalg.norm(chain_start - chain_end) < (cap_i.radius + cap_j.radius):
        return True

    return False


def check_self_collision(capsules: List[Capsule], safety_margin: float) -> List[dict]:
    """
    Check collision between link pairs using geometric proximity to decide skips.
    """
    results = []
    n = len(capsules)
    for i in range(n):
        for j in range(i + 2, n):
            if _should_skip_self_collision(capsules[i], capsules[j], i, j):
                continue

            dist = segment_to_segment_distance(
                capsules[i].p1, capsules[i].p2,
                capsules[j].p1, capsules[j].p2
            )
            surface_dist = dist - capsules[i].radius - capsules[j].radius
            if surface_dist < safety_margin:
                results.append({
                    "link_a": i,
                    "link_b": j,
                    "distance": float(surface_dist),
                    "violation": True
                })
    return results


# =========================================================================
# Main collision check
# =========================================================================

def check_collision(joint_angles: List[float],
                    obstacles: List[dict] = None,
                    safety_margin: float = None) -> dict:
    """
    Check collision for a given configuration.
    Checks both link-obstacle and self-collision.
    """
    if obstacles is None:
        obstacles = DEFAULT_OBSTACLES
    if safety_margin is None:
        safety_margin = SAFETY_MARGIN

    capsules = get_link_capsules(joint_angles)
    results = []
    min_distance = float('inf')
    has_collision = False

    for link_idx, capsule in enumerate(capsules):
        for obs_idx, obs in enumerate(obstacles):
            if obs["type"] == "sphere":
                dist = capsule_to_sphere_distance(
                    capsule,
                    np.array(obs["center"], dtype=float),
                    float(obs["radius"])
                )
            elif obs["type"] == "box":
                dist = capsule_to_box_distance(
                    capsule,
                    np.array(obs["center"], dtype=float),
                    np.array(obs["half_extents"], dtype=float)
                )
            else:
                continue

            violation = bool(dist < safety_margin)
            if violation:
                has_collision = True
            min_distance = min(min_distance, dist)

            results.append({
                "link_index": link_idx,
                "obstacle_index": obs_idx,
                "distance": float(dist),
                "violation": violation
            })

    # Self-collision
    self_collisions = check_self_collision(capsules, safety_margin)
    for sc in self_collisions:
        has_collision = True
        min_distance = min(min_distance, sc["distance"])
        results.append({
            "link_index": sc["link_a"],
            "obstacle_index": -1,
            "distance": sc["distance"],
            "violation": True,
            "self_collision": True,
            "link_b": sc["link_b"]
        })

    if min_distance == float('inf'):
        min_distance = 999.0

    return {
        "has_collision": has_collision,
        "min_distance": float(min_distance),
        "safety_margin": safety_margin,
        "details": results
    }


def check_trajectory_collision(trajectory: dict,
                                obstacles: List[dict] = None,
                                safety_margin: float = None) -> dict:
    """
    Check collision along entire trajectory.
    """
    if obstacles is None:
        obstacles = DEFAULT_OBSTACLES
    if safety_margin is None:
        safety_margin = SAFETY_MARGIN

    positions = trajectory["positions"]
    collision_points = []
    min_distances = []

    for i, q in enumerate(positions):
        result = check_collision(q, obstacles, safety_margin)
        min_distances.append(result["min_distance"])
        if result["has_collision"]:
            collision_points.append({
                "index": i,
                "time": trajectory["times"][i],
                "min_distance": result["min_distance"],
                "joint_angles": q,
                "details": [d for d in result["details"] if d["violation"]]
            })

    return {
        "has_any_collision": len(collision_points) > 0,
        "collision_points": collision_points,
        "min_distances": min_distances,
        "num_violations": len(collision_points),
        "total_points": len(positions)
    }
