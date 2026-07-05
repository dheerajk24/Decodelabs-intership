#!/usr/bin/env python3
"""
collision.py
============
Lightweight collision checking for the UR5 arm against simple environment
obstacles, used by the trajectory planner to reject candidate paths that
would cause the arm to hit something.

Approach
--------
This is intentionally a *simplified* geometric model, appropriate for a
fast planning-time check (not a substitute for the physics-engine
collision detection that Gazebo performs at simulation time):

  - Each arm LINK (the segment between two consecutive joint origins, as
    returned by kinematics.forward_kinematics) is approximated as a
    capsule of fixed radius LINK_RADIUS.
  - Each OBSTACLE in the environment is approximated as a sphere
    (center + radius). This is a common simplification for "is the path
    clear" checks; box/mesh obstacles can be conservatively bounded by
    an enclosing sphere.
  - A link collides with an obstacle if the minimum distance between the
    link's capsule centerline (a line segment) and the obstacle's center
    is less than (LINK_RADIUS + obstacle.radius).

For real Gazebo/MoveIt deployments, swap this module for MoveIt's
planning scene + FCL collision checking, which handles full mesh
geometry. This module exists so the trajectory planner has a fast, pure
Python check that doesn't require a running ROS/MoveIt stack to test
and develop against.
"""

import numpy as np
from dataclasses import dataclass, field
from typing import List

LINK_RADIUS = 0.06  # meters; conservative capsule radius around each UR5 link


@dataclass
class Obstacle:
    """A spherical obstacle in the robot's base frame."""
    center: np.ndarray  # shape (3,)
    radius: float
    name: str = "obstacle"

    def __post_init__(self):
        self.center = np.asarray(self.center, dtype=float)


@dataclass
class Environment:
    """Collection of obstacles plus a ground-plane height to avoid floor collisions."""
    obstacles: List[Obstacle] = field(default_factory=list)
    ground_z: float = 0.0  # the arm's mount height is assumed to be at z=0

    def add(self, center, radius, name="obstacle"):
        self.obstacles.append(Obstacle(center=center, radius=radius, name=name))


def _point_segment_distance(p, a, b):
    """Minimum distance from point p to the line segment a-b."""
    ab = b - a
    ab_len_sq = np.dot(ab, ab)
    if ab_len_sq < 1e-12:
        return np.linalg.norm(p - a)
    t = np.clip(np.dot(p - a, ab) / ab_len_sq, 0.0, 1.0)
    closest = a + t * ab
    return np.linalg.norm(p - closest)


def check_joint_positions(joint_origins, env: Environment, link_radius=LINK_RADIUS,
                           base_origin=np.array([0.0, 0.0, 0.0])):
    """
    Check a single arm configuration (given as the list of joint-origin
    points from forward_kinematics) against the environment.

    Parameters
    ----------
    joint_origins : list of np.ndarray(3,)
        Joint frame origins in the base frame, as returned by
        kinematics.forward_kinematics (one entry per joint, base->tool).
    env : Environment
        Obstacles to check against.
    link_radius : float
        Capsule radius used for every link segment.
    base_origin : np.ndarray(3,)
        Position of the robot's base/mount point, prepended as the start
        of the first link.

    Returns
    -------
    collision : bool
        True if any link intersects any obstacle, or if any link point
        dips below the ground plane.
    details : list of str
        Human-readable description of each collision found (empty if none).
    """
    points = [np.asarray(base_origin, dtype=float)] + [np.asarray(p) for p in joint_origins]
    details = []

    # ground plane check
    for i, p in enumerate(points):
        if p[2] < env.ground_z - 1e-6:
            details.append(f"link point {i} at z={p[2]:.3f} is below ground plane (z={env.ground_z})")

    # link-vs-obstacle checks
    for i in range(len(points) - 1):
        a, b = points[i], points[i + 1]
        for obs in env.obstacles:
            d = _point_segment_distance(obs.center, a, b)
            if d < (link_radius + obs.radius):
                details.append(
                    f"link {i}->{i+1} collides with '{obs.name}' "
                    f"(clearance {d - link_radius - obs.radius:.3f} m)"
                )

    return (len(details) > 0), details


def check_trajectory(joint_traj, env: Environment, fk_func, link_radius=LINK_RADIUS):
    """
    Check an entire trajectory (sequence of joint configurations) for
    collisions, stopping at the first colliding waypoint found.

    Parameters
    ----------
    joint_traj : iterable of array-like(6,)
        Sequence of joint configurations to check, e.g. spline waypoints.
    env : Environment
        Obstacles to check against.
    fk_func : callable
        Forward kinematics function, e.g. kinematics.forward_kinematics,
        returning (T, joint_origins).
    link_radius : float
        Capsule radius used for every link segment.

    Returns
    -------
    is_clear : bool
        True if no waypoint in the trajectory collides.
    first_collision_index : int or None
        Index into joint_traj of the first colliding waypoint, or None.
    details : list of str
        Collision details at that waypoint (empty if clear).
    """
    for idx, q in enumerate(joint_traj):
        _, joint_origins = fk_func(q)
        collided, details = check_joint_positions(joint_origins, env, link_radius)
        if collided:
            return False, idx, details
    return True, None, []
