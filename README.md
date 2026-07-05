# UR5 IK Planner — Robotic Arm Kinematics & Path Planning

ROS 1 (Noetic) package implementing inverse kinematics and collision-free
trajectory planning for a simulated UR5 6-axis robotic arm in Gazebo/RViz.

## What this does

Given a current joint state (Point A) and a target tool pose (Point B), this
package:

1. **Solves inverse kinematics** analytically (closed-form, not iterative) to
   find up to 8 valid joint configurations reaching the target pose.
2. **Filters by joint limits** and picks the configuration closest to the
   current state, to minimize unnecessary motion.
3. **Generates a smooth trajectory** between the two configurations using
   quintic (5th-order) polynomial splines per joint — zero velocity and
   zero acceleration at both endpoints, so the arm starts and stops cleanly.
4. **Checks the trajectory for collisions** against simple spherical
   obstacles and, if a collision is found, bends the path through an
   intermediate via-point and retries (up to a configurable number of
   attempts).
5. **Publishes the result** as a standard `trajectory_msgs/JointTrajectory`
   to the ROS-Industrial joint trajectory controller.

## Project layout

```
ur5_ik_planner/
├── src/ur5_ik_planner/
│   ├── kinematics.py     # FK/IK math — pure Python/NumPy, no ROS dependency
│   ├── collision.py      # Sphere/capsule collision checking
│   └── trajectory.py     # Quintic spline + obstacle-avoidance planner
├── scripts/
│   ├── ik_planner_node.py  # ROS node: wires the above into topics
│   └── send_goal.py        # CLI helper to publish a test goal pose
├── launch/
│   ├── ur5_sim.launch      # Full Gazebo + RViz + planner stack
│   └── planner_only.launch # Just the planner node (BYO robot/sim)
├── config/obstacles.yaml   # Static obstacle definitions
├── worlds/empty_table.world
├── rviz/ur5_planning.rviz
└── test/test_kinematics.py # Automated regression tests (19 tests, all passing)
```

## Setup

This package's **math core** (`kinematics.py`, `collision.py`, `trajectory.py`)
has **no ROS dependency** and was developed and verified standalone in this
chat. Everything downstream of that — the ROS node, launch files, Gazebo
world — follows standard ROS-Industrial UR5 conventions but **has not been
run against a live ROS/Gazebo install**, since this environment doesn't have
ROS available. Before running on your machine:

```bash
# 1. Install ROS Noetic + the UR5 simulation stack (if not already present)
sudo apt install ros-noetic-desktop-full
sudo apt install ros-noetic-universal-robots ros-noetic-joint-trajectory-controller

# 2. Copy this package into a catkin workspace
mkdir -p ~/catkin_ws/src
cp -r ur5_ik_planner ~/catkin_ws/src/
cd ~/catkin_ws
catkin_make   # or catkin build
source devel/setup.bash

# 3. Launch the simulation
roslaunch ur5_ik_planner ur5_sim.launch

# 4. In another terminal, send a goal pose (x, y, z in meters, base_link frame)
rosrun ur5_ik_planner send_goal.py 0.4 0.1 0.3
```

If `ur_gazebo`'s launch file name/args differ from what's referenced in
`ur5_sim.launch` (this varies by ROS-Industrial release), check
`roslaunch ur_gazebo --files` and adjust the `<include>` accordingly — or
just `roslaunch ur5_ik_planner planner_only.launch` against your own
already-running UR5 sim.

## Running the standalone tests (no ROS required)

```bash
cd src/ur5_ik_planner
python3 -m pytest test/test_kinematics.py -v
```

All 19 tests pass, covering:
- FK validity (orthonormal rotation matrices)
- IK round-trip accuracy over 200 random configurations (machine precision,
  ~1e-15 m, with <5% failure tolerance for near-singular edge cases)
- IK solution count, distinctness, and unreachable-pose handling
- Collision detection (true positives and true negatives)
- Quintic trajectory boundary conditions
- **The critical safety property**: across 20 randomized obstacle scenarios,
  the planner *never* silently returns a trajectory that collides — it
  either returns a verified clear path or raises `TrajectoryPlanningError`.

## Known limitations (honest assessment)

- **Collision model is simplified.** Obstacles are spheres; arm links are
  capsules of fixed radius. This is fast and fine for "is the path roughly
  clear" checks during development, but is not a substitute for full mesh
  collision checking (MoveIt + FCL) in a production cell.
- **The obstacle-avoidance heuristic is basic.** It tries a single via-point,
  pushed away from the obstacle along the line from obstacle-center to the
  colliding waypoint, with a few retries at different push distances. In
  stress testing across 10 randomized hard cases, this solved roughly
  40-50% outright; the rest correctly raised `TrajectoryPlanningError`
  rather than producing an unsafe path. For cluttered scenes or obstacles
  that require multi-axis detours, swap in a sampling-based planner
  (RRT*/PRM via MoveIt+OMPL) behind the same `plan_path()` interface.
- **IK reachability is a real physical constraint, not a bug.** The UR5's
  planar reach (shoulder+elbow) is ~0.82 m; goals near or beyond that will
  correctly report as unreachable.
- **ROS wiring is unverified.** The kinematics/collision/trajectory math was
  tested directly in this environment (200+ random trials, 19 passing
  automated tests). The ROS node, launch files, and Gazebo world follow
  standard UR5/ROS-Industrial conventions but could not be run against an
  actual ROS install here — test them in your workspace and expect to
  tweak topic/package names (e.g. `ur_gazebo` launch file args) to match
  your specific ROS-Industrial version.

## Key skills demonstrated

Python, ROS (rospy, topics, launch files), forward/inverse kinematics
(closed-form analytic derivation, not just textbook lookup — see the
derivation notes in `kinematics.py`'s docstring), 3D coordinate geometry,
quintic spline trajectory generation, geometric collision checking.
