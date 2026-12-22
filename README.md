# hybrid-robot-ros

A ROS 1 (Noetic) catkin package for a differential-drive mobile robot. It contains:

- a robot model in URDF/xacro, with a 2D LiDAR and an IMU;
- launch files for Gazebo, RViz and keyboard teleoperation;
- a waypoint-following controller that uses the polar-coordinate law (Siegwart et al.) and
  runs on odometry.

This is phase 1 of the project: the robot stack and a first controller. The control law was
also checked outside ROS, and that check found a design issue (see below).

## Contents

| Path | What it is |
|---|---|
| [`urdf/robot.xacro`](urdf/robot.xacro) | Robot model: chassis, two driven wheels, caster, LiDAR, IMU, Gazebo plugins |
| [`launch/gazebo.launch`](launch/gazebo.launch) | Starts Gazebo (empty world), spawns the robot, starts the state publishers |
| [`launch/display.launch`](launch/display.launch) | Shows the model in RViz ([`rviz/robot.rviz`](rviz/robot.rviz): model, TF, scan, odometry) |
| [`launch/teleop.launch`](launch/teleop.launch) | Keyboard driving (`teleop_twist_keyboard`) |
| [`launch/waypoint_nav.launch`](launch/waypoint_nav.launch) | Waypoint controller, with its gains as ROS parameters |
| [`scripts/lyapunov_controller.py`](scripts/lyapunov_controller.py) | The controller node: `/odom` → `/cmd_vel`, 20 Hz |
| [`tools/kinematic_check.py`](tools/kinematic_check.py), [`tests/`](tests/) | Checks the control law without ROS |

## Robot model

| Part | Specification |
|---|---|
| Chassis | 0.40 × 0.30 × 0.10 m, 2.0 kg |
| Drive | 2 wheels, radius 0.05 m, track 0.34 m; Gazebo `diff_drive` plugin at 50 Hz, publishes `/odom` and the `odom → base_footprint` TF |
| Support | Rear caster (sphere, low friction) |
| LiDAR | `/scan`: 360 samples over 360°, range 0.15–8 m, 10 Hz, Gaussian noise σ = 0.01 m |
| IMU | `/imu`: 50 Hz, Gaussian noise 0.01 |

The inertia of every link is computed from its shape and mass by xacro macros (box, cylinder,
sphere), so the Gazebo dynamics match the geometry.

## Waypoint controller

The node drives through a fixed square of waypoints: (1, 0), (1, 1), (0, 1), (0, 0) m. It
moves on to the next waypoint once it is within `goal_tol` = 5 cm of the current one.

For each waypoint it computes three quantities from odometry:

- ρ: the distance to the goal;
- α: the angle between the robot's heading and the line to the goal;
- β = −θ − α, where θ is the robot's heading.

The commands are then:

```
v = k_rho · ρ                     clipped to ±0.3 m/s
ω = k_alpha · α + k_beta · β      clipped to ±1.0 rad/s
```

The gains are k_rho = 0.4, k_alpha = 1.2, k_beta = −0.3. This law comes from Siegwart, Nourbakhsh
and Scaramuzza, *Introduction to Autonomous Mobile Robots*, §3.6. For the linearised closed loop
it is locally exponentially stable if k_rho > 0, k_beta < 0 and k_alpha − k_rho > 0. The shipped
gains meet all three conditions, and also the stricter condition that stops the robot from
reversing its direction of travel (margin +0.45).

### Offline check of the control law

ROS is not needed for this check. [`tools/kinematic_check.py`](tools/kinematic_check.py)
imports the node file itself, with stub ROS modules, and drives an ideal unicycle with the
node's own `compute_control()`. It uses the same 20 Hz loop and the same waypoint-switching
rule as the node.

```bash
python tools/kinematic_check.py      # prints the stability margins, writes docs/kinematic_check.png
python -m pytest                     # 6 tests: gains, angle wrapping, limits, route, random starts
```

![Controller path on an ideal unicycle, with and without the heading term](docs/kinematic_check.png)

| Gains | Reaches all 4 waypoints | Time | Path length | Furthest outside the square |
|---|---|---:|---:|---:|
| As shipped (k_beta = −0.3) | yes; also from 50 random start poses (tested) | 35.9 s | 5.04 m | 0.55 m |
| Without the heading term (k_beta = 0) | yes | 31.9 s | 4.30 m | 0.27 m |

**Finding.** The β term turns the robot toward a final heading of 0 rad. That suits a single
goal pose, but here it acts at *every* waypoint. On the square route it causes a loop above WP1
and WP2, which makes the path 17 % longer and 4 s slower. For pure waypoint following the fix is
one of two:

- set k_beta = 0;
- or set the goal heading at each waypoint to the direction of the next one.

The launch file and the node are unchanged until this is tested in Gazebo.

**What this check does and does not cover.** It verifies the control law, its gains and the node's
switching logic. It does not model wheel dynamics, friction, slip or odometry drift, which only
Gazebo or the real robot can show.

## Running it (ROS Noetic, Ubuntu 20.04)

```bash
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws/src
git clone https://github.com/FerasTamer/hybrid-robot-ros.git
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -y
catkin_make && source devel/setup.bash

roslaunch hybrid_robot gazebo.launch          # terminal 1: simulation
roslaunch hybrid_robot display.launch         # terminal 2 (optional): RViz
roslaunch hybrid_robot waypoint_nav.launch    # terminal 3: drive the square autonomously
# or, instead of terminal 3:
roslaunch hybrid_robot teleop.launch          # drive by keyboard
```

The gains and limits are the `<param>` lines in `launch/waypoint_nav.launch`; edit them there
(for example `k_beta` to `0.0`) and relaunch.

## Limitations

- **Waypoints are hard-coded** in the node; they are not read from a parameter or a topic.
- **Odometry only.** The controller trusts `/odom`, so wheel slip accumulates as position error.
  The IMU is simulated but not yet fused (for example with `robot_localization`).
- **The LiDAR is not used yet.** There is no obstacle avoidance, and no mapping.
- **Duplicate joint states.** `gazebo.launch` starts `joint_state_publisher`, and the
  diff-drive plugin also publishes the wheel joint states (`publishWheelJointState`). Two
  sources for the same joints can make the wheels flicker in RViz. The fix is to drop
  `joint_state_publisher` from the Gazebo launch file.

## Next steps

1. Fix the heading term: k_beta = 0, or a goal heading that points at the next waypoint. Then
   compare the two in Gazebo against the offline check.
2. Load the waypoints from a YAML parameter.
3. Fuse the IMU with wheel odometry (EKF).
4. Use `/scan` for obstacle avoidance, and then SLAM with `gmapping` and `move_base`.

Related: an EKF on a differential-drive robot in PyBullet is in
[mobile-robot-ekf-localization](https://github.com/FerasTamer/mobile-robot-ekf-localization).

## License

MIT, see [LICENSE](LICENSE).
