# Day 4–5: Go-to-Goal Controller and ROS 2 Closed-Loop Simulation

## Overview

Implemented a Go-to-Goal controller for a differential-drive mobile robot using Python and integrated it with ROS 2 Humble.

A separate ROS 2 robot simulator was developed to test the controller using closed-loop odometry feedback.

The robot starts at `(0, 0, 0)` and navigates towards a configurable goal using distance and heading errors. The controller calculates linear and angular velocity commands, while the simulator updates the robot's pose and publishes odometry.

**Main objective:** Understand feedback-based robot navigation and implement a complete closed-loop control system without relying on an existing navigation framework.

## Objectives

- Understand and implement Go-to-Goal feedback control.
- Implement differential-drive robot kinematics.
- Separate robot motion, controller logic and visualization.
- Reuse the same controller in Python simulation and ROS 2.
- Understand ROS 2 publishers, subscribers and timers.
- Convert quaternion orientation into yaw.
- Implement a differential-drive robot simulator.
- Validate closed-loop navigation using `/odom` and `/cmd_vel`.

## Project Structure

```text
day04_05_go_to_goal/
│
├── README.md
│
├── go_to_goal_controller/
│   ├── __init__.py
│   └── controller.py
│
├── python_simulation/
│   ├── go_to_goal.py
│   ├── robot.py
│   └── visualization.py
│
└── ros2_ws/
    └── src/
        └── go_to_goal/
            ├── go_to_goal/
            │   ├── __init__.py
            │   ├── go_to_goal_node.py
            │   └── robot_simulator_node.py
            │
            ├── resource/
            ├── package.xml
            ├── setup.cfg
            └── setup.py
```

---

# 1. Go-to-Goal Controller

The Go-to-Goal controller calculates two errors:

1. **Distance error:** How far the robot is from the target.
2. **Heading error:** How much the robot needs to rotate to face the target.

Let the robot's current pose be:

$$
\mathbf{q} =
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$

Let the goal position be:

$$
\mathbf{g} =
\begin{bmatrix}
x_g\\
y_g
\end{bmatrix}
$$

Here:

- `x, y`: Current robot position.
- `theta`: Current robot orientation in radians.
- `x_g, y_g`: Target coordinates.

## 1.1 Distance Error

The Euclidean distance between the robot and the goal is:

$$
e_d = \sqrt{(x_g-x)^2+(y_g-y)^2}
$$

This represents how far the robot is from its destination.

## 1.2 Desired Heading

The desired heading is the angle between the positive X-axis and the line joining the robot to the goal.

$$
\theta_d =
\operatorname{atan2}(y_g-y,\ x_g-x)
$$

The `atan2()` function determines the correct angle while considering the signs of both coordinate differences.

## 1.3 Heading Error

The heading error is the difference between the desired heading and the robot's current orientation.

$$
e_\theta = \theta_d-\theta
$$

To ensure the heading error remains within the interval `[-pi, pi]`, it is normalized using:

$$
e_\theta =
\operatorname{atan2}
\left(
\sin(e_\theta),\cos(e_\theta)
\right)
$$

This ensures the robot takes the shortest angular direction towards the target.

## 1.4 Velocity Controller

The controller calculates angular velocity using proportional control:

$$
\omega = K_\theta e_\theta
$$

Linear velocity is calculated as:

$$
v = K_d e_d \cos(e_\theta)
$$

Where:

- `K_theta`: Angular proportional gain.
- `K_d`: Linear proportional gain.
- `v`: Linear velocity command.
- `omega`: Angular velocity command.

The cosine term reduces forward velocity when the robot is not properly aligned with the goal.

### Velocity Saturation

To prevent excessive velocity commands, both velocities are constrained:

$$
v =
\min(v_{\max},\max(0,v))
$$

$$
\omega =
\min(\omega_{\max},
\max(-\omega_{\max},\omega))
$$

### Rotate-in-Place Behaviour

A rotate-in-place condition is implemented to improve the robot's initial alignment.

$$
v =
\begin{cases}
0, & |e_\theta| > \theta_{\text{threshold}}\\
K_d e_d\cos(e_\theta), & \text{otherwise}
\end{cases}
$$

When the heading error exceeds the threshold, the robot rotates without moving forward.

Once the heading error falls below the threshold, forward movement is enabled.

---

# 2. Differential-Drive Robot Kinematics

A differential-drive robot has two independently controlled wheels.

Let:

- `v_r`: Right wheel linear velocity.
- `v_l`: Left wheel linear velocity.
- `L`: Distance between the two wheels.

## 2.1 Forward Kinematics

The robot's linear velocity is:

$$
v = \frac{v_r+v_l}{2}
$$

Its angular velocity is:

$$
\omega = \frac{v_r-v_l}{L}
$$

These equations convert individual wheel velocities into the robot's linear and angular velocities.

## 2.2 Robot Motion Equations

The robot's pose is represented by:

$$
\mathbf{q} =
\begin{bmatrix}
x\\
y\\
\theta
\end{bmatrix}
$$

Its velocity in the world coordinate frame is:

$$
\dot{x}=v\cos(\theta)
$$

$$
\dot{y}=v\sin(\theta)
$$

$$
\dot{\theta}=\omega
$$

Combining the equations:

$$
\begin{bmatrix}
\dot{x}\\
\dot{y}\\
\dot{\theta}
\end{bmatrix}
=
\begin{bmatrix}
\cos(\theta)&0\\
\sin(\theta)&0\\
0&1
\end{bmatrix}
\begin{bmatrix}
v\\
\omega
\end{bmatrix}
$$

These equations describe how the robot moves based on its current orientation and commanded velocities.

## 2.3 Euler Integration

For a simulation timestep of `Delta t`, the next robot state is calculated using forward Euler integration.

$$
x_{k+1}=x_k+v_k\cos(\theta_k)\Delta t
$$

$$
y_{k+1}=y_k+v_k\sin(\theta_k)\Delta t
$$

$$
\theta_{k+1}=\theta_k+\omega_k\Delta t
$$

The orientation is normalized after each update:

$$
\theta_{k+1} =
\operatorname{atan2}
\left(
\sin(\theta_{k+1}),
\cos(\theta_{k+1})
\right)
$$

This keeps the angle within `[-pi, pi]`.

---

# 3. Python Simulation

The Go-to-Goal controller was first implemented and tested independently in Python.

The implementation was divided into separate modules:

| File | Responsibility |
|---|---|
| `robot.py` | Robot state and motion integration |
| `controller.py` | Shared Go-to-Goal control algorithm |
| `visualization.py` | Robot trajectory visualization |
| `go_to_goal.py` | Simulation execution and goal detection |

### Simulation Workflow

1. Initialize robot position and orientation.
2. Define the target position.
3. Calculate distance and heading errors.
4. Generate linear and angular velocity commands.
5. Update robot pose using differential-drive kinematics.
6. Store the robot trajectory.
7. Stop when the distance to the goal falls below the specified tolerance.

The simulation successfully navigated towards different target positions, including targets located behind the initial robot orientation.

---

# 4. ROS 2 Integration

The Python controller was integrated into ROS 2 Humble through a package named `go_to_goal`.

The same controller implementation is reused by both the Python simulation and ROS 2 node, avoiding duplication of the control algorithm.

## 4.1 Go-to-Goal ROS 2 Node

The ROS 2 controller node performs the following tasks:

- Subscribes to `/odom`.
- Extracts robot position and orientation.
- Converts quaternion orientation into yaw.
- Calls the shared Go-to-Goal controller.
- Publishes velocity commands to `/cmd_vel`.
- Checks whether the robot has reached its goal.

### ROS 2 Communication

| Topic | Message Type | Purpose |
|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | Robot pose and velocity feedback |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Linear and angular velocity commands |

The controller uses:

- `linear.x` for forward velocity.
- `angular.z` for rotational velocity.

## 4.2 Quaternion-to-Yaw Conversion

ROS 2 represents robot orientation using a quaternion:

$$
q=(q_x,q_y,q_z,q_w)
$$

However, our planar Go-to-Goal controller requires yaw in radians.

The quaternion-to-yaw conversion is:

$$
\theta =
\operatorname{atan2}
\left(
2(q_wq_z+q_xq_y),
1-2(q_y^2+q_z^2)
\right)
$$

This allows the controller to calculate heading error using the orientation received from odometry.

---

# 5. Differential-Drive Robot Simulator

A separate ROS 2 node named `robot_simulator_node.py` was implemented to simulate robot movement.

The simulator performs four main operations:

1. Subscribes to `/cmd_vel`.
2. Extracts `linear.x` and `angular.z`.
3. Updates the robot pose using differential-drive kinematics.
4. Publishes updated odometry on `/odom`.

### Yaw-to-Quaternion Conversion

For planar motion, assuming roll and pitch are zero:

$$
q_x=0
$$

$$
q_y=0
$$

$$
q_z=\sin\left(\frac{\theta}{2}\right)
$$

$$
q_w=\cos\left(\frac{\theta}{2}\right)
$$

The resulting quaternion is assigned to the orientation field of the `Odometry` message.

### Odometry Information

The simulator publishes:

- Robot position (`x`, `y`, `z`).
- Robot orientation as a quaternion.
- Linear velocity.
- Angular velocity.
- Frame information (`odom` and `base_link`).
- Message timestamp.

---

# 6. Closed-Loop Architecture

The complete system follows a feedback-control architecture.

```text
                  Go-to-Goal Controller
                           |
                           |
                    Subscribe /odom
                           |
                           v
                    Extract Robot Pose
                           |
                           v
                   Calculate Errors
                           |
                           v
                  Shared Controller
                           |
                           v
                    Publish /cmd_vel
                           |
                           v
              Differential-Drive Simulator
                           |
                           v
                   Update Robot State
                           |
                           v
                     Publish /odom
                           |
                           └──── Feedback
```

### Working Principle

1. The simulator publishes the current robot pose.
2. The controller receives the latest odometry.
3. Distance and heading errors are calculated.
4. The controller generates velocity commands.
5. The simulator receives the velocity commands.
6. Robot position and orientation are updated.
7. Updated odometry is published.
8. The process repeats until the goal is reached.

This is a closed-loop system because the controller continuously uses feedback from the simulated robot.

---

# 7. Experimental Configuration

| Parameter | Value |
|---|---:|
| Initial position | `(0, 0)` m |
| Initial orientation | `0` rad |
| Goal position | `(-3, 4)` m |
| Simulation timestep | `0.05` s |
| Simulation frequency | `20 Hz` |
| Controller frequency | `20 Hz` |
| Goal tolerance | `0.05` m |
| Maximum linear velocity | `0.5` m/s |
| Maximum angular velocity | `1.0` rad/s |

---

# 8. Experimental Results

The robot successfully navigated towards the target using closed-loop ROS 2 feedback.

### Final Results

| Metric | Observed Result |
|---|---:|
| Target position | `(-3.0000, 4.0000)` m |
| Final position | `(-2.9662, 3.9643)` m |
| Final distance error | `0.0492` m |
| Goal tolerance | `0.05` m |
| Final linear velocity | `0.0` m/s |
| Final angular velocity | `0.0` rad/s |

### Final Position Error

The distance between the final robot position and target position is:

$$
e_d =
\sqrt{
(x_g-x_f)^2+
(y_g-y_f)^2
}
$$

Substituting the observed values:

$$
e_d =
\sqrt{
(-3+2.9662)^2+
(4-3.9643)^2
}
$$

$$
e_d \approx 0.0492\text{ m}
$$

Since:

$$
e_d < 0.05\text{ m}
$$

The goal condition was satisfied.

### Observations

- The robot initially rotated towards the target.
- Forward motion started after sufficient heading alignment.
- The controller continuously corrected the robot's heading.
- The robot reached the target within the specified tolerance.
- Zero linear and angular velocity were verified after goal completion.
- The robot remained stationary after reaching the goal.

**Result: Successful closed-loop navigation.**

---

# 9. Running the Project

## Environment

- Ubuntu 22.04
- ROS 2 Humble
- Python 3.10
- Gazebo Sim available for future integration

## Step 1: Build the ROS 2 Package

Navigate to the workspace:

```bash
cd ros2_ws

source /opt/ros/humble/setup.bash

colcon build --packages-select go_to_goal

source install/setup.bash
```

## Step 2: Launch the Robot Simulator

Open Terminal 1:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 run go_to_goal robot_simulator_node
```

## Step 3: Launch the Go-to-Goal Controller

Open Terminal 2:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 run go_to_goal go_to_goal_node
```

## Step 4: Monitor Odometry

Open Terminal 3:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 topic echo /odom
```

## Step 5: Monitor Velocity Commands

```bash
ros2 topic echo /cmd_vel
```

## Step 6: Inspect ROS 2 Nodes

```bash
ros2 node list
```

## Step 7: Inspect Topic Connections

```bash
ros2 topic info /cmd_vel --verbose
```

---

# 10. Concepts Learned

### Mathematics and Robotics

- Differential-drive robot kinematics.
- Forward kinematics.
- Robot pose representation.
- Distance and heading error calculations.
- Proportional feedback control.
- Angular normalization.
- Euler numerical integration.
- Quaternion and yaw conversion.

### ROS 2

- Creating ROS 2 Python packages.
- Publishers and subscribers.
- ROS 2 timers and callbacks.
- `geometry_msgs/msg/Twist`.
- `nav_msgs/msg/Odometry`.
- Reusing external Python modules inside ROS 2 packages.
- Building packages using `colcon`.
- Inspecting ROS 2 topics and node connections.

### Control Systems

- Open-loop versus closed-loop control.
- Odometry feedback.
- Velocity command generation.
- Goal detection.
- Stopping behaviour.

---

# 11. Future Improvements

The following improvements are planned:

1. Add odometry timeout protection.
2. Continuously publish zero velocity after reaching the goal.
3. Make goal coordinates and controller gains configurable through ROS 2 parameters.
4. Compare Euler integration with exact differential-drive integration.
5. Visualize ROS 2 robot trajectories.
6. Integrate the controller with Gazebo.
7. Implement advanced motion-planning and control algorithms:
   - Pure Pursuit
   - Artificial Potential Fields
   - Dynamic Window Approach (DWA)
   - Model Predictive Path Integral Control (MPPI)
   - Multi-robot path planning

---

## Status

**Day 4–5: Completed**

Implemented and tested a complete Go-to-Goal controller with ROS 2 closed-loop feedback using a differential-drive robot simulator.

**Next milestone:** Improve controller safety and robustness, then progress towards advanced motion-planning algorithms.
