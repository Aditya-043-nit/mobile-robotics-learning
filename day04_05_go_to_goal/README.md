# Day 4–5: Go-to-Goal Controller and ROS 2 Closed-Loop Simulation

## Overview

Implemented a differential-drive robot Go-to-Goal controller in Python and integrated it with ROS 2 Humble. Built a separate ROS 2 robot simulator to test the controller using closed-loop odometry feedback.

The robot starts at `(0, 0, 0)` and navigates towards a configurable goal using distance and heading errors.

## Objectives

- Understand and implement feedback-based Go-to-Goal control.
- Separate robot kinematics, controller logic and visualization.
- Reuse the same controller in Python and ROS 2.
- Understand ROS 2 publishers, subscribers and timers.
- Convert quaternion orientation into yaw.
- Implement a differential-drive simulator.
- Validate closed-loop navigation using `/odom` and `/cmd_vel`.

## Project Structure

```text
day04_05_go_to_goal/
├── README.md
├── go_to_goal_controller/
│   ├── __init__.py
│   └── controller.py
├── python_simulation/
│   ├── go_to_goal.py
│   ├── robot.py
│   └── visualization.py
└── ros2_ws/
    └── src/
        └── go_to_goal/
            ├── go_to_goal/
            │   ├── __init__.py
            │   ├── go_to_goal_node.py
            │   └── robot_simulator_node.py
            ├── resource/
            ├── package.xml
            ├── setup.cfg
            └── setup.py
```

## 1. Go-to-Goal Controller

The controller calculates the distance and heading errors between the robot and the target.

### Distance error

\[
e_d=\sqrt{(x_g-x)^2+(y_g-y)^2}
\]

### Desired heading

\[
\theta_d=\operatorname{atan2}(y_g-y,x_g-x)
\]

### Heading error

\[
e_\theta=\theta_d-\theta
\]

The heading error is normalized:

\[
e_\theta=\operatorname{atan2}(\sin(e_\theta),\cos(e_\theta))
\]

### Control equations

\[
\omega=K_\theta e_\theta
\]

\[
v=K_d e_d\cos(e_\theta)
\]

The controller also uses velocity saturation and a rotate-in-place threshold. When the heading error exceeds the threshold, forward velocity is set to zero.

## 2. Python Simulation

Implemented the controller using separate modules:

- `robot.py`: Robot state and motion integration.
- `controller.py`: Shared Go-to-Goal control algorithm.
- `visualization.py`: Trajectory plotting.
- `go_to_goal.py`: Simulation execution and goal detection.

The robot uses differential-drive kinematics:

\[
\dot{x}=v\cos(\theta)
\]

\[
\dot{y}=v\sin(\theta)
\]

\[
\dot{\theta}=\omega
\]

Euler integration is used to update the robot state.

## 3. ROS 2 Integration

Developed a ROS 2 Python package named `go_to_goal`.

### Go-to-Goal ROS 2 node

The controller node:

- Subscribes to `/odom`.
- Extracts robot position and orientation.
- Converts quaternion orientation into yaw.
- Calls the shared Python controller.
- Publishes velocity commands to `/cmd_vel`.
- Detects when the robot reaches its goal.

### Quaternion-to-yaw conversion

ROS 2 odometry provides orientation as a quaternion:

\[
q=(x_q,y_q,z_q,w_q)
\]

For planar motion, yaw is calculated as:

\[
\theta=\operatorname{atan2}
\left(
2(w_qz_q+x_qy_q),
1-2(y_q^2+z_q^2)
\right)
\]

### ROS 2 communication

| Topic | Message type | Purpose |
|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | Robot pose and velocity feedback |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Linear and angular velocity commands |

## 4. Differential-Drive Robot Simulator

Implemented `robot_simulator_node.py` to simulate robot movement.

The simulator:

1. Subscribes to `/cmd_vel`.
2. Extracts `linear.x` and `angular.z`.
3. Updates robot position and orientation using differential-drive kinematics.
4. Converts yaw into a quaternion.
5. Publishes updated odometry on `/odom`.

### Yaw-to-quaternion conversion

\[
q_z=\sin(\theta/2)
\]

\[
q_w=\cos(\theta/2)
\]

The remaining quaternion components are zero for planar yaw-only motion.

## 5. Closed-Loop Architecture

```text
             Go-to-Goal Controller
                      |
                      |
               Subscribe /odom
                      |
                      v
               Calculate Errors
                      |
                      v
              Shared Controller
                      |
                      |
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
                      └──────── Feedback
```

## 6. Experimental Configuration

| Parameter | Value |
|---|---:|
| Initial position | (0, 0) m |
| Initial orientation | 0 rad |
| Goal position | (-3, 4) m |
| Simulation timestep | 0.05 s |
| Controller frequency | 20 Hz |
| Goal tolerance | 0.05 m |
| Maximum linear velocity | 0.5 m/s |
| Maximum angular velocity | 1.0 rad/s |

## 7. Experimental Results

The robot successfully navigated towards the target using closed-loop ROS 2 feedback.

| Metric | Observed result |
|---|---:|
| Target position | (-3.0000, 4.0000) m |
| Final position | (-2.9662, 3.9643) m |
| Final distance error | Approximately 0.0492 m |
| Goal tolerance | 0.05 m |
| Final linear velocity | 0.0 m/s |
| Final angular velocity | 0.0 rad/s |

**Result:** The robot reached the goal within the specified tolerance and stopped successfully.

## 8. Running the Project

### Environment

- Ubuntu 22.04
- ROS 2 Humble
- Python 3.10
- Gazebo Sim environment available for future integration

### Build the ROS 2 package

```bash
cd ros2_ws

source /opt/ros/humble/setup.bash

colcon build --packages-select go_to_goal

source install/setup.bash
```

### Launch the robot simulator

Terminal 1:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 run go_to_goal robot_simulator_node
```

### Launch the Go-to-Goal controller

Terminal 2:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 run go_to_goal go_to_goal_node
```

### Monitor odometry

Terminal 3:

```bash
ros2 topic echo /odom
```

### Monitor velocity commands

```bash
ros2 topic echo /cmd_vel
```

### Inspect ROS 2 nodes

```bash
ros2 node list
```

### Inspect topic connections

```bash
ros2 topic info /cmd_vel --verbose
```

## 9. Concepts Learned

- Feedback control and closed-loop navigation.
- Distance and heading error calculations.
- Differential-drive robot kinematics.
- Euler numerical integration.
- Quaternion and Euler-angle conversion.
- ROS 2 publishers and subscribers.
- ROS 2 timers and callbacks.
- Odometry and velocity message structures.
- Reusing Python modules across simulation and ROS 2 packages.
- Testing and validating robot navigation.

## 10. Future Improvements

- Add odometry timeout protection.
- Add configurable controller parameters and goal coordinates.
- Improve shutdown and zero-velocity publishing behaviour.
- Visualize ROS 2 trajectories.
- Compare Euler integration with exact differential-drive integration.
- Integrate the controller with Gazebo.
- Implement Pure Pursuit, DWA and MPPI controllers.

---

**Status:** Day 4 and Day 5 completed.

**Next milestone:** Improve controller safety and robustness before moving towards advanced motion-planning algorithms.
