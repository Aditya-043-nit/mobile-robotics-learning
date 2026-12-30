# Day 1 — Robot Motion and Differential-Drive Kinematics

## Objective
Build a Python foundation for mobile-robot motion: integrate planar pose, understand differential-drive kinematics, and simulate a robot trajectory.

## Files
- `robot_motion.py` — numerical integration of robot pose.
- `differential_drive.py` — forward and inverse differential-drive kinematics.
- `robot_simulator.py` — combines wheel kinematics, speed limiting, and pose integration.

## Concepts

### Planar pose integration
The robot pose is `(x, y, theta)`, where position is in metres and heading is in radians.

For linear velocity `v`, angular velocity `omega`, and time step `dt`:
```text
x_next     = x + v*cos(theta)*dt
y_next     = y + v*sin(theta)*dt
theta_next = theta + omega*dt
```
Python's `math.sin()` and `math.cos()` expect radians.

### Differential-drive forward kinematics
For left and right wheel linear velocities `v_left`, `v_right`, and wheel separation `L`:
```text
v     = (v_right + v_left) / 2
omega = (v_right - v_left) / L
```

### Differential-drive inverse kinematics
```text
v_left  = v - omega*L/2
v_right = v + omega*L/2
```

### Wheel-speed limiting
To preserve the ratio between wheel speeds and therefore preserve curvature, scale both wheel velocities together:
```text
scale = min(1, max_speed / max(abs(v_left), abs(v_right)))
v_left  *= scale
v_right *= scale
```
The absolute values ensure reverse wheel motion is limited correctly.

## Recorded exercises

### Forward-kinematics example
- Left wheel: `0.05 m/s`
- Right wheel: `0.10 m/s`
- Wheel separation: `0.30 m`

Expected:
- Linear velocity: `0.075 m/s`
- Angular velocity: approximately `0.166667 rad/s`

### Trajectory simulation
Parameters:
- Initial pose: `(0, 0, 0)`
- Left wheel velocity: `0.1 m/s`
- Right wheel velocity: `0.2 m/s`
- Wheel separation: `0.3 m`
- Time step: `0.05 s`
- Steps: `200`
- Maximum wheel speed: `0.5 m/s`

Recorded output:
```text
Final robot pose:
x = -0.0783 m
y = 0.8924 m
theta = 3.3333 rad
Trajectory points: 201
```

## Key takeaways
- Equal wheel speeds produce straight-line motion.
- Unequal wheel speeds produce translation and rotation.
- Opposite wheel speeds produce in-place rotation.
- Reducing the time step improves temporal resolution, but does not eliminate model or numerical-integration error.
- Scaling both wheel speeds by the same positive factor preserves their ratio and instantaneous turning radius.

## Further practice
- Compare Euler integration with an exact constant-curvature update.
- Plot the robot heading along its trajectory.
- Add time-varying wheel commands.
- Validate the model in ROS 2 and Gazebo.
