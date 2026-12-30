# Day 2 — Coordinate Frames and Homogeneous Transformations

## Objective
Understand how to convert points between coordinate frames and implement 2D rigid-body transformations using Python and NumPy.

## Files
- `coordinate_frames.py` — point rotation and local/world coordinate conversion.
- `homogeneous_transform.py` — homogeneous matrices, point transformation, and transform composition.

## Concepts

### 1. Rotation of a 2D point
A counter-clockwise rotation by angle `theta` is:
```text
[x_rot]   [ cos(theta)  -sin(theta) ] [x]
[y_rot] = [ sin(theta)   cos(theta) ] [y]
```

### 2. Local frame to world frame
For a robot pose `(x_robot, y_robot, theta)` and local point `(x_local, y_local)`:
```text
x_world = x_robot + x_local*cos(theta) - y_local*sin(theta)
y_world = y_robot + x_local*sin(theta) + y_local*cos(theta)
```

### 3. World frame to local frame
```text
dx = x_world - x_robot
dy = y_world - y_robot

x_local =  dx*cos(theta) + dy*sin(theta)
y_local = -dx*sin(theta) + dy*cos(theta)
```

### 4. Homogeneous transformation matrix
```text
T = [ cos(theta)  -sin(theta)  x ]
    [ sin(theta)   cos(theta)  y ]
    [     0            0       1 ]
```
Represent a 2D point as `[x, y, 1]^T`, then calculate `p_world = T @ p_local`.

### 5. Transform composition
If `T_A_B` maps coordinates from frame B into frame A, and `T_B_C` maps frame C into frame B:
```text
T_A_C = T_A_B @ T_B_C
```
Matrix multiplication is not commutative; order matters.

## Recorded example
Robot/base pose in the map frame:
- Translation: `(2, 3)`
- Yaw: `90 degrees`

LiDAR pose relative to the base:
- Translation: `(0.2, 0.1)`
- Yaw: `0 degrees`

Composed map-to-LiDAR transform:
- Translation: `(1.9, 3.2)`
- Yaw: `90 degrees`

A LiDAR-frame point `(2, 0)` transforms to map coordinates `(1.9, 5.2)`.

## Key takeaways
- Coordinates are meaningful only with a named reference frame.
- A rigid transform contains rotation and translation.
- Append homogeneous coordinate `1` to a 2D point before applying a 3x3 homogeneous matrix.
- Use NumPy's `@` operator for matrix multiplication.
- Compose transforms in the correct frame order.

## Further practice
- Implement transform inversion.
- Add tests comparing direct equations with matrix calculations.
- Extend the implementation to 3D 4x4 transformations.
