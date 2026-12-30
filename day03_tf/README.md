# Day 3 — ROS 2 TF2 and Static Transformations

## Objective
Publish and inspect coordinate-frame relationships between a map, mobile robot base, and LiDAR sensor using ROS 2 TF2. Verify composed transforms numerically and understand sensor mounting orientation.

## Environment
- Ubuntu 22.04.5 LTS
- ROS 2 Humble
- Python 3.10
- RViz2

## TF frame tree
```text
map
└── base_link
    └── laser
```
- `map`: fixed reference frame for this exercise.
- `base_link`: robot body frame.
- `laser`: LiDAR sensor frame.

## 1. Publish map-to-base_link
Robot base pose:
- X: `2.0 m`
- Y: `3.0 m`
- Z: `0.0 m`
- Yaw: `1.5708 rad` (approximately 90 degrees)

```bash
source /opt/ros/humble/setup.bash

ros2 run tf2_ros static_transform_publisher \
  --x 2 --y 3 --z 0 \
  --yaw 1.5708 \
  --frame-id map \
  --child-frame-id base_link
```

## 2. Publish base_link-to-laser
LiDAR mounting:
- X: `0.2 m`
- Y: `0.1 m`
- Z: `0.3 m`
- Initial mounting yaw: `0 rad`

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0.2 --y 0.1 --z 0.3 \
  --yaw 0 \
  --frame-id base_link \
  --child-frame-id laser
```

## 3. Inspect the composed transform
Run while both publisher processes are active:
```bash
source /opt/ros/humble/setup.bash
ros2 run tf2_ros tf2_echo map laser
```

Expected initial result:
- Translation: approximately `(1.9, 3.2, 0.3) m`
- Yaw: approximately `90 degrees`

The LiDAR offset is rotated by the base's orientation before being added to the base position.

## 4. Verify in RViz2
- Set the Fixed Frame to `map`.
- Add the TF display.
- Confirm `map`, `base_link`, and `laser` are visible.
- Check that TF status is OK.

Generate a TF tree with:
```bash
ros2 run tf2_tools view_frames
```

## 5. Rotate the LiDAR mounting
The mounting yaw was changed from `0` to `1.5708 rad` (90 degrees), while keeping the same translation.

Expected composed result:
- Translation remains approximately `(1.9, 3.2, 0.3) m`.
- Combined yaw becomes approximately `180 degrees`. TF2 may display `-180 degrees`; these are equivalent orientations.

Changing only mounting yaw does not change the sensor's mounting translation.

## 6. Transform a LiDAR measurement into map
With the rotated mounting, the composed yaw is 180 degrees. A LiDAR-frame point `(2, 0, 0)` transforms to:
```text
(-0.1, 3.2, 0.3)
```
For a 4x4 homogeneous matrix, represent the point as `[2, 0, 0, 1]^T`. The final `1` is the homogeneous coordinate, not a spatial coordinate.

## Troubleshooting
`tf2_echo` may initially report that a frame does not exist while publishers are starting. If it subsequently prints the transform, the frames became available. If the warning persists, check that both publisher processes are running and that frame names match exactly.

## Key takeaways
- TF2 represents relationships between named coordinate frames.
- A sensor is connected to the robot through its mounting transform.
- Transform composition accounts for rotation and translation.
- Quaternion and RPY values can represent the same orientation.
- `180 degrees` and `-180 degrees` are equivalent.

## Next
- Implement a dynamic TF2 broadcaster in Python.
- Publish a moving `base_link` transform.
- Keep the LiDAR mounting transform static.
- Inspect changing transforms using `tf2_echo` and RViz2.

## Evidence
Save RViz2 screenshots and TF tree output in the `screenshots/` folder as evidence is collected.
