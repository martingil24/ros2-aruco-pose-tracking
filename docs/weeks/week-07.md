# Week 7: ROS parameters and robot ID filter

## Goal
Use ROS parameters instead of hard-coded values, and stop false marker detections (a non-existent ID 9 appeared under some lighting conditions).

## Work done
- **`config/params.yaml`:** all node parameters in one file, loaded by the launch file. Values can be changed without recompiling.
- **`robot_ids` parameter** in `robot_pos_node`: only the listed marker IDs are accepted as robots. It is read every frame, so it can be changed live with `ros2 param set`.

## Verification
| Test | Result |
|------|--------|
| `ros2 param get /robot_pos_node robot_ids` | `[0, 2, 3]`, read from the YAML file |
| Markers 1, 2 and 3 in view | Robots 2 and 3 published, no false ID 9 |
| `ros2 param set /robot_pos_node robot_ids "[2]"` | Only robot 2 published, without restarting |
