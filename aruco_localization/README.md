# aruco_localization

Estimates the Romi's pose **(x, y, θ)** in the world frame from ArUco marker sightings.
This is Stage 1 of a marker + wheel-odometry EKF localization project.

## What it does (current state)

1. Detects ArUco markers (DICT_4X4_50, 0.18 m) in `/model/romi/camera`.
2. Estimates each marker's pose relative to the camera (`rvec`, `tvec`).
3. Chains transforms to get the robot pose in the world, for each known marker:

   ```
   T_world_robot = T_world_marker @ inv(T_cam_marker) @ inv(T_robot_cam)
   ```

   - `T_world_marker`: from the marker lookup table (`poses.yaml`: position + normal)
   - `T_cam_marker`: from `cv2.Rodrigues(rvec)` and `tvec`
   - `T_robot_cam`: fixed camera mount (0.07 m forward, 0.045 m up, optical frame)

4. Logs `ROBOT POSE <id>: x, y, θ` (1 Hz) and publishes `/aruco/debug_image`.

Ground truth (`/ground_truth/poses`) and the SDF spawn pose are never used by the
localization code; they are for validation only.

**Result at spawn** (true pose 1.00, 1.00, 0°) from marker 9 at 1.44 m:
`x 0.99, y 0.98, θ 1.0°`.

## Environment

Developed and tested in the `robotics_with_romi` simulation container
(ROS 2 **Humble**, Gazebo **Fortress**, OpenCV 4.5 with the old ArUco API),
using the `aruco_field.sdf` world. It has **not** been tested on Jazzy / Harmonic yet.

`sim_config/` holds the simulation-side changes this node needs:

- `aruco_bridge.yaml`: `ros_gz_bridge` config (cmd_vel, odometry, camera, camera_info, imu, ground truth)
- `romi_control.launch.py.patch`: makes the bridge node load that config file

## Run

```bash
# sim
cd /ros2_ws/robotics_with_romi/romi_gazebo && ros2 launch romi_control.launch.py
# node
colcon build --symlink-install --packages-select aruco_localization
source install/setup.bash
ros2 run aruco_localization marker_detector
# debug view
ros2 run rqt_image_view rqt_image_view   # /aruco/debug_image
```

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/model/romi/camera` | sensor_msgs/Image | sub |
| `/model/romi/camera_info` | sensor_msgs/CameraInfo | sub |
| `/aruco/debug_image` | sensor_msgs/Image | pub |

## Next steps

- Combine several visible markers (weighted average), publish the pose as a ROS message
- Make the `poses.yaml` path a ROS parameter (currently hard-coded)
- Wheel odometry, then EKF fusion, then validation against ground truth
