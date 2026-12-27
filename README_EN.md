# CyberDog 2 High-Level Control & Vision Package (`python_pkg`)

[中文](./README.md) | English

A **ROS 2 (`rclpy`)** + **LCM** Python package for high-level perception and motion control of CyberDog 2 in a competition task. It subscribes to RGB camera images and depth point clouds for QR code decoding, dual-boundary line following, horizontal stop-line distance estimation, and obstacle proximity detection, and sends gait/velocity commands to the robot motion control interface (MR813) over LCM UDP multicast.

> Note: This repository only contains the upper-level Python source package from the preliminary round submission. It does not include simulation worlds, URDF models, launch files, or real-robot deployment scripts.

## Tech Stack

- **ROS 2 (`rclpy`, `ament_python`)**: Runs perception nodes inside a `MultiThreadedExecutor` (exact ROS 2 distro is not pinned in `package.xml`).
- **LCM (`lcm` / `lcm-python`)**: UDP multicast communication via `udpm://239.255.76.67`.
- **OpenCV (`cv2`) + `cv_bridge` + `numpy`**: Image preprocessing, HSV color segmentation, Otsu thresholding, 8-neighbor dual-boundary tracing, Canny edge detection, and `HoughLinesP`.
- **`pyzbar`**: QR code decoding.
- **`sensor_msgs` / `sensor_msgs_py.point_cloud2`**: Reading `PointCloud2` depth frames.
- **`toml`**: Loading preset gait/step parameters.

*(No deep learning/YOLO, SLAM, or Nav2 is used in this repository; all vision pipelines are classical OpenCV + `pyzbar`.)*

## Repository Structure

```text
.
├── Lcm_Struct/                         # Auto-generated LCM message definitions
│   ├── localization_lcmt.py            # Pose and orientation (xyz, rpy, etc.)
│   ├── robot_control_cmd_lcmt.py       # Motion control command
│   └── robot_control_response_lcmt.py  # Execution status feedback
├── python_pkg/
│   ├── main.py                         # Entry point: node orchestration, Robot_Ctrl, task sequence
│   ├── yellow_line_follower.py         # DualBoundaryFollower: boundary tracing & Hough line ranging
│   ├── camera_qr_scanner.py            # QRCodeScanner: multi-pass preprocessing + pyzbar
│   ├── RealCam.py                      # DepthCameraSubscriber: closest obstacle distance with smoothing
│   ├── camera_greenarrow_scanner.py    # GreenArrowScanner: green arrow direction (not invoked in main.py)
│   ├── robot_localization_lcm_listener.py  # LCM listener for global_to_robot (port 7667)
│   ├── lcm_status.py                   # LCM listener for robot_control_response (port 7670)
│   ├── wrapper.py                      # Launch wrapper adding package directory to sys.path
│   ├── python_node.py                  # Minimal sample node
│   └── toml/
│       └── usergait.toml               # Preset gait/step parameter table
├── scripts/
│   └── setup_env.bash                  # Appends python_pkg to PYTHONPATH
├── resource/                           # ROS 2 ament resource index file
├── test/                               # Default ament test stubs (copyright/flake8/pep257)
├── package.xml
├── setup.cfg
└── setup.py
```

## Communication Interfaces

| Direction | Protocol / Address | Topic or Channel | Description |
| --- | --- | --- | --- |
| Sub | ROS 2 (`sensor_data` QoS) | `/rgb_camera/image_raw` | RGB image stream (QR, line following, green arrow) |
| Sub | ROS 2 (`sensor_data` QoS) | `/d435/d435/points` | Depth camera `PointCloud2` stream |
| Pub | ROS 2 (queue size 10) | `boundary_follower_visualization` | Debug visualization image for boundary tracking |
| Sub | LCM `239.255.76.67:7667` | `global_to_robot` | Position `xyz` and orientation `rpy` |
| Sub | LCM `239.255.76.67:7670` | `robot_control_response` | Feedback such as `order_process_bar` |
| Pub | LCM `239.255.76.67:7671` | `robot_control_cmd` | Gait, velocity, posture, and step-height commands |
| Pub | LCM `239.255.76.67:7671` | `user_gait_file` | Custom gait file channel (referenced files missing here) |

## Usage (inside a ROS 2 workspace with CyberDog 2 sim/hardware LCM running)

1. Place this package inside your ROS 2 workspace `src/` directory and build:
   ```bash
   colcon build --packages-select python_pkg
   source install/setup.bash
   ```
2. Ensure the simulator or robot controller is publishing the topics/channels above, and dependencies are installed: `rclpy`, `lcm`/`python3-lcm`, `cv_bridge`, `opencv-python`, `numpy`, `pyzbar`, `toml`, `sensor_msgs_py`.
3. Run the main controller node (or run `python3 python_pkg/wrapper.py`):
   ```bash
   ros2 run python_pkg python_main
   ```

## Known Limitations & Missing Files

Because this repository is a snapshot of a preliminary competition submission, the following items are incomplete or absent and must be supplied/fixed before full execution:

1. **Missing modules and gait files**:
   - `python_pkg/main.py` imports `from .file_send_lcmt import file_send_lcmt`, which is not included in this repository.
   - `Robot_Ctrl.customgait()` and `custom_update_and_publish()` reference `Gait_Def_moonwalk.toml`, `Gait_Params_moonwalk_full.toml`, and `Usergait_List.toml`, none of which are present in `python_pkg/toml/`.
   - `setup.py` registers `custom_gait = python_pkg.customized_gait.main:main`, but `customized_gait` does not exist here.
2. **Unwired / hardcoded branches**:
   - `GreenArrowScanner` is instantiated and added to the executor, but `main.py` never calls `start_scanning()` or `get_arrow_direction()`.
   - Only the `QR == "A-2"` route branch is implemented in `main.py`.
3. **Simulation-oriented defaults**:
   - `RealCam.py` hardcodes camera intrinsics (`fx=fy=277.19, cx=160.5, cy=120.5`) and default topic names suited for simulation; real hardware deployment requires updating them with actual calibration and topic names.
4. **Known code issues to improve**:
   - Some wait loops in `main.py` do not enforce timeouts; `lcm_status.py`'s `quit()` calls `join()` before clearing `runing` while `handle()` blocks; `move_to_target_angle_*` computes angle error without handling `0°/360°` wrap-around; `yellow_line_follower.py` has a stray line at the end of the file (only hit after exiting standalone `main()`).
