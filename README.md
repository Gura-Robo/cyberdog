# CyberDog 2 自主任务上层控制与视觉功能包 (`python_pkg`)

中文 | [English](./README_EN.md)

这是一个基于 **ROS 2 (`rclpy`)** 与 **LCM** 的 CyberDog 2 比赛上层控制与感知 Python 功能包。它通过订阅相机图像与深度点云完成二维码识别、双边界循迹、水平线测距与障碍物距离估计，再通过 LCM UDP 组播向机器狗底盘运控接口（MR813）发送步态与速度指令。

> 说明：本仓库仅保存比赛初赛提交的上层 Python 源码包，不含仿真世界文件、URDF、launch 文件或真机部署脚本。

## 技术栈

- **ROS 2 (`rclpy`, `ament_python`)**：多线程执行器运行感知节点（具体发行版未在 `package.xml` 中限定）
- **LCM (`lcm` / `lcm-python`)**：基于 `udpm://239.255.76.67` 组播通信
- **OpenCV (`cv2`) + `cv_bridge` + `numpy`**：图像预处理、HSV 颜色分割、Otsu 二值化、8 邻域双边界追踪、Canny + `HoughLinesP`
- **`pyzbar`**：二维码解码
- **`sensor_msgs` / `sensor_msgs_py.point_cloud2`**：读取 `PointCloud2` 点云数据
- **`toml`**：加载预置步态动作参数表

*（仓库未使用深度学习/YOLO、SLAM 或 Nav2，视觉部分全部基于传统 OpenCV 与 `pyzbar`。）*

## 目录结构

```text
.
├── Lcm_Struct/                         # LCM 自动生成的消息结构体定义
│   ├── localization_lcmt.py            # 位姿与姿态（xyz, rpy 等）
│   ├── robot_control_cmd_lcmt.py       # 运动控制指令
│   └── robot_control_response_lcmt.py  # 运控执行状态反馈
├── python_pkg/
│   ├── main.py                         # 主入口：节点编排、Robot_Ctrl 控制封装、任务流程
│   ├── yellow_line_follower.py         # DualBoundaryFollower：双边界循迹与霍夫横线测距
│   ├── camera_qr_scanner.py            # QRCodeScanner：多级预处理 + pyzbar 扫码
│   ├── RealCam.py                      # DepthCameraSubscriber：点云最近障碍距离与滑动平滑
│   ├── camera_greenarrow_scanner.py    # GreenArrowScanner：绿色箭头方向检测（未在主流程调用）
│   ├── robot_localization_lcm_listener.py  # LCM 监听 global_to_robot 位姿（端口 7667）
│   ├── lcm_status.py                   # LCM 监听 robot_control_response 反馈（端口 7670）
│   ├── wrapper.py                      # 添加路径后调用 main.py 的启动壳
│   ├── python_node.py                  # 示例空节点
│   └── toml/
│       └── usergait.toml               # 预置步态动作参数表
├── scripts/
│   └── setup_env.bash                  # 追加 python_pkg 到 PYTHONPATH
├── resource/                           # ROS 2 ament 资源索引文件
├── test/                               # 默认 ament 测试模板（copyright/flake8/pep257）
├── package.xml
├── setup.cfg
└── setup.py
```

## 通信接口

| 方向 | 协议 / 地址 | 话题或通道名 | 说明 |
| --- | --- | --- | --- |
| 订阅 | ROS 2 (`sensor_data` QoS) | `/rgb_camera/image_raw` | RGB 图像输入（扫码、循迹、绿箭头） |
| 订阅 | ROS 2 (`sensor_data` QoS) | `/d435/d435/points` | 深度相机 `PointCloud2` 点云输入 |
| 发布 | ROS 2 (queue size 10) | `boundary_follower_visualization` | 双边界循迹调试可视化图像 |
| 订阅 | LCM `239.255.76.67:7667` | `global_to_robot` | 位姿 `xyz` 与航向角 `rpy` |
| 订阅 | LCM `239.255.76.67:7670` | `robot_control_response` | 动作进度 `order_process_bar` 等反馈 |
| 发布 | LCM `239.255.76.67:7671` | `robot_control_cmd` | 步态、速度与姿态控制指令 |
| 发布 | LCM `239.255.76.67:7671` | `user_gait_file` | 自定义步态文件通道（当前仓库缺对应依赖文件） |

## 运行方式（需在已配置 CyberDog 2 仿真/真机 LCM 环境的 ROS 2 工作空间内）

1. 将本包放入 ROS 2 工作空间 `src/` 目录下并编译：
   ```bash
   colcon build --packages-select python_pkg
   source install/setup.bash
   ```
2. 确保底盘或仿真器已启动并正常发布上述 ROS 2 话题与 LCM 组播消息，且已安装依赖：`rclpy`、`lcm`/`python3-lcm`、`cv_bridge`、`opencv-python`、`numpy`、`pyzbar`、`toml`、`sensor_msgs_py`。
3. 运行主控制节点（也可直接执行 `python3 python_pkg/wrapper.py`）：
   ```bash
   ros2 run python_pkg python_main
   ```

## 已知限制与缺失文件

由于本仓库为比赛初赛提交的快照，以下部分在当前仓库中存在缺失或未完成情况，直接运行前需补齐：

1. **缺失模块与步态文件**：
   - `python_pkg/main.py` 导入了 `from .file_send_lcmt import file_send_lcmt`，但仓库中不含 `file_send_lcmt.py`。
   - `Robot_Ctrl.customgait()` 与 `custom_update_and_publish()` 引用的 `Gait_Def_moonwalk.toml`、`Gait_Params_moonwalk_full.toml`、`Usergait_List.toml` 不在 `python_pkg/toml/` 中。
   - `setup.py` 注册的入口 `custom_gait = python_pkg.customized_gait.main:main` 无对应源码目录。
2. **未接入 / 固定分支**：
   - `GreenArrowScanner` 节点已启动并加入执行器，但 `main.py` 未调用其 `start_scanning()` / `get_arrow_direction()`。
   - 二维码路径分支目前仅实现了 `QR == "A-2"`。
3. **仿真向默认参数**：
   - `RealCam.py` 中的相机内参（`fx=fy=277.19, cx=160.5, cy=120.5`）与默认话题名面向仿真环境；上真机前需替换为实际相机标定参数与话题名。
4. **已知实现待改进项**：
   - `main.py` 部分等待循环未接入超时退出；`lcm_status.py` 的 `quit()` 存在阻塞退出风险；`move_to_target_angle_*` 的到位误差计算未处理 `0°/360°` 跨零点；`yellow_line_follower.py` 文件末尾存在一行游离代码（仅在独立运行 `main()` 退出后会触发 `NameError`）。
