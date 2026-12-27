import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from typing import Optional, Tuple
import threading
import math
from collections import deque


class DepthCameraSubscriber(Node):
    """Subscribe to a depth camera PointCloud2 topic and track the
    closest obstacle distance in real-time (thread-safe), with noise filtering
    and optional smoothing."""

    def __init__(self,
                 pointcloud_topic: str = '/d435/d435/points',
                 max_range: float = 10.0,
                 min_range: float = 0.05,
                 sample_step: int = 1,
                 smoothing_window: int = 5):
        super().__init__('depth_camera_subscriber_threaded')

        # Parameters ------------------------------------------------------
        self.declare_parameter('pointcloud_topic', pointcloud_topic)
        topic = self.get_parameter('pointcloud_topic').value

        # Camera intrinsics ------------------------------------------------
        self.cam_k = [277.19, 0.0, 160.5,
                      0.0, 277.19, 120.5,
                      0.0, 0.0,   1.0]
        self.fx, _, self.cx, _, self.fy, self.cy, *_ = self.cam_k

        # Filtering & sampling settings ----------------------------------
        self.max_range = max_range
        self.min_range = min_range
        self.sample_step = max(1, sample_step)

        # Smoothing buffer for jitter reduction ---------------------------
        self._recent = deque(maxlen=smoothing_window)

        # Internal state --------------------------------------------------
        self._min_distance: Optional[float] = None
        self._min_uv: Optional[Tuple[float,float]] = None
        self._lock = threading.Lock()

        # Subscription ----------------------------------------------------
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.callback_groups import ReentrantCallbackGroup
        cb_group = ReentrantCallbackGroup()

        self.create_subscription(
            PointCloud2,
            topic,
            self._cloud_cb,
            qos_profile_sensor_data,
            callback_group=cb_group
        )
        self.get_logger().info(f"Subscribed to point cloud: {topic}")

    def _cloud_cb(self, msg: PointCloud2):
        # Use squared distance to avoid costly sqrt for every point
        best_d2: Optional[float] = None
        best_uv: Optional[Tuple[float,float]] = None

        # Iterate, optionally skipping points for speed
        for i, (x, y, z) in enumerate(pc2.read_points(msg,
                                          field_names=("x","y","z"),
                                          skip_nans=True)):
            if i % self.sample_step != 0:
                continue
            # Filter invalid or out-of-range depths
            if z <= self.min_range or z > self.max_range:
                continue

            d2 = x*x + y*y + z*z
            if best_d2 is None or d2 < best_d2:
                best_d2 = d2
                # Project to pixel
                u = self.fx * (x / z) + self.cx
                v = self.fy * (y / z) + self.cy
                best_uv = (u, v)

        # Update after scanning whole cloud
        if best_d2 is not None:
            distance = math.sqrt(best_d2)
            # Smoothing: average over recent values
            self._recent.append(distance)
            smoothed = sum(self._recent) / len(self._recent)

            with self._lock:
                self._min_distance = smoothed
                self._min_uv = best_uv

    def get_min_distance(self) -> Optional[float]:
        """Return the smoothed closest-obstacle distance in metres."""
        with self._lock:
            return self._min_distance

    def get_min_uv(self) -> Optional[Tuple[float,float]]:
        """Return pixel coords of the closest-obstacle projection."""
        with self._lock:
            return self._min_uv