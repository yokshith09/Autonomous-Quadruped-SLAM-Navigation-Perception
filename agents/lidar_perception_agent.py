"""Perception from a 2D lidar (/scan on the AgileX LIMO Pro): same ScanMsg the depth-camera PerceptionAgent publishes,
so SLAM, mapping and locomotion need no change."""
import numpy as np

from .base import BaseAgent
from .bus import MessageBus, ScanMsg
from core.limo import scan_to_points, LIDAR_Z

MAX_SCAN_POINTS = 720   # SLAM downsamples to <= 900 points itself; this only bounds the work per scan


class LidarPerceptionAgent(BaseAgent):
    def __init__(self, bus: MessageBus, io, yaw_offset: float = 0.0, update_rate_hz: float = 20.0):
        super().__init__("PerceptionAgent", bus, update_rate_hz)
        self.io = io
        self.yaw_offset = yaw_offset
        self._seen_seq = 0
        self.last_n = 0
        self.extra_obstacles = None   # callable -> (N, 2) robot-frame obstacles from the depth camera (ros2_main)

    def initialize(self) -> bool:
        self.is_running = True
        return True

    def points_from(self, scan) -> np.ndarray:
        return scan_to_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
                              self.yaw_offset)

    def publish(self, pts: np.ndarray, timestamp: float) -> None:
        if len(pts) == 0:
            return
        step = max(1, len(pts) // MAX_SCAN_POINTS)
        pts = pts[::step]
        self.last_n = len(pts)
        base_3d = np.column_stack([pts, np.full(len(pts), LIDAR_Z)])
        obstacles = pts
        if self.extra_obstacles is not None:
            extra = self.extra_obstacles()
            if extra is not None and len(extra):
                obstacles = np.vstack([pts, extra])   # avoidance sees camera obstacles; SLAM matches lidar only
        self.bus.publish("sensor/scan", ScanMsg(timestamp=timestamp, points_2d=pts, obstacle_2d=obstacles,
                                                base_points_3d=base_3d, world_points_3d=base_3d))

    def step(self, current_time: float) -> None:
        try:
            if self.io.scan is None or self.io.scan_seq == self._seen_seq:
                return   # no new scan since the last step (lidar ~10 Hz, loop 20 Hz)
            self._seen_seq = self.io.scan_seq
            self.publish(self.points_from(self.io.scan), current_time)
        except Exception as e:
            self.handle_error(e)
