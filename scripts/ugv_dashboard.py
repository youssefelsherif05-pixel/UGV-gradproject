#!/usr/bin/env python3
"""Front detection camera with live SLAM and robot-following camera overlays."""
from collections import deque
import json
import math
import time
import sys
import threading

from os import environ

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
)
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Joy, LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPixmap
from PyQt5.QtWidgets import QApplication, QLabel, QWidget


NORMAL_SHARPEN = environ.get('UGV_NORMAL_SHARPEN') == '1'


class Feeds(Node):
    def __init__(self):
        super().__init__('ugv_dashboard')
        self.front = None
        self.front_sample = (None, 0.0)
        self.sim_clock_ns = None
        self.measure_delay = environ.get('UGV_CAMERA_DELAY') == '1'
        if self.measure_delay:
            self.create_subscription(
                Clock, '/clock', self.on_sim_clock, qos_profile_sensor_data)
        self.thermal_front = None
        self.thermal_at = 0.0
        self.vision_mode = 'normal'
        self.previous_circle = False
        self.inspection = environ.get('UGV_HUD_DEMO') == '1'
        self.button_edges = deque()
        self.previous_inspection_buttons = (False, False)
        self.detection = (0.0, [])
        self.scan = (0.0, None)
        self.odom_xy = None
        self.photo_demo = environ.get('UGV_PHOTO_DEMO') == '1'
        self.photo_camera_info = None
        if self.photo_demo:
            self.create_subscription(
                CameraInfo, '/camera/camera_info', self.on_photo_camera,
                qos_profile_sensor_data)
        self.manual_mode = None
        self.boxes = []
        self.chase = None
        self.map = None
        self.bridge = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_subscription(
            Bool, '/manual_mode',
            lambda msg: setattr(self, 'manual_mode', msg.data), 10
        )
        self.create_subscription(
            String, '/camera/person_boxes',
            self.on_boxes, 10
        )
        if self.inspection:
            self.hold_pub = self.create_publisher(Bool, '/mission_view/hold', 1)
            self.create_subscription(
                LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.create_subscription(
                Odometry, '/odom', self.on_odom, qos_profile_sensor_data)

        self.create_subscription(
            Image, '/camera/image_raw',
            self.on_front_frame,
            qos_profile_sensor_data
        )
        self.create_subscription(
            Image, '/chase/image_raw',
            lambda msg: setattr(self, 'chase', msg),
            qos_profile_sensor_data
        )
        self.create_subscription(
            Image, '/camera/person_thermal',
            self.on_thermal_frame, qos_profile_sensor_data
        )
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid, '/map',
            lambda msg: setattr(self, 'map', msg),
            map_qos
        )

    def on_boxes(self, msg):
        self.boxes = json.loads(msg.data)
        self.detection = (time.monotonic(), self.boxes)

    def on_photo_camera(self, msg):
        self.photo_camera_info = msg

    def on_scan(self, msg):
        self.scan = (time.monotonic(), msg)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom_xy = (p.x, p.y)

    def on_sim_clock(self, msg):
        self.sim_clock_ns = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec

    def on_front_frame(self, msg):
        if self.measure_delay:
            self.front_sample = (msg, time.monotonic())
        self.front = msg

    def on_thermal_frame(self, msg):
        self.thermal_front = msg
        self.thermal_at = time.monotonic()

    def on_joy(self, msg):
        if len(msg.buttons) < 2:
            return
        if self.inspection and len(msg.buttons) >= 4:
            buttons = (bool(msg.buttons[3]), bool(msg.buttons[0]))
            for index, name in enumerate(('square', 'x')):
                if buttons[index] and not self.previous_inspection_buttons[index]:
                    self.button_edges.append(name)
            self.previous_inspection_buttons = buttons
        circle = bool(msg.buttons[1])
        if circle and not self.previous_circle:
            modes = ('normal', 'night', 'thermal')
            index = modes.index(self.vision_mode)
            self.vision_mode = modes[(index + 1) % 3]
            self.get_logger().info(
                f'Vision mode: {self.vision_mode}'
            )
        self.previous_circle = circle


class MapMarker(QWidget):
    def __init__(self, parent):
        super().__init__(parent)
        self.pose = None
        self.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.setStyleSheet("background: transparent; border: none;")

    def set_pose(self, pose):
        if pose != self.pose:
            self.pose = pose
            self.update()

    def paintEvent(self, event):
        pixmap = self.parentWidget().pixmap()
        if self.pose is None or pixmap is None or pixmap.isNull():
            return

        x, y, width, height, yaw, radius = self.pose
        image_w = pixmap.width() / pixmap.devicePixelRatio()
        image_h = pixmap.height() / pixmap.devicePixelRatio()
        left = (self.width() - image_w) / 2
        top = (self.height() - image_h) / 2

        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setClipRect(QRectF(left, top, image_w, image_h))
        painter.translate(left, top)
        painter.scale(image_w / width, image_h / height)

        center = QPointF(x + 0.5, y + 0.5)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor(250, 130, 20))
        painter.drawEllipse(center, radius, radius)

        angle = -yaw
        tip = center + QPointF(2 * radius * math.cos(angle),
                               2 * radius * math.sin(angle))
        painter.setPen(QPen(QColor(255, 255, 0), 2))
        painter.drawLine(center, tip)
        for offset in (-0.55, 0.55):
            back = QPointF(0.7 * radius * math.cos(angle + offset),
                           0.7 * radius * math.sin(angle + offset))
            painter.drawLine(tip, tip - back)
        painter.end()


class Dashboard(QLabel):
    def __init__(self, feeds):
        super().__init__()
        self.feeds = feeds
        self.setWindowTitle('UGV Mission View')
        self.resize(1440, 820)
        self.setMinimumSize(900, 550)
        self.setAlignment(Qt.AlignCenter)
        self.setStyleSheet('background: #111820; color: white;')
        self.setText('Waiting for human detection camera…')

        self.map_view = QLabel('Building SLAM map…', self)
        self.map_marker = MapMarker(self.map_view)
        self.last_map = None
        self.chase_view = QLabel('Waiting for third-person camera…', self)
        self.views = [self, self.map_view, self.chase_view]
        self.mode_notice = QLabel('', self)
        self.mode_notice.setAlignment(Qt.AlignCenter)
        self.mode_notice.setStyleSheet(
            'background: rgba(20, 27, 34, 230); color: white; '
            'border: 2px solid #aeb8b3; font-size: 18px; '
            'font-weight: bold;'
        )
        self.mode_notice.hide()
        self.vision_notice = QLabel('', self)
        self.vision_notice.setAlignment(Qt.AlignCenter)
        self.vision_notice.setStyleSheet(
            'background: rgba(16, 22, 29, 235); color: white; '
            'border: 2px solid #aeb8b3; font-size: 27px; '
            'font-weight: bold;'
        )
        self.vision_notice.hide()
        self.inspection_notice = QLabel('', self)
        self.inspection_notice.setAlignment(Qt.AlignCenter)
        self.inspection_notice.setStyleSheet(
            'background: #141c24; color: white; border: 2px solid #aeb8b3; '
            'font-size: 22px; font-weight: bold;'
        )
        self.inspection_notice.hide()
        self.pending_station = None
        self.photo_warning = False
        self.photo_marked = False
        self.photo_polygon = None
        self.acknowledged_stations = set()
        self.marker = None
        self.result_until = 0.0
        self.pixmaps = [None, None, None]
        for view in (self.map_view, self.chase_view):
            view.setAlignment(Qt.AlignCenter)
            view.setStyleSheet(
                'background: #182027; color: white; '
                'border: 2px solid #aeb8b3;'
            )

        self.previous_mode = None
        self.previous_vision = None
        self.vision_notice_until = 0.0
        self.notice_until = 0.0
        self.last_front = None
        self.last_chase = None
        self.delay_report_at = 0.0
        self.delay_samples = []
        self.age_samples = []
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(50)
        self.layout_views()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self.layout_views()

    def layout_views(self):
        margin = 22
        width = max(250, int(self.width() * 0.27))
        height = max(180, int(self.height() * 0.29))
        self.map_view.setGeometry(margin, margin, width, height)
        self.chase_view.setGeometry(
            self.width() - width - margin,
            self.height() - height - margin,
            width, height
        )
        self.mode_notice.setGeometry(
            self.width() - 270 - margin, margin, 270, 54
        )
        self.mode_notice.raise_()
        self.vision_notice.setGeometry(
            (self.width() - 390) // 2,
            (self.height() - 76) // 2,
            390, 76
        )
        self.inspection_notice.setGeometry(
            (self.width() - 450) // 2, (self.height() - 100) // 2, 450, 100)
        for index in range(3):
            self.display(index)

    def set_frame(self, index, rgb):
        rgb = np.ascontiguousarray(rgb)
        height, width = rgb.shape[:2]
        image = QImage(
            rgb.data, width, height, rgb.strides[0], QImage.Format_RGB888
        )
        self.pixmaps[index] = QPixmap.fromImage(image.copy())
        self.display(index)

    def display(self, index):
        pixmap = self.pixmaps[index]
        if pixmap is not None:
            view = self.views[index]
            view.setPixmap(
                pixmap.scaled(
                    view.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
                )
            )
        if index == 1:
            self.map_marker.setGeometry(self.map_view.rect())
            self.map_marker.update()

    def demo_station(self):
        # Fixed areas for the two characters in the single-story demo.
        if self.feeds.odom_xy is None:
            return None
        x, y = self.feeds.odom_xy
        if 2.2 < x < 8.7 and -8.35 < y < -5.15:
            return 'window_station'
        if -3.85 < x < -0.65 and -3.60 < y < 2.90:
            return 'middle_station'
        return None

    def front_clearance(self, now):
        stamp, scan = self.feeds.scan
        if scan is None or now - stamp > 1.0:
            return math.inf
        try:
            t = self.feeds.tf.lookup_transform(
                'base_link', scan.header.frame_id, Time()).transform
        except Exception:
            return math.inf
        q = t.rotation
        yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        nearest = math.inf
        for index, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
                continue
            angle = scan.angle_min + index * scan.angle_increment + yaw
            x = t.translation.x + distance * math.cos(angle)
            y = t.translation.y + distance * math.sin(angle)
            if x > 0.40 and abs(y) <= 0.45:
                nearest = min(nearest, max(0.0, x - 0.55))
        return nearest

    @staticmethod
    def overlapping_box(previous, boxes):
        def overlap(box):
            left, top = max(previous[0], box[0]), max(previous[1], box[1])
            right, bottom = min(previous[2], box[2]), min(previous[3], box[3])
            area = max(0, right - left) * max(0, bottom - top)
            a = (previous[2] - previous[0]) * (previous[3] - previous[1])
            b = (box[2] - box[0]) * (box[3] - box[1])
            return area / max(1, a + b - area)

        best = max(boxes, key=overlap, default=None)
        return best if best is not None and overlap(best) >= 0.25 else None

    def project_photo(self):
        info = self.feeds.photo_camera_info
        if info is None or info.k[0] <= 0 or info.k[4] <= 0:
            return None

        try:
            transform = self.feeds.tf.lookup_transform(
                'camera_optical_frame', 'odom', Time()).transform
        except Exception:
            return None

        # Project the four fixed board corners, independent of photo content.
        corners = np.array([
            [-1.45, 8.59, 2.665], [1.45, 8.59, 2.665],
            [1.45, 8.59, 0.0], [-1.45, 8.59, 0.0],
        ])
        q = transform.rotation
        axis = np.array([q.x, q.y, q.z])
        cross = 2.0 * np.cross(axis, corners)
        points = corners + q.w * cross + np.cross(axis, cross)
        t = transform.translation
        points += [t.x, t.y, t.z]
        if np.any(points[:, 2] <= 0.05):
            return None

        pixels = points[:, :2] / points[:, 2, None]
        pixels = pixels * [info.k[0], info.k[4]] + [info.k[2], info.k[5]]
        center = pixels.mean(axis=0)
        if not (0 <= center[0] < info.width and 0 <= center[1] < info.height):
            return None
        return np.rint(np.clip(pixels, -10000, 10000)).astype(np.int32)

    def update_inspection(self):
        now = time.monotonic()
        stamp, boxes = self.feeds.detection
        boxes = boxes if now - stamp < 0.85 else []

        if self.marker is not None:
            self.marker = self.overlapping_box(self.marker, boxes)
        if self.pending_station is not None:
            station, previous = self.pending_station
            observed = self.overlapping_box(previous, boxes)
            self.pending_station = (station, observed) if observed is not None else None

        while self.feeds.button_edges:
            button = self.feeds.button_edges.popleft()
            if self.pending_station is None:
                if button == 'square' and self.photo_warning:
                    self.photo_warning = False
                    self.photo_marked = True
                    self.last_front = None
                continue
            station, box = self.pending_station
            self.acknowledged_stations.add(station)
            self.pending_station = None
            if button == 'square':
                self.marker = box
                self.result_until = now + 2.0
            else:
                self.marker = None
                self.result_until = 0.0

        station = self.demo_station()
        front = self.feeds.front
        if (self.pending_station is None and now >= self.result_until and station
                and station not in self.acknowledged_stations and front is not None):
            centered = [
                b for b in boxes
                if abs((b[0] + b[2]) / 2 - front.width / 2) < front.width * 0.18
            ]
            if centered and self.front_clearance(now) <= 3.90:
                self.pending_station = (station, max(centered, key=lambda b: b[4]))

        if self.feeds.photo_demo:
            self.photo_polygon = self.project_photo()
            xy = self.feeds.odom_xy
            if (not self.photo_marked and self.photo_polygon is not None
                    and xy is not None and math.dist(xy, (0.0, 8.59)) <= 3.90):
                self.photo_warning = True

        self.feeds.hold_pub.publish(Bool(data=self.pending_station is not None))
        if self.pending_station is not None:
            self.inspection_notice.setText(
                'Enemy spotted, permission to attack?\nSquare: confirm    X: dismiss')
        elif self.photo_warning:
            self.inspection_notice.setText(
                '<span style="color:#ff4141">warning TAG identified , eliminate threat</span>'
            )
        elif now < self.result_until:
            self.inspection_notice.setText('Target neutralized')
        else:
            self.inspection_notice.hide()
            return
        self.inspection_notice.show()
        self.inspection_notice.raise_()

    def report_camera_delay(self, msg):
        received_msg, received_at = self.feeds.front_sample
        if received_msg is not msg:
            return

        now = time.monotonic()
        self.delay_samples.append((now - received_at) * 1000)
        stamp = msg.header.stamp
        frame_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        clock_ns = self.feeds.sim_clock_ns
        if frame_ns > 0 and clock_ns is not None and 0 <= clock_ns - frame_ns <= 5_000_000_000:
            self.age_samples.append((clock_ns - frame_ns) / 1_000_000)

        if now < self.delay_report_at:
            return

        age = (f'{np.median(self.age_samples):.0f} ms sim'
               if self.age_samples else 'unavailable')
        typical = np.median(self.delay_samples)
        peak = max(self.delay_samples)
        self.setWindowTitle(
            f'UGV Mission View | Frame age: {age} | '
            f'Dashboard: {typical:.0f} ms typical, {peak:.0f} ms max')
        self.delay_samples.clear()
        self.age_samples.clear()
        self.delay_report_at = now + 1.0

    def refresh(self):
        if self.feeds.inspection:
            previous_marker = self.marker
            self.update_inspection()
            if self.marker != previous_marker:
                self.last_front = None
        vision = self.feeds.vision_mode
        if vision != self.previous_vision:
            if self.previous_vision is not None:
                names = {
                    'normal': 'NORMAL VISION',
                    'night': 'NIGHT VISION',
                    'thermal': 'THERMAL VISION',
                }
                self.vision_notice.setText(names[vision])
                self.vision_notice_until = time.monotonic() + 2.0
                self.vision_notice.show()
                self.vision_notice.raise_()
            self.previous_vision = vision
        if (self.vision_notice.isVisible()
                and time.monotonic() >= self.vision_notice_until):
            self.vision_notice.hide()
        mode = self.feeds.manual_mode
        if mode is not None and mode != self.previous_mode:
            if self.previous_mode is not None:
                self.mode_notice.setText(
                    'manual mode on' if mode else 'manual mode off'
                )
                self.notice_until = time.monotonic() + 2.0
                self.mode_notice.show()
                self.mode_notice.raise_()
            self.previous_mode = mode
        if (self.mode_notice.isVisible()
                and time.monotonic() >= self.notice_until):
            self.mode_notice.hide()
        thermal_ready = (
            vision == 'thermal'
            and self.feeds.thermal_front is not None
            and time.monotonic() - self.feeds.thermal_at < 1.5
        )
        front = (
            self.feeds.thermal_front if thermal_ready
            else self.feeds.front
        )
        for index, msg in ((0, front), (2, self.feeds.chase)):
            previous = 'last_front' if index == 0 else 'last_chase'
            if msg is None or msg is getattr(self, previous):
                continue
            setattr(self, previous, msg)
            try:
                bgr = self.feeds.bridge.imgmsg_to_cv2(
                    msg, desired_encoding='bgr8'
                )
                if index == 0:
                    bgr = bgr.copy()
                    if vision == 'normal' and NORMAL_SHARPEN:
                        blurred = cv2.GaussianBlur(bgr, (3, 3), 0)
                        bgr = cv2.addWeighted(bgr, 1.30, blurred, -0.30, 0)
                    elif self.feeds.vision_mode == 'night':
                        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                        bright = cv2.convertScaleAbs(
                            gray, alpha=1.5, beta=20
                        )
                        bgr = cv2.merge(
                            (bright // 8, bright, bright // 5)
                        )
                    elif (self.feeds.vision_mode == 'thermal'
                          and not thermal_ready):
                        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                        bgr = cv2.applyColorMap(
                            gray, cv2.COLORMAP_INFERNO
                        )
                    for x1, y1, x2, y2, confidence in (
                        self.feeds.boxes if vision != 'thermal' else []
                    ):
                        cv2.rectangle(
                            bgr, (x1, y1), (x2, y2), (0, 255, 0), 2
                        )
                        cv2.putText(
                            bgr, f'person {confidence:.2f}',
                            (x1, max(20, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (0, 255, 0), 2
                        )
                if index == 0 and self.photo_marked and self.photo_polygon is not None:
                    tinted = bgr.copy()
                    cv2.fillConvexPoly(tinted, self.photo_polygon, (0, 0, 255))
                    bgr = cv2.addWeighted(bgr, 0.62, tinted, 0.38, 0)
                if index == 0 and self.marker is not None:
                    x1, y1, x2, y2, _ = self.marker
                    cv2.circle(bgr, (int((x1 + x2) / 2), int(y1 + 0.40 * (y2 - y1))),
                               6, (0, 0, 255), -1)
                self.set_frame(
                    index, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                )
                if index == 0 and vision == 'normal' and self.feeds.measure_delay:
                    self.report_camera_delay(msg)
            except Exception as exc:
                self.feeds.get_logger().warning(f'Image decode: {exc}')

        if self.feeds.map is not None:
            self.draw_map(self.feeds.map)

    def draw_map(self, msg):
        width, height = msg.info.width, msg.info.height
        if not width or not height:
            return

        if msg is not self.last_map:
            cells = np.asarray(msg.data, dtype=np.int8).reshape(height, width)
            rgb = np.empty((height, width, 3), dtype=np.uint8)
            rgb[:] = (69, 68, 65)               # unexplored
            rgb[cells == 0] = (211, 219, 211)    # free
            rgb[cells >= 65] = (39, 36, 32)      # obstacles
            self.set_frame(1, np.flipud(rgb))
            self.last_map = msg

        try:
            transform = self.feeds.tf.lookup_transform(
                msg.header.frame_id or 'map', 'base_link', Time()
            )
            position = transform.transform.translation
            rotation = transform.transform.rotation
            origin = msg.info.origin
            origin_rotation = origin.orientation
            origin_yaw = math.atan2(
                2 * (origin_rotation.w * origin_rotation.z
                     + origin_rotation.x * origin_rotation.y),
                1 - 2 * (origin_rotation.y ** 2
                         + origin_rotation.z ** 2),
            )
            robot_yaw = math.atan2(
                2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                1 - 2 * (rotation.y ** 2 + rotation.z ** 2),
            ) - origin_yaw

            dx = position.x - origin.position.x
            dy = position.y - origin.position.y
            x = (math.cos(origin_yaw) * dx
                 + math.sin(origin_yaw) * dy) / msg.info.resolution
            y = (-math.sin(origin_yaw) * dx
                 + math.cos(origin_yaw) * dy) / msg.info.resolution
            cx, cy = round(x), round(height - 1 - y)

            if 0 <= cx < width and 0 <= cy < height:
                radius = max(4, round(0.5 / msg.info.resolution))
                self.map_marker.set_pose((cx, cy, width, height, robot_yaw, radius))
                return
        except Exception:
            pass  # The map can arrive before the robot's map transform.

        self.map_marker.set_pose(None)


def main():
    rclpy.init()
    node = Feeds()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    # OpenCV changes Qt's plugin path when cv2 is imported.
    # Restore the plugin path belonging to PyQt before opening the window.
    import os
    from PyQt5.QtCore import QLibraryInfo
    os.environ['QT_QPA_PLATFORM_PLUGIN_PATH'] = QLibraryInfo.location(
        QLibraryInfo.PluginsPath
    )
    os.environ.pop('QT_QPA_FONTDIR', None)
    app = QApplication(sys.argv)
    window = Dashboard(node)
    window.show()
    try:
        return app.exec_()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
