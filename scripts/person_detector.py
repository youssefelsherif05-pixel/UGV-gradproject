#!/usr/bin/env python3

from pathlib import Path
import json

import cv2
import numpy as np
import rclpy
import torch
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from ultralytics import YOLO


class PersonDetector(Node):
    def __init__(self):
        super().__init__('person_detector')
        self.declare_parameter('model_file', 'yolov8n-seg.pt')
        self.declare_parameter('confidence', 0.50)
        self.declare_parameter('inference_hz', 5.0)

        model_name = self.get_parameter('model_file').value
        model_path = Path.home() / '.cache' / 'ugv_models' / model_name
        if not model_path.is_file():
            raise FileNotFoundError(
                f'Model missing: {model_path}. Download it before launch.')

        self.device = 0 if torch.cuda.is_available() else 'cpu'
        self.model = YOLO(str(model_path))
        self.bridge = CvBridge()
        self.latest_image = None

        self.create_subscription(
            Image, '/camera/image_raw', self.on_image,
            qos_profile_sensor_data)
        self.image_pub = self.create_publisher(
            Image, '/camera/person_annotated', 10)
        self.detected_pub = self.create_publisher(
            Bool, '/person_detected', 10)
        self.boxes_pub = self.create_publisher(
            String, '/camera/person_boxes', 10)
        self.thermal_pub = self.create_publisher(
            Image, '/camera/person_thermal', 10)

        rate = max(0.5, float(self.get_parameter('inference_hz').value))
        self.create_timer(1.0 / rate, self.process_image)
        self.get_logger().info(
            f'Person detection ready; device={self.device}, rate={rate} Hz')

    def on_image(self, msg):
        # Keep only the newest frame if inference takes longer than a frame.
        self.latest_image = msg

    def make_thermal(self, frame, result, boxes):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        thermal = cv2.applyColorMap(
            gray // 2, cv2.COLORMAP_INFERNO
        )

        if result.masks is not None:
            person_mask = np.zeros(gray.shape, dtype=np.uint8)
            for polygon in result.masks.xy:
                if len(polygon) >= 3:
                    points = np.rint(polygon).astype(np.int32)
                    cv2.fillPoly(person_mask, [points], 255)

            # Same warmth for every person, regardless of confidence.
            warm_gray = (210 + gray // 6).astype(np.uint8)
            warm = cv2.applyColorMap(
                warm_gray, cv2.COLORMAP_INFERNO
            )
            thermal[person_mask != 0] = warm[person_mask != 0]

        for x1, y1, x2, y2, confidence in boxes:
            cv2.rectangle(
                thermal, (x1, y1), (x2, y2), (0, 255, 0), 2
            )
            cv2.putText(
                thermal, f'person {confidence:.2f}',
                (x1, max(20, y1 - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                (0, 255, 0), 2
            )
        return thermal

    def process_image(self):
        msg = self.latest_image
        if msg is None:
            return
        self.latest_image = None

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8')
            result = self.model.predict(
                frame,
                classes=[0],  # COCO "person" class
                conf=float(self.get_parameter('confidence').value),
                imgsz=640,
                device=self.device,
                verbose=False,
            )[0]

            annotated = frame.copy()
            boxes = []
            count = 0
            for box in result.boxes:
                x1, y1, x2, y2 = (
                    int(v) for v in box.xyxy[0].tolist())
                confidence = float(box.conf[0])
                boxes.append([x1, y1, x2, y2, confidence])
                cv2.rectangle(
                    annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(
                    annotated, f'person {confidence:.2f}',
                    (x1, max(20, y1 - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (0, 255, 0), 2)
                count += 1

            output = self.bridge.cv2_to_imgmsg(
                annotated, encoding='bgr8')
            output.header = msg.header
            self.image_pub.publish(output)
            self.detected_pub.publish(Bool(data=count > 0))
            self.boxes_pub.publish(String(data=json.dumps(boxes)))

            thermal = self.make_thermal(frame, result, boxes)
            thermal_msg = self.bridge.cv2_to_imgmsg(
                thermal, encoding='bgr8'
            )
            thermal_msg.header = msg.header
            self.thermal_pub.publish(thermal_msg)

        except Exception as exc:
            self.get_logger().error(f'Detection failed: {exc}')


def main():
    rclpy.init()
    node = PersonDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
