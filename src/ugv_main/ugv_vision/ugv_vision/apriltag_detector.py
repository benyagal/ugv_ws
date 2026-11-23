#!/usr/bin/env python3
"""AprilTag stand-in for the dead chicken detector (plan 6.3).

tag36h11 on the front face of a carcass-size object; the bbox of the 4 corners
goes to the same Detection2DArray topic as the YOLO detector, so the servo can
be developed without the real model.
  sub  image_topic        sensor_msgs/Image
  pub  detections_topic   vision_msgs/Detection2DArray
  pub  debug_topic        sensor_msgs/Image, only while someone subscribes
Uses the `apriltag` Python module if present (as apriltag_ctrl.py), else
pupil-apriltags (pip install pupil-apriltags).
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from ugv_vision.image_utils import bgr_to_image, image_to_bgr

try:
    from apriltag import apriltag as _AprilTag

    def make_detector(family):
        det = _AprilTag(family)
        return lambda gray: [(r['id'], r['lb-rb-rt-lt']) for r in det.detect(gray)]
except ImportError:
    from pupil_apriltags import Detector as _Detector

    def make_detector(family):
        det = _Detector(families=family)
        return lambda gray: [(r.tag_id, r.corners) for r in det.detect(gray)]


class AprilTagDetector(Node):
    def __init__(self):
        super().__init__('apriltag_detector')
        p = self.declare_parameter
        family = p('family', 'tag36h11').value
        self.tag_id = p('tag_id', 0).value  # -1 = any tag
        self.detect = make_detector(family)
        self.det_pub = self.create_publisher(
            Detection2DArray, p('detections_topic', '/dead_chicken/detections_cam').value, 10)
        self.debug_pub = self.create_publisher(
            Image, p('debug_topic', '/dead_chicken/debug_image').value, 1)
        self.create_subscription(Image, p('image_topic', '/oak/rgb/image_raw').value,
                                 self._on_image, qos_profile_sensor_data)
        self.get_logger().info(f'AprilTag {family}, id {self.tag_id}')

    def _on_image(self, msg):
        try:
            img = image_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        tags = [(i, np.asarray(c, np.float64)) for i, c in self.detect(gray)
                if self.tag_id < 0 or i == self.tag_id]

        out = Detection2DArray(header=msg.header)
        for tag_id, corners in tags:
            (x1, y1), (x2, y2) = corners.min(0), corners.max(0)
            d = Detection2D(header=msg.header, id=str(tag_id))
            d.bbox.center.position.x = float(x1 + x2) / 2
            d.bbox.center.position.y = float(y1 + y2) / 2
            d.bbox.size_x, d.bbox.size_y = float(x2 - x1), float(y2 - y1)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = 'apriltag'
            hyp.hypothesis.score = 1.0
            d.results.append(hyp)
            out.detections.append(d)
        self.det_pub.publish(out)

        if self.debug_pub.get_subscription_count() > 0:
            dbg = img.copy()
            for tag_id, corners in tags:
                cv2.polylines(dbg, [corners.astype(np.int32)], True, (0, 255, 0), 2)
                (x1, y1), (x2, y2) = corners.min(0).astype(int), corners.max(0).astype(int)
                cv2.rectangle(dbg, (x1, y1), (x2, y2), (0, 0, 255), 2)
                cv2.putText(dbg, str(tag_id), (x1, max(y1 - 5, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            self.debug_pub.publish(bgr_to_image(dbg, msg.header))


def main(args=None):
    rclpy.init(args=args)
    node = AprilTagDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
