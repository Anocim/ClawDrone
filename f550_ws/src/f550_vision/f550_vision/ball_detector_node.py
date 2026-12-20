"""
Run hybrid OpenCV + Ultralytics YOLO (NCNN/.pt) detection on the downward camera.

Ported from ``hybrid_tracker.py`` to ROS 2:
  * Fast OpenCV HSV + shape tracking runs on every incoming camera frame.
  * YOLO runs in a background thread on the latest frame and confirms or
    rejects OpenCV tracks against the exact frame history snapshot.
  * Confirmed tracks (and persistent YOLO-only fallback detections) are
    published as ``vision_msgs/Detection2DArray`` on ``detections_topic``,
    alongside annotated images, HSV mask, and JSON hybrid status.
"""

import json
import os
from pathlib import Path
import threading
import time

import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from f550_vision.ball_tracker import HybridBallFusion
from f550_vision.detections import build_detections, parse_labels
from f550_vision.frame_stats import FrameStats
from f550_vision.image_utils import bgr_to_image_fields, image_fields_to_bgr


def _fill_detection(detection, header):
    """
    Build a ``vision_msgs/Detection2D`` from a plain detection record.

    The field layout of vision_msgs changed between releases, so both the
    older and the newer layouts are handled.
    """
    msg = Detection2D()
    msg.header = header
    center = msg.bbox.center
    if hasattr(center, 'position'):
        center.position.x = detection.center_x
        center.position.y = detection.center_y
    else:
        center.x = detection.center_x
        center.y = detection.center_y
    msg.bbox.size_x = detection.width
    msg.bbox.size_y = detection.height
    hypothesis = ObjectHypothesisWithPose()
    if hasattr(hypothesis, 'hypothesis'):
        hypothesis.hypothesis.class_id = detection.label
        hypothesis.hypothesis.score = detection.score
    else:
        hypothesis.id = detection.label
        hypothesis.score = detection.score
    msg.results.append(hypothesis)
    return msg


def _load_yolo_model(model_path, imgsz, yolo_threads):
    """Load an Ultralytics YOLO (.pt or NCNN folder) limiting NCNN threads."""
    try:
        import torch
        torch.set_num_threads(1)
    except ImportError:
        pass
    try:
        import cv2
        cv2.setNumThreads(1)
    except ImportError:
        pass
    try:
        import ncnn
        _net_cls = ncnn.Net

        class _LimitedNet(_net_cls):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, **kwargs)
                self.opt.num_threads = yolo_threads

        ncnn.Net = _LimitedNet
    except ImportError:
        pass

    try:
        from ultralytics import YOLO
    except ImportError as error:
        raise RuntimeError(
            'ultralytics is not installed in the Python used by this node; '
            'see the README (virtual environment section)') from error

    model = YOLO(model_path, task='detect')
    dummy = np.zeros((480, 640, 3), np.uint8)
    for _ in range(2):
        model.predict(dummy, imgsz=imgsz, verbose=False)
    return model


class BallDetectorNode(Node):
    """Detect balls in camera frames using hybrid OpenCV + YOLO fusion."""

    def __init__(self):
        """Declare startup parameters, load the model and create the I/O."""
        super().__init__('ball_detector_node')
        read_only = ParameterDescriptor(read_only=True)

        def param(name, default):
            return self.declare_parameter(name, default, read_only).value

        model_path = param('model_path', '')
        image_topic = param('image_topic', '/camera_down/image_raw')
        detections_topic = param('detections_topic', '/camera_down/detections')
        annotated_topic = param('annotated_topic', '/camera_down/image_annotated')
        mask_topic = param('mask_topic', '/camera_down/mask')
        status_topic = param('status_topic', '/camera_down/hybrid_status')

        self._conf = float(param('conf_threshold', 0.5))
        self._imgsz = int(param('imgsz', 640))
        self._device = param('device', '')
        max_rate_hz = float(param('max_rate_hz', 30.0))
        self._labels = parse_labels(param('target_labels', ''))
        yolo_threads = int(
            param('yolo_threads', max(1, (os.cpu_count() or 4) - 1)))
        allow_unconfirmed = bool(param('allow_unconfirmed', False))
        proc_scale = float(param('proc_scale', 0.5))
        target_rel_x = float(param('target_rel_x', 0.67))
        target_rel_y = float(param('target_rel_y', 0.50))
        confirm_ttl = float(param('confirm_ttl', 6.0))
        yolo_only_ttl = float(param('yolo_only_ttl', 2.5))
        reacquire_time = float(param('reacquire_time', 3.0))
        reacquire_dist = float(param('reacquire_dist', 180.0))
        reject_after = int(param('reject_after', 6))
        min_radius = float(param('min_radius', 3.0))
        min_circularity = float(param('min_circularity', 0.40))
        min_fill = float(param('min_fill', 0.40))

        if not 0.0 < self._conf <= 1.0:
            raise ValueError('conf_threshold must be in (0, 1]')
        if self._imgsz <= 0 or max_rate_hz <= 0.0:
            raise ValueError('imgsz and max_rate_hz must be positive')
        if yolo_threads <= 0:
            raise ValueError('yolo_threads must be positive')
        if not model_path or not (
            Path(model_path).is_file() or Path(model_path).is_dir()
        ):
            raise ValueError(
                f"model_path {model_path!r} does not exist; "
                'pass a valid model file or directory'
            )
        self._min_period = 1.0 / max_rate_hz

        self._model = _load_yolo_model(model_path, self._imgsz, yolo_threads)
        self.get_logger().info(
            f'Loaded {model_path} ({yolo_threads} NCNN threads); '
            f'classes: {self._model.names}')

        default_label = 'tennis-ball'
        if isinstance(self._model.names, dict) and self._model.names:
            default_label = str(next(iter(self._model.names.values())))
        elif isinstance(self._model.names, (list, tuple)) and self._model.names:
            default_label = str(self._model.names[0])

        self._fusion = HybridBallFusion(
            proc_scale=proc_scale,
            min_radius=min_radius,
            min_circularity=min_circularity,
            min_fill=min_fill,
            target_rel=(target_rel_x, target_rel_y),
            confirm_ttl=confirm_ttl,
            reject_after=reject_after,
            yolo_only_ttl=yolo_only_ttl,
            reacquire_time=reacquire_time,
            reacquire_dist=reacquire_dist,
            allow_unconfirmed=allow_unconfirmed,
            default_label=default_label,
        )

        self._stats = FrameStats()
        self._last_run = 0.0
        self._frame_seq = 0
        self._latest_frame = None
        self._latest_seq = 0
        self._frame_cond = threading.Condition()
        self._stop_event = threading.Event()
        self._yolo_stats = {'fps': 0.0, 'ms': 0.0}

        self.detections_publisher = self.create_publisher(
            Detection2DArray, detections_topic, 10)
        self.annotated_publisher = self.create_publisher(Image, annotated_topic, 1)
        self.mask_publisher = self.create_publisher(Image, mask_topic, 1)
        self.status_publisher = self.create_publisher(String, status_topic, 10)
        self.subscription = self.create_subscription(
            Image, image_topic, self._on_image, qos_profile_sensor_data)
        self.report_timer = self.create_timer(5.0, self._report)

        self._yolo_thread = threading.Thread(
            target=self._yolo_loop, name='hybrid_yolo_worker', daemon=True)
        self._yolo_thread.start()

        self.get_logger().info(
            f'Hybrid detector active on {image_topic} (OpenCV up to '
            f'{max_rate_hz:g} Hz + async YOLO conf={self._conf:.2f}); '
            f'labels: {sorted(self._labels) or "all"}')

    def _yolo_loop(self):
        """Run YOLO asynchronously on the newest frame and update fusion."""
        last_seq = 0
        t0 = time.monotonic()
        count = 0
        while not self._stop_event.is_set():
            with self._frame_cond:
                self._frame_cond.wait_for(
                    lambda: (
                        self._latest_seq != last_seq
                        or self._stop_event.is_set()
                    ),
                    timeout=0.2,
                )
                if self._stop_event.is_set():
                    break
                if self._latest_frame is None or self._latest_seq == last_seq:
                    continue
                frame = self._latest_frame.copy()
                seq = self._latest_seq
                last_seq = seq

            ts = time.perf_counter()
            result = self._model.predict(
                frame,
                imgsz=self._imgsz,
                conf=self._conf,
                device=self._device or None,
                verbose=False,
                max_det=8,
            )[0]
            ms = (time.perf_counter() - ts) * 1000.0
            boxes = result.boxes
            detections = build_detections(
                boxes.xywh.cpu().numpy(),
                boxes.conf.cpu().numpy(),
                boxes.cls.cpu().numpy(),
                result.names,
                self._labels,
            )
            xyxy_boxes = [
                (
                    d.center_x - d.width / 2.0,
                    d.center_y - d.height / 2.0,
                    d.center_x + d.width / 2.0,
                    d.center_y + d.height / 2.0,
                    d.score,
                    d.label,
                )
                for d in detections
            ]
            self._fusion.apply_yolo(seq, xyxy_boxes, now=time.monotonic())

            count += 1
            now = time.monotonic()
            if now - t0 >= 2.0:
                self._yolo_stats['fps'] = round(count / (now - t0), 1)
                t0, count = now, 0
            self._yolo_stats['ms'] = round(ms, 1)

    def _on_image(self, msg):
        """Process each camera frame with OpenCV fusion and publish ROS topics."""
        now = time.monotonic()
        if now - self._last_run < self._min_period:
            return
        self._last_run = now
        try:
            frame = image_fields_to_bgr(
                msg.data, msg.width, msg.height, msg.step, msg.encoding)
        except ValueError as error:
            self.get_logger().warn(str(error), throttle_duration_sec=5.0)
            return

        ts = time.perf_counter()
        self._frame_seq += 1
        seq = self._frame_seq
        tracked, status, mask, draw_ctx = self._fusion.process_frame(
            frame, seq, now=now)
        opencv_ms = (time.perf_counter() - ts) * 1000.0

        with self._frame_cond:
            self._latest_frame = frame
            self._latest_seq = seq
            self._frame_cond.notify_all()

        array = Detection2DArray()
        array.header = msg.header
        for detection, track_id in tracked:
            detection_msg = _fill_detection(detection, msg.header)
            detection_msg.id = track_id
            array.detections.append(detection_msg)
        self.detections_publisher.publish(array)

        self._stats.add(time.monotonic())
        opencv_fps = round(self._stats.rate_hz(), 1)
        status.update(
            fps=opencv_fps,
            opencv_ms=round(opencv_ms, 1),
            yolo_fps=self._yolo_stats['fps'],
            yolo_ms=self._yolo_stats['ms'],
            ts=time.time(),
        )
        status_msg = String()
        status_msg.data = json.dumps(status)
        self.status_publisher.publish(status_msg)

        if self.annotated_publisher.get_subscription_count() > 0:
            annotated_frame = self._fusion.draw(
                frame, draw_ctx, status, opencv_fps, self._yolo_stats['fps'])
            data, width, height, step, encoding = bgr_to_image_fields(
                annotated_frame)
            annotated = Image()
            annotated.header = msg.header
            annotated.height, annotated.width = height, width
            annotated.encoding, annotated.step = encoding, step
            annotated.is_bigendian = 0
            annotated.data = data
            self.annotated_publisher.publish(annotated)

        if self.mask_publisher.get_subscription_count() > 0:
            mask_img = Image()
            mask_img.header = msg.header
            mask_img.height, mask_img.width = mask.shape[:2]
            mask_img.encoding = 'mono8'
            mask_img.step = mask.shape[1]
            mask_img.is_bigendian = 0
            mask_img.data = np.ascontiguousarray(mask).tobytes()
            self.mask_publisher.publish(mask_img)

    def _report(self):
        """Log OpenCV and YOLO processing rates."""
        if self._stats.total == 0:
            self.get_logger().warn('No frames processed yet')
            return
        self.get_logger().info(
            f'{self._stats.total} frames processed | OpenCV '
            f'{self._stats.rate_hz():.1f} Hz | YOLO '
            f'{self._yolo_stats["fps"]:.1f} Hz ({self._yolo_stats["ms"]:.0f} ms)')

    def destroy_node(self):
        """Stop the background YOLO thread cleanly before destroying the node."""
        self._stop_event.set()
        with self._frame_cond:
            self._frame_cond.notify_all()
        if self._yolo_thread.is_alive():
            self._yolo_thread.join(timeout=1.0)
        return super().destroy_node()


def main(args=None):
    """Run the detector node until interrupted."""
    rclpy.init(args=args)
    node = BallDetectorNode()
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
