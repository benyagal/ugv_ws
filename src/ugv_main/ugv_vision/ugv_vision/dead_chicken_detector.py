#!/usr/bin/env python3
"""Dead chicken detector on the robot camera (plan 8.3).

YOLOv8 TensorRT engine (1x3xNxN in, 1x(4+classes)xA out, no NMS inside).
  sub  image_topic        sensor_msgs/Image (bgr8 / rgb8)
  pub  detections_topic   vision_msgs/Detection2DArray (original image pixels)
  pub  debug_topic        sensor_msgs/Image, only while someone subscribes
  srv  ~/enable           std_srvs/SetBool, subscribes to the image only while enabled
                          (start_enabled, default false; final_approach toggles it)

Runs in the detector container (TensorRT + Jetson GPU); needs no cv_bridge and
no colcon build: PYTHONPATH=<ugv_vision dir> python3 -m ugv_vision.dead_chicken_detector
"""
import ctypes
import time

import cv2
import numpy as np
import rclpy
import tensorrt as trt
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from ugv_vision.image_utils import bgr_to_image, image_to_bgr

H2D, D2H = 1, 2  # cudaMemcpyKind


class Cuda:
    """The few CUDA runtime calls needed, via ctypes (no pycuda in the container)."""

    def __init__(self):
        self.lib = ctypes.CDLL('libcudart.so')
        self.stream = ctypes.c_void_p()
        self._check(self.lib.cudaStreamCreate(ctypes.byref(self.stream)), 'cudaStreamCreate')

    @staticmethod
    def _check(err, what):
        if err != 0:
            raise RuntimeError(f'{what} failed: CUDA error {err}')

    def malloc(self, nbytes):
        ptr = ctypes.c_void_p()
        self._check(self.lib.cudaMalloc(ctypes.byref(ptr), ctypes.c_size_t(nbytes)), 'cudaMalloc')
        return ptr

    def to_device(self, dst, array):
        self._check(self.lib.cudaMemcpy(dst, array.ctypes.data_as(ctypes.c_void_p),
                                        ctypes.c_size_t(array.nbytes), H2D), 'cudaMemcpy H2D')

    def to_host(self, array, src):
        self._check(self.lib.cudaMemcpy(array.ctypes.data_as(ctypes.c_void_p), src,
                                        ctypes.c_size_t(array.nbytes), D2H), 'cudaMemcpy D2H')

    def sync(self):
        self._check(self.lib.cudaStreamSynchronize(self.stream), 'cudaStreamSynchronize')

    def free(self, ptr):
        self.lib.cudaFree(ptr)


class TrtYolo:
    def __init__(self, engine_path):
        self.cuda = Cuda()
        logger = trt.Logger(trt.Logger.WARNING)
        with open(engine_path, 'rb') as f, trt.Runtime(logger) as runtime:
            self.engine = runtime.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError(f'cannot load engine {engine_path} (TensorRT version mismatch?)')
        self.context = self.engine.create_execution_context()
        self.host, self.dev = {}, {}
        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            shape = tuple(self.engine.get_tensor_shape(name))
            dtype = trt.nptype(self.engine.get_tensor_dtype(name))
            self.host[name] = np.empty(shape, dtype=dtype)
            self.dev[name] = self.cuda.malloc(self.host[name].nbytes)
            self.context.set_tensor_address(name, self.dev[name].value)
            if self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
                self.input = name
            else:
                self.output = name
        self.size = self.host[self.input].shape[2]

    def infer(self, chw):
        inp = self.host[self.input]
        inp[0] = chw.astype(inp.dtype, copy=False)
        self.cuda.to_device(self.dev[self.input], inp)
        if not self.context.execute_async_v3(self.cuda.stream.value or 0):
            raise RuntimeError('execute_async_v3 failed')
        self.cuda.sync()
        out = self.host[self.output]
        self.cuda.to_host(out, self.dev[self.output])
        return out[0].astype(np.float32)

    def close(self):
        for ptr in self.dev.values():
            self.cuda.free(ptr)


class DeadChickenDetector(Node):
    def __init__(self):
        super().__init__('dead_chicken_detector')
        p = self.declare_parameter
        engine = p('engine', '/weights/best.engine').value
        self.conf = p('conf_threshold', 0.25).value
        self.iou = p('iou_threshold', 0.5).value
        self.class_names = list(p('class_names', ['dead_chicken']).value)
        self.stats_period = p('stats_period', 10.0).value

        self.model = TrtYolo(engine)
        # first inference is slow (lazy CUDA init): not during the first final approach
        self.model.infer(np.zeros((3, self.model.size, self.model.size), np.float32))
        self.det_pub = self.create_publisher(
            Detection2DArray, p('detections_topic', '/dead_chicken/detections_cam').value, 10)
        self.debug_pub = self.create_publisher(
            Image, p('debug_topic', '/dead_chicken/debug_image').value, 1)
        self.image_topic = p('image_topic', '/oak/rgb/image_raw').value
        self._image_sub = None
        self._n, self._t_sum, self._t_max = 0, 0.0, 0.0
        self._last_stats = time.monotonic()
        self.create_service(SetBool, '~/enable', self._on_enable)
        self.get_logger().info(f'Engine {engine} loaded, input {self.model.size}px, '
                               f'conf {self.conf}, iou {self.iou}')
        self._set_enabled(p('start_enabled', False).value)

    def _set_enabled(self, on):
        if on and self._image_sub is None:
            self._image_sub = self.create_subscription(
                Image, self.image_topic, self._on_image, qos_profile_sensor_data)
            self._n, self._t_sum, self._t_max = 0, 0.0, 0.0
            self._last_stats = time.monotonic()
        elif not on and self._image_sub is not None:
            self.destroy_subscription(self._image_sub)
            self._image_sub = None
        self.get_logger().info('enabled' if on else 'disabled (~/enable to start)')

    def _on_enable(self, request, response):
        self._set_enabled(request.data)
        response.success = True
        response.message = 'enabled' if request.data else 'disabled'
        return response

    def _letterbox(self, img):
        size = self.model.size
        h, w = img.shape[:2]
        r = min(size / h, size / w)
        nw, nh = round(w * r), round(h * r)
        px, py = (size - nw) // 2, (size - nh) // 2
        canvas = np.full((size, size, 3), 114, np.uint8)
        canvas[py:py + nh, px:px + nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
        chw = canvas[:, :, ::-1].transpose(2, 0, 1).astype(np.float32) / 255.0
        return chw, r, px, py

    def _decode(self, out, r, px, py, w, h):
        pred = out.T  # (anchors, 4 + classes)
        scores = pred[:, 4:]
        cls = scores.argmax(1)
        conf = scores[np.arange(len(cls)), cls]
        keep = conf >= self.conf
        if not keep.any():
            return []
        pred, cls, conf = pred[keep], cls[keep], conf[keep]
        x1 = np.clip((pred[:, 0] - pred[:, 2] / 2 - px) / r, 0, w)
        y1 = np.clip((pred[:, 1] - pred[:, 3] / 2 - py) / r, 0, h)
        x2 = np.clip((pred[:, 0] + pred[:, 2] / 2 - px) / r, 0, w)
        y2 = np.clip((pred[:, 1] + pred[:, 3] / 2 - py) / r, 0, h)
        boxes = np.stack([x1, y1, x2 - x1, y2 - y1], 1)
        idx = cv2.dnn.NMSBoxes(boxes.tolist(), conf.tolist(), self.conf, self.iou)
        return [(boxes[i], float(conf[i]), int(cls[i])) for i in np.array(idx).flatten()]

    def _on_image(self, msg):
        t0 = time.monotonic()
        try:
            img = image_to_bgr(msg)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        chw, r, px, py = self._letterbox(img)
        dets = self._decode(self.model.infer(chw), r, px, py, msg.width, msg.height)

        out = Detection2DArray(header=msg.header)
        for (x, y, bw, bh), score, c in dets:
            d = Detection2D(header=msg.header)
            d.bbox.center.position.x = float(x + bw / 2)
            d.bbox.center.position.y = float(y + bh / 2)
            d.bbox.size_x, d.bbox.size_y = float(bw), float(bh)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = self.class_names[c] if c < len(self.class_names) else str(c)
            hyp.hypothesis.score = score
            d.results.append(hyp)
            out.detections.append(d)
        self.det_pub.publish(out)

        if self.debug_pub.get_subscription_count() > 0:
            dbg = img.copy()
            for (x, y, bw, bh), score, _ in dets:
                cv2.rectangle(dbg, (int(x), int(y)), (int(x + bw), int(y + bh)), (0, 0, 255), 2)
                cv2.putText(dbg, f'{score:.2f}', (int(x), max(int(y) - 5, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            self.debug_pub.publish(bgr_to_image(dbg, msg.header))

        dt = time.monotonic() - t0
        self._n += 1
        self._t_sum += dt
        self._t_max = max(self._t_max, dt)
        now = time.monotonic()
        if now - self._last_stats >= self.stats_period:
            self.get_logger().info(
                f'{self._n / (now - self._last_stats):.1f} Hz, processing mean '
                f'{1000 * self._t_sum / self._n:.1f} ms, max {1000 * self._t_max:.1f} ms')
            self._n, self._t_sum, self._t_max = 0, 0.0, 0.0
            self._last_stats = now


def main(args=None):
    rclpy.init(args=args)
    node = DeadChickenDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.model.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
