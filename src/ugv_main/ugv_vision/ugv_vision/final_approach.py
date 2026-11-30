#!/usr/bin/env python3
"""Visual servo final approach to a dead chicken (plan 6.4).

/final_approach action (ugv_interface/Behavior, command 'approach'):
  ALIGN     turn in place until the bbox centre column is within align_tolerance
            of u_target (u_target + u_target_slope * bbox bottom row, because an
            off-centre camera sees the jaw line at a distance-dependent column).
  APPROACH  creep forward with heading correction from the column error, slower
            within slow_rows of v_stop; back to ALIGN above realign_threshold.
  BLIND     bbox bottom reached v_stop: drive blind_distance straight on odometry
            (0 = none: the carcass stays visible until it is between the jaws).
  DONE / FAIL (reason logged).
Follows one target: the largest bbox at the start, then the nearest one to it.
Publishes straight to cmd_vel: call it only while Nav2 is idle.
"""
import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray

from ugv_interface.action import Behavior

PERIOD = 0.05  # s, control loop and cmd_vel rate (driver timeout is 0.5 s)


class Canceled(Exception):
    pass


class Failed(Exception):
    pass


def clamp(x, lim):
    return max(-lim, min(lim, x))


class FinalApproach(Node):
    def __init__(self):
        super().__init__('final_approach')
        p = self.declare_parameter
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('robot_base_frame', 'base_footprint').value
        self.u_target = p('u_target', 640.0).value
        self.u_target_slope = p('u_target_slope', 0.0).value
        self.v_stop = p('v_stop', 680.0).value
        self.blind_distance = p('blind_distance', 0.0).value
        self.align_tolerance = p('align_tolerance', 20.0).value
        self.realign_threshold = p('realign_threshold', 60.0).value
        self.angular_gain = p('angular_gain', 0.002).value
        self.max_angular = p('max_angular', 0.2).value
        self.max_linear = p('max_linear', 0.15).value
        self.slow_linear = p('slow_linear', 0.12).value
        self.slow_rows = p('slow_rows', 80.0).value
        self.heading_gain = p('heading_gain', 1.0).value
        self.max_jump = p('max_jump', 150.0).value
        self.lost_timeout = p('lost_timeout', 1.0).value
        self.lost_wait = p('lost_wait', 2.0).value
        self.timeout = p('timeout', 60.0).value
        self.max_distance = p('max_distance', 2.5).value

        self._lock = threading.Lock()
        self._dets = []  # latest message: [(u, bottom, area)]
        self._dets_t = 0.0
        self._target = None  # (u, bottom)
        self._target_t = 0.0
        self._busy = False
        self._handle = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(
            Detection2DArray, p('detections_topic', '/dead_chicken/detections_cam').value,
            self._on_detections, 10)
        ActionServer(self, Behavior, p('action_name', '/final_approach').value,
                     execute_callback=self._execute, goal_callback=self._on_goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=ReentrantCallbackGroup())
        self.get_logger().info(
            f'Final approach ready (u_target {self.u_target}, v_stop {self.v_stop}, '
            f'blind {self.blind_distance} m, {self.max_linear} m/s, {self.max_angular} rad/s)')

    # ------------------------------------------------------------------ inputs

    def _on_detections(self, msg):
        dets = [(d.bbox.center.position.x, d.bbox.center.position.y + d.bbox.size_y / 2,
                 d.bbox.size_x * d.bbox.size_y) for d in msg.detections]
        now = time.monotonic()
        with self._lock:
            self._dets, self._dets_t = dets, now
            if self._target is None or not dets:
                return
            u0, b0 = self._target
            u, b, _ = min(dets, key=lambda d: math.hypot(d[0] - u0, d[1] - b0))
            if math.hypot(u - u0, b - b0) <= self.max_jump:
                self._target, self._target_t = (u, b), now

    def _lock_target(self):
        """Largest bbox of a fresh message, or None."""
        with self._lock:
            if self._dets and time.monotonic() - self._dets_t <= self.lost_timeout:
                u, b, _ = max(self._dets, key=lambda d: d[2])
                self._target, self._target_t = (u, b), time.monotonic()
                return self._target
        return None

    def _tracked(self):
        """(u, bottom, age of the last match)."""
        with self._lock:
            u, b = self._target
            return u, b, time.monotonic() - self._target_t

    def _pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    # ------------------------------------------------------------------ action

    def _on_goal(self, request):
        if self._busy or request.command.strip().lower() != 'approach':
            return GoalResponse.REJECT
        self._busy = True
        return GoalResponse.ACCEPT

    def _execute(self, handle):
        self._handle = handle
        t0 = time.monotonic()
        start = self._pose()
        first_err = None
        state, reason = 'FAIL', ''
        try:
            if start is None:
                raise Failed(f'no TF {self.odom_frame} -> {self.base_frame}')
            first_err = self._approach(start, t0)
            state = 'DONE'
        except Canceled:
            state, reason = 'CANCELED', 'canceled'
        except Failed as e:
            reason = str(e)
        except Exception as e:
            reason = f'{type(e).__name__}: {e}'
        finally:
            self._stop()
            with self._lock:
                self._target = None
            self._busy = False
        pose = self._pose()
        dist = math.hypot(pose[0] - start[0], pose[1] - start[1]) if pose and start else float('nan')
        summary = (f'final_approach {state}{": " + reason if reason else ""} | start column '
                   f'error {first_err if first_err is None else round(first_err)} px, '
                   f'{time.monotonic() - t0:.1f} s, {dist:.2f} m')
        if state == 'DONE':
            self.get_logger().info(summary)
        else:
            self.get_logger().error(summary)
        if state == 'CANCELED':
            handle.canceled()
        elif state == 'DONE':
            handle.succeed()
        else:
            handle.abort()
        return Behavior.Result(result=state == 'DONE')

    # ----------------------------------------------------------------- servo

    def _approach(self, start, t0):
        deadline = t0 + self.timeout
        target = None
        while target is None:
            self._tick(deadline, start)
            target = self._lock_target()
            if target is None and time.monotonic() - t0 > self.lost_timeout + self.lost_wait:
                raise Failed('no detection')
        first_err = target[0] - self._u_target(target[1])
        self.get_logger().info(f'target locked: column {target[0]:.0f}, bottom {target[1]:.0f}')

        aligning = True
        while True:
            self._tick(deadline, start)
            u, bottom, age = self._tracked()
            if age > self.lost_timeout:
                self._stop()
                if age > self.lost_timeout + self.lost_wait:
                    raise Failed(f'detection lost for {age:.1f} s')
                continue
            if bottom >= self.v_stop:
                break
            err = u - self._u_target(bottom)
            if aligning and abs(err) <= self.align_tolerance:
                aligning = False
            elif not aligning and abs(err) > self.realign_threshold:
                aligning = True
            w = clamp(-self.angular_gain * err, self.max_angular)
            if aligning:
                v = 0.0
            elif bottom >= self.v_stop - self.slow_rows:
                v = self.slow_linear
            else:
                v = self.max_linear
            self._publish(v, w)

        self.get_logger().info(f'v_stop reached (bottom {bottom:.0f}, column error '
                               f'{u - self._u_target(bottom):.0f} px)')
        if self.blind_distance > 0.0:
            self._blind(start, deadline)
        return first_err

    def _blind(self, start, deadline):
        """Straight on odometry, holding the heading at the start of the segment."""
        here = self._pose()
        if here is None:
            raise Failed('TF lost')
        x0, y0, yaw0 = here
        while True:
            self._tick(deadline, start)
            pose = self._pose()
            if pose is None:
                raise Failed('TF lost')
            x, y, yaw = pose
            if (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0) >= self.blind_distance:
                return
            yaw_err = math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0))
            self._publish(self.slow_linear, clamp(-self.heading_gain * yaw_err, self.max_angular))

    # ----------------------------------------------------------------- helpers

    def _u_target(self, bottom):
        return self.u_target + self.u_target_slope * bottom

    def _tick(self, deadline, start):
        time.sleep(PERIOD)
        if self._handle.is_cancel_requested or not rclpy.ok():
            raise Canceled()
        if time.monotonic() > deadline:
            raise Failed('timeout')
        pose = self._pose()
        if pose is not None and math.hypot(pose[0] - start[0], pose[1] - start[1]) > self.max_distance:
            raise Failed(f'max_distance {self.max_distance} m exceeded')

    def _publish(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def _stop(self):
        self._publish(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = FinalApproach()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
