#!/usr/bin/env python3
"""Visual servo final approach to a dead chicken (plan 6.4).

/final_approach action (ugv_interface/Behavior, command 'approach'):
  SEARCH    nothing seen at the start: turn in place search_step degrees at a time,
            stand still search_settle + search_dwell s after each step (sharp frame),
            up to search_max degrees; a step that does not turn -> back off (stuck).
  ALIGN     stop-and-go: turn in place on odometry by atan(column error / focal_px) minus
            turn_lead (odometry lag + coasting), wait for a frame captured search_settle s
            after the stop, repeat until the bbox centre column is within align_tolerance of
            u_target (u_target + u_target_slope * bbox bottom row, because an off-centre camera
            sees the jaw line at a distance-dependent column); after two overshoots (error sign
            flips) realign_threshold is accepted (the smallest turn is a few degrees).
  APPROACH  creep forward with heading correction from the column error, slower
            within slow_rows of v_stop; back to ALIGN above realign_threshold.
  BLIND     bbox bottom reached v_stop and aligned: drive straight on odometry until
            blind_distance from the pose where the first v_stop frame was captured (camera
            latency) (0 = none: the carcass stays visible until it is between the jaws).
  STUCK     no visual progress for stuck_time (ALIGN: column error not shrinking,
            APPROACH: bbox bottom not growing, by stuck_progress px): back off
            stuck_backoff m and start again with ALIGN; after stuck_retries FAIL.
            BLIND: no odometry progress for stuck_time -> FAIL.
  DONE / FAIL (reason logged).
Follows one target: the largest bbox at the start, then the nearest one to it.

/final_approach action, command 'verify' (after a pickup): reverse verify_distance
  straight at backoff_linear, then stand still search_settle + search_dwell s, counting
  detection messages (images captured after the start) with a bbox bottom >= verify_min_bottom.
  Succeeds with result true = pickup confirmed (fewer than verify_frames such messages),
  false = the target is still visible. Getting stuck only ends the reverse early.
Publishes straight to cmd_vel: call it only while Nav2 is idle.
Enables the detector (detector_enable_service, std_srvs/SetBool) for the action only.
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
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray

from ugv_interface.action import Behavior

PERIOD = 0.05  # s, control loop and cmd_vel rate (driver timeout is 0.5 s)
MIN_TURN = math.radians(0.5)  # smallest align turn request; the driver kick adds ~2 deg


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
        self.align_tolerance = p('align_tolerance', 30.0).value
        self.realign_threshold = p('realign_threshold', 60.0).value
        self.angular_gain = p('angular_gain', 0.002).value
        self.max_angular = p('max_angular', 0.3).value
        self.min_angular = p('min_angular', 0.15).value
        self.focal_px = p('focal_px', 1150.0).value
        self.turn_lead = math.radians(p('turn_lead', 2.0).value)
        self.max_linear = p('max_linear', 0.18).value
        self.slow_linear = p('slow_linear', 0.12).value
        self.slow_rows = p('slow_rows', 80.0).value
        self.heading_gain = p('heading_gain', 1.0).value
        self.heading_deadband = math.radians(p('heading_deadband', 3.0).value)
        self.max_jump = p('max_jump', 150.0).value
        self.lost_timeout = p('lost_timeout', 1.0).value
        self.lost_wait = p('lost_wait', 2.0).value
        self.timeout = p('timeout', 60.0).value
        self.max_distance = p('max_distance', 2.5).value
        self.stuck_time = p('stuck_time', 4.0).value
        self.stuck_progress = p('stuck_progress', 5.0).value
        self.stuck_retries = p('stuck_retries', 2).value
        self.stuck_backoff = p('stuck_backoff', 0.15).value
        self.backoff_linear = p('backoff_linear', 0.15).value
        self.search_max = p('search_max', 360.0).value
        self.search_step = p('search_step', 30.0).value
        self.search_angular = p('search_angular', 0.2).value
        self.search_settle = p('search_settle', 0.5).value
        self.search_dwell = p('search_dwell', 1.0).value
        self.verify_distance = p('verify_distance', 0.8).value
        self.verify_frames = p('verify_frames', 3).value
        self.verify_min_bottom = p('verify_min_bottom', 0.0).value
        self.detector_service = p('detector_enable_service', '/dead_chicken_detector/enable').value
        self.detector_wait = p('detector_wait', 5.0).value

        self._lock = threading.Lock()
        self._dets = []  # latest message: [(u, bottom, area)]
        self._dets_t = 0.0
        self._dets_stamp = 0.0  # image capture time (ROS clock)
        self._msgs = 0
        self._target = None  # (u, bottom)
        self._target_t = 0.0
        self._target_stamp = 0.0
        self._first_err = None
        self._busy = False
        self._handle = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._detector_cli = (self.create_client(SetBool, self.detector_service,
                                                 callback_group=ReentrantCallbackGroup())
                              if self.detector_service else None)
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
        stamp = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 or self._now()
        with self._lock:
            self._msgs += 1
            self._dets, self._dets_t, self._dets_stamp = dets, now, stamp
            if self._target is None or not dets:
                return
            u0, b0 = self._target
            u, b, _ = min(dets, key=lambda d: math.hypot(d[0] - u0, d[1] - b0))
            if math.hypot(u - u0, b - b0) <= self.max_jump:
                self._target, self._target_t, self._target_stamp = (u, b), now, stamp

    def _lock_target(self, since=0.0):
        """Largest bbox of a fresh message whose image was captured after since, or None."""
        with self._lock:
            if (self._dets and self._dets_stamp >= since
                    and time.monotonic() - self._dets_t <= self.lost_timeout):
                u, b, _ = max(self._dets, key=lambda d: d[2])
                self._target, self._target_t = (u, b), time.monotonic()
                self._target_stamp = self._dets_stamp
                return self._target
        return None

    def _tracked(self):
        """(u, bottom, age of the last match, its image stamp)."""
        with self._lock:
            u, b = self._target
            return u, b, time.monotonic() - self._target_t, self._target_stamp

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _pose(self, stamp=None):
        at = Time() if stamp is None else Time(seconds=stamp)
        try:
            t = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, at)
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    # ------------------------------------------------------------------ action

    def _on_goal(self, request):
        if self._busy or request.command.strip().lower() not in ('approach', 'verify'):
            return GoalResponse.REJECT
        self._busy = True
        return GoalResponse.ACCEPT

    def _execute(self, handle):
        self._handle = handle
        command = handle.request.command.strip().lower()
        t0 = time.monotonic()
        start = self._pose()
        self._first_err = None
        state, reason = 'FAIL', ''
        result = False
        try:
            if start is None:
                raise Failed(f'no TF {self.odom_frame} -> {self.base_frame}')
            if self._enable_detector(True):
                self._wait_detections(start)
                t0 = time.monotonic()
            if command == 'verify':
                result = not self._verify(start, t0)
            else:
                self._approach(start, t0)
                result = True
            state = 'DONE'
        except Canceled:
            state, reason = 'CANCELED', 'canceled'
        except Failed as e:
            reason = str(e)
        except Exception as e:
            reason = f'{type(e).__name__}: {e}'
        finally:
            self._stop()
            self._enable_detector(False)
            with self._lock:
                self._target = None
            self._busy = False
        pose = self._pose()
        dist = math.hypot(pose[0] - start[0], pose[1] - start[1]) if pose and start else float('nan')
        first_err = self._first_err
        if command == 'verify':
            summary = (f'verify {state}{": " + reason if reason else ""}'
                       f'{" | pickup " + ("confirmed" if result else "NOT confirmed") if state == "DONE" else ""}'
                       f' | {time.monotonic() - t0:.1f} s, {dist:.2f} m')
        else:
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
        return Behavior.Result(result=result)

    # ------------------------------------------------------------------ verify

    def _verify(self, start, t0):
        """Reverse verify_distance straight, then stand still; True if the target is still seen."""
        deadline = t0 + self.timeout
        since = self._now()
        seen, last_msg = 0, self._msgs

        def count():
            nonlocal seen, last_msg
            with self._lock:
                if (self._msgs != last_msg and self._dets_stamp >= since
                        and any(b >= self.verify_min_bottom for _, b, _ in self._dets)):
                    seen += 1
                last_msg = self._msgs

        x0, y0, yaw0 = start
        best, best_t = 0.0, time.monotonic()
        while True:
            self._tick(deadline, start)
            count()
            pose = self._pose()
            if pose is None:
                raise Failed('TF lost')
            along = (pose[0] - x0) * math.cos(yaw0) + (pose[1] - y0) * math.sin(yaw0)
            if along <= -self.verify_distance:
                break
            if along < best - 0.02:
                best, best_t = along, time.monotonic()
            elif time.monotonic() - best_t > self.stuck_time:
                self.get_logger().warn(f'verify: stuck after {abs(along):.2f} m, checking from here')
                break
            self._publish(-self.backoff_linear, 0.0)
        end = time.monotonic() + self.search_settle + self.search_dwell
        while time.monotonic() < end:
            self._tick(deadline, start)
            self._stop()
            count()
        self.get_logger().info(f'verify: target seen in {seen} detection messages '
                               f'(still there at >= {self.verify_frames})')
        return seen >= self.verify_frames

    # ----------------------------------------------------------------- servo

    def _approach(self, start, t0):
        deadline = t0 + self.timeout
        target = None
        while target is None:
            self._tick(deadline, start)
            target = self._lock_target()
            if target is None and time.monotonic() - t0 > self.lost_timeout + self.lost_wait:
                target = self._search(start)
                deadline = time.monotonic() + self.timeout
        self._first_err = target[0] - self._u_target(target[1])
        self.get_logger().info(f'target locked: column {target[0]:.0f}, bottom {target[1]:.0f}')
        # in-place turns drift the skid-steer odometry (~1 cm per align step): max_distance from here
        start = self._pose() or start

        aligning = True
        flips, last_err = 0, None  # ALIGN overshoots
        cross = None  # pose when the first frame with bottom >= v_stop was captured
        stucks = 0
        mode = None  # APPROACH progress reference: (best bottom, time of best)
        lost_stamp = None
        while True:
            self._tick(deadline, start)
            u, bottom, age, stamp = self._tracked()
            now = time.monotonic()
            if age > self.lost_timeout:
                self._stop()
                mode = None
                if cross is None and bottom >= self.v_stop:
                    # crossed v_stop while coasting in an ALIGN turn (bag 2026-12-11)
                    cross = self._pose(stamp) or self._pose()
                if cross is not None and self.blind_distance > 0.0:
                    # coasted past v_stop: the target left the image at the bottom edge
                    self.get_logger().warn(f'target lost after v_stop (last bottom {bottom:.0f}, '
                                           f'column error {u - self._u_target(bottom):.0f} px): '
                                           f'blind from the v_stop frame')
                    self._blind(start, deadline, cross)
                    return
                if lost_stamp is None:
                    lost_stamp = self._now()
                # stopped and sharp again: take the largest bbox if the old one is not matched
                if self._lock_target(lost_stamp + self.search_settle) is not None:
                    self.get_logger().warn('target lost, re-locked on the largest detection')
                elif age > self.lost_timeout + self.lost_wait:
                    raise Failed(f'detection lost for {age:.1f} s')
                continue
            lost_stamp = None
            err = u - self._u_target(bottom)
            tol = self.align_tolerance if flips < 2 else self.realign_threshold
            if bottom >= self.v_stop:
                if cross is None:
                    cross = self._pose(stamp) or self._pose()
                if abs(err) <= tol:
                    break
                aligning = True  # the blind segment cannot correct the heading any more
            elif aligning and abs(err) <= tol:
                aligning, flips, last_err = False, 0, None
            elif not aligning and abs(err) > self.realign_threshold:
                aligning = True

            if aligning:
                mode = None
                if last_err is not None and err * last_err < 0:
                    flips += 1
                last_err = err
                if self._align_step(err, start, deadline):
                    continue
                phase = 'ALIGN'
            elif mode is None or bottom >= mode[0] + self.stuck_progress:
                mode = (bottom, now)
                phase = None
            else:
                phase = 'APPROACH' if now - mode[1] > self.stuck_time else None
            if phase is not None:
                stucks += 1
                if stucks > self.stuck_retries:
                    raise Failed(f'stuck in {phase} ({self.stuck_retries} back-offs did not help)')
                self.get_logger().warn(
                    f'stuck in {phase} (column error {err:.0f} px, bottom {bottom:.0f}): '
                    f'backing off {self.stuck_backoff} m, retry {stucks}/{self.stuck_retries}')
                self._back_off(start, deadline)
                aligning, mode, cross, flips, last_err = True, None, None, 0, None
                continue

            v = self.slow_linear if bottom >= self.v_stop - self.slow_rows else self.max_linear
            # any nonzero w gets the driver's stiction offset at creep speed: zig-zag
            w = 0.0 if abs(err) <= self.align_tolerance else clamp(-self.angular_gain * err,
                                                                   self.max_angular)
            self._publish(v, w)

        self.get_logger().info(f'v_stop reached (bottom {bottom:.0f}, column error '
                               f'{u - self._u_target(bottom):.0f} px, tolerance {tol:.0f} px)')
        if self.blind_distance > 0.0:
            self._blind(start, deadline, cross)

    def _blind(self, start, deadline, ref):
        """Straight on odometry from ref (x, y), holding the heading at the start of the segment."""
        here = self._pose()
        if here is None:
            raise Failed('TF lost')
        x0, y0 = (ref or here)[:2]
        yaw0 = here[2]
        along = (here[0] - x0) * math.cos(yaw0) + (here[1] - y0) * math.sin(yaw0)
        self.get_logger().info(f'blind: {along:.2f} of {self.blind_distance:.2f} m already '
                               f'covered since the v_stop frame')
        best, best_t = along, time.monotonic()
        while True:
            self._tick(deadline, start)
            pose = self._pose()
            if pose is None:
                raise Failed('TF lost')
            x, y, yaw = pose
            along = (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)
            if along >= self.blind_distance:
                return
            if along >= best + 0.02:
                best, best_t = along, time.monotonic()
            elif time.monotonic() - best_t > self.stuck_time:
                raise Failed(f'stuck in BLIND after {along:.2f} m')
            yaw_err = math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0))
            w = 0.0 if abs(yaw_err) <= self.heading_deadband else -self.heading_gain * yaw_err
            self._publish(self.slow_linear, clamp(w, self.max_angular))

    def _align_step(self, err, start, deadline):
        """Turn by the column error on odometry, then stand still until a sharp frame matches.

        Returns False if the robot did not turn (stuck)."""
        angle = -math.atan2(err, self.focal_px)
        turn = math.copysign(max(abs(angle) - self.turn_lead, MIN_TURN), angle)
        speed = max(self.min_angular, min(self.max_angular, self.angular_gain * abs(err)))
        moved = self._turn(turn, start, deadline, speed)
        stopped = self._now()
        self.get_logger().info(f'ALIGN: column error {err:.0f} px, turn {math.degrees(turn):.1f} '
                               f'deg, odometry {math.degrees(moved):.1f} deg at the stop')
        with self._lock:
            u, b = self._target
            # expected column after the turn and the coasting
            self._target = (u + (moved + math.copysign(self.turn_lead, turn)) * self.focal_px, b)
        t = time.monotonic()
        while time.monotonic() - t < self.search_settle + self.lost_wait:
            with self._lock:
                if self._target_stamp >= stopped + self.search_settle:
                    break
            if self._lock_target(stopped + self.search_settle) is not None:
                self.get_logger().warn('ALIGN: target beyond max_jump after the turn, '
                                       're-locked on the largest detection')
                break
            self._tick(deadline, start)
            self._stop()
        return abs(moved) >= abs(turn) / 2

    def _search(self, start):
        """Stop-and-go turn until a detection; bounded by search_max, not by timeout."""
        if self.search_max <= 0.0:
            raise Failed('no detection')
        self.get_logger().info(f'no detection: searching up to {self.search_max:.0f} deg '
                               f'in {self.search_step:.0f} deg steps')
        deadline = math.inf
        step = math.radians(self.search_step)
        turned, stucks = 0.0, 0
        while turned < math.radians(self.search_max) - 0.01:
            moved = self._turn(step, start, deadline, self.search_angular)
            turned += abs(moved)
            if abs(moved) < step / 2:
                stucks += 1
                if stucks > self.stuck_retries:
                    raise Failed(f'stuck while searching ({self.stuck_retries} back-offs did not help)')
                self.get_logger().warn(f'search: turned only {math.degrees(moved):.0f} deg, '
                                       f'backing off {self.stuck_backoff} m')
                self._back_off(start, deadline)
            since = self._now() + self.search_settle
            t = time.monotonic()
            msgs = self._msgs
            while time.monotonic() - t < self.search_settle + self.search_dwell:
                self._tick(deadline, start)
                self._stop()
                target = self._lock_target(since)
                if target is not None:
                    self.get_logger().info(f'search: found after {math.degrees(turned):.0f} deg')
                    return target
            self.get_logger().info(f'search: {math.degrees(turned):.0f} deg, nothing in '
                                   f'{self._msgs - msgs} detection messages')
        raise Failed(f'no detection after a {math.degrees(turned):.0f} deg search')

    def _turn(self, angle, start, deadline, speed):
        """Turn in place by angle on odometry yaw; time-limited, returns the angle turned."""
        pose = self._pose()
        if pose is None:
            raise Failed('TF lost')
        prev, turned = pose[2], 0.0
        end = time.monotonic() + abs(angle) / speed + self.stuck_time
        while abs(turned) < abs(angle) and time.monotonic() < end:
            self._tick(deadline, start)
            pose = self._pose()
            if pose is None:
                raise Failed('TF lost')
            turned += math.atan2(math.sin(pose[2] - prev), math.cos(pose[2] - prev))
            prev = pose[2]
            self._publish(0.0, math.copysign(speed, angle))
        self._stop()
        return turned

    def _back_off(self, start, deadline):
        """Reverse stuck_backoff m straight on odometry; time-limited, it may be stuck too."""
        self._stop()
        here = self._pose()
        if here is None:
            raise Failed('TF lost')
        x0, y0, yaw0 = here
        end = time.monotonic() + self.stuck_backoff / max(self.backoff_linear, 0.02) + 2.0
        while time.monotonic() < end:
            self._tick(deadline, start)
            pose = self._pose()
            if pose is None:
                raise Failed('TF lost')
            if (pose[0] - x0) * math.cos(yaw0) + (pose[1] - y0) * math.sin(yaw0) <= -self.stuck_backoff:
                break
            self._publish(-self.backoff_linear, 0.0)
        self._stop()
        self._hold(0.5, start, deadline)

    def _hold(self, duration, start, deadline):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self._tick(deadline, start)
            self._stop()

    # ----------------------------------------------------------------- helpers

    def _enable_detector(self, on):
        """False if there is no detector service (e.g. apriltag_detector publishes always)."""
        if self._detector_cli is None:
            return False
        if not self._detector_cli.wait_for_service(timeout_sec=1.0 if on else 0.0):
            if on:
                self.get_logger().warn(f'{self.detector_service} not available, '
                                       f'using the detections as they come')
            return False
        self._detector_cli.call_async(SetBool.Request(data=on))
        return True

    def _wait_detections(self, start):
        msgs, end = self._msgs, time.monotonic() + self.detector_wait
        while self._msgs == msgs:
            if time.monotonic() > end:
                raise Failed(f'no detection message {self.detector_wait} s after enabling the detector')
            self._tick(math.inf, start)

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
