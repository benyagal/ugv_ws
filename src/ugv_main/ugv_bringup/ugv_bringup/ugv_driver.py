#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Float32, Float32MultiArray
import subprocess
import time

from Rosmaster_Lib import Rosmaster

# Must match ugv_bringup.py's car_type/port - see
# /memories/repo/rosmaster_motor_controller.md for the investigation behind
# these values.
CAR_TYPE = 4
SERIAL_PORT = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'

# CUSTOM CLOSED-LOOP SPEED CONTROL (2026-09-15) - replaces set_car_motion().
# The firmware's own speed PID was found to be fundamentally broken for our
# motors: any commanded speed from ~0.06 to 2.0 m/s saturates to the SAME
# fixed real speed, and retuning its gains via set_pid_param() only produced
# either no motion (weak gain) or violent oscillation (stronger gain) - its
# encoder-feedback scaling uses wheel/encoder constants hardcoded for
# Yahboom's own motor, which don't match ours. Full investigation and all
# calibration data in /memories/repo/rosmaster_motor_controller.md.
#
# Raw PWM (set_motor(), which bypasses the firmware's encoder/PID loop
# entirely) instead gives a smooth, monotonic, stable real-speed response for
# both linear and angular motion - so we drive the motors with set_motor()
# and close our own feedforward+PI speed loop here in Python, using
# get_motion_data() (still computed by the firmware from real encoder counts,
# just with a roughly constant scale error) as feedback.
CONTROL_PERIOD = 0.1  # seconds (10 Hz) - matches the rate validated during calibration
CMD_VEL_TIMEOUT = 0.5  # seconds - stop the motors if no cmd_vel arrives within this
# Drop to open-loop feedforward if ugv_bringup stops publishing motion_raw:
# holding the last (stale) measurement would wind the PI loops up against a
# frozen error, but cutting the motors dead would also make a transient
# publisher stall on the Jetson look like an emergency stop mid-drive.
MOTION_FEEDBACK_TIMEOUT = 0.5  # seconds

# get_motion_data() overreports real speed by a roughly constant factor,
# found from repeated real-distance/rotation measurements across a wide
# speed range (see memory file). Linear and angular have DIFFERENT factors
# since the firmware computes them from different, separately-wrong
# hardcoded constants (wheel circumference/pulses-per-rev vs. wheelbase).
LINEAR_TELEMETRY_CORRECTION = 0.82
ANGULAR_TELEMETRY_CORRECTION = 0.65

# Feedforward: duty (0-100) needed for a given |target speed|, fitted from
# real-world calibration runs (tune_motor_pid.py --raw / --raw --spin,
# 2026-09-15 - see memory file for the raw data points behind this fit).
LINEAR_FF_SLOPE = 107.2   # duty per m/s
LINEAR_FF_OFFSET = 18.6   # duty needed to overcome stiction/deadband
ANGULAR_FF_SLOPE = 25.8   # duty per rad/s
ANGULAR_FF_OFFSET = 29.9  # duty needed to overcome stiction/deadband

# Extra duty applied ONLY while an axis is still stalled. The front-right
# wheel needs ~40-45 duty to break static friction (2026-09-15 test), more
# than the fitted offset alone gives at low targets. This used to be folded
# into ANGULAR_FF_OFFSET (raised 29.9 -> 38.0), but that is a PERMANENT +8.1
# duty (~+0.31 rad/s real) bias on every nonzero angular command: the PI trim
# needs ~2s of uninterrupted error to integrate it away, so long calibration
# spins looked fine while short commands (Nav2 heading corrections, teleop
# taps) over-rotated by ~0.3 rad/s every single time. Applying it as a kick
# that disappears as soon as the axis actually moves keeps the stiction fix
# without the steady-state bias.
ANGULAR_BREAKAWAY_BOOST = 8.1    # duty
ANGULAR_BREAKAWAY_SPEED = 0.05   # rad/s - below this the axis counts as stalled

# Offset + boost are in-place stiction fixes; with wheels already rolling they gave
# ~3x the commanded yaw rate (farm bag 2026-10-27: zig-zag), so fade them out.
ANGULAR_FF_OFFSET_FADE_SPEED = 0.1  # m/s - linear speed at which they reach zero

# NOTE (2026-09-22): during an in-place turn only the forward-commanded side
# spins; the backward-commanded side stays put and the chassis pivots around
# it. Two attempts at a per-side "reverse breakaway" duty kick (first gated on
# commanded duty, then on real per-side encoder speed) both failed to change
# it, and were reverted. The closed loop has no incentive to push harder:
# pivoting already produces the commanded angular velocity, so measured_angular
# hits target and the controller is satisfied. Odometry stays self-consistent
# either way (base_node_ekf derives both dth and dxy from the same per-side
# wheel distances), so this is a drivetrain-torque/tyre-scrub property rather
# than a control bug. Revisit only with a mechanical fix.

# PI trim gains (correct the feedforward's residual error) - kept modest
# since this loop runs in plain Python at CONTROL_PERIOD, not in firmware.
LINEAR_KP = 40.0
LINEAR_KI = 20.0
ANGULAR_KP = 15.0
ANGULAR_KI = 15.0  # raised from 8.0 to correct residual undershoot faster

DUTY_LIMIT = 100.0

# GYRO ANGULAR FEEDBACK (2026-10-02): the encoder-derived angular speed only
# sees wheel-speed difference, so on uneven ground a slipping or lifted wheel
# looks like rotation and the loop stops pushing. imu/data_raw (bias- and
# flip-corrected in ugv_bringup) measures the chassis' real yaw rate instead.
# Falls back to the encoder value whenever the IMU is stale (e.g. during
# ugv_bringup's ~80s startup gyro calibration).
IMU_FEEDBACK_TIMEOUT = 0.3  # seconds
# A wrong gyro sign would turn the loop into positive feedback (full-duty
# spin), so gyro feedback is disabled if it keeps disagreeing with encoders.
SIGN_CHECK_MIN_SPEED = 0.2  # rad/s - both sources must exceed this to compare
SIGN_CHECK_CYCLES = 10      # consecutive control cycles (~1s)

# STALL DETECTION (2026-10-02): turning commanded, angular duty near the limit,
# but the chassis is not rotating for STALL_TIME -> stop the motors instead of
# grinding them. Cleared by a zero / opposite-sign angular command, cmd_vel
# timeout, or after STALL_HOLD_TIME (site bag 2026-11-11: Nav2 kept the same
# turn command for 40s and the robot never retried).
STALL_DUTY_FRACTION = 0.9    # |duty_ang| >= this * DUTY_LIMIT counts as saturated
STALL_SPEED_FRACTION = 0.25  # measured below this fraction of target = not rotating
STALL_MIN_TARGET = 0.1       # rad/s - ignore tiny angular targets
STALL_TIME = 2.0             # seconds
STALL_HOLD_TIME = 5.0        # seconds motors stay off before retrying

# ARC PIVOT: an arc (linear + angular) that does not turn the chassis is
# driven as an in-place turn (linear dropped) until the planner stops asking
# for that turn (|w| below STALL_MIN_TARGET or sign flip), i.e. the heading
# is right and the robot then starts off straight. Stall detection only runs
# on in-place turns, so it fires only if pivoting fails too.
ARC_STUCK_FRACTION = 0.25    # measured below this fraction of target = arc not turning
ARC_STUCK_TIME = 1.0         # seconds

LOW_BATTERY_VOLTAGE = 9.0
LOW_BATTERY_WARN_INTERVAL = 30.0  # seconds
LOW_BATTERY_SOUND = '/home/ws/ugv_ws/src/ugv_main/ugv_bringup/ugv_bringup/low_battery.wav'

# Charger contact = resting voltage jumps by CHARGE_RISE (same as dock_server charge_rise);
# a nearly full battery jumps less and is not detected.
CHARGE_RISE = 0.3          # V
CHARGE_HOLD = 1.0          # s, rise / drop must last this long
CHARGE_START_DELAY = 30.0  # s, the charger starts charging this long after contact
REST_SETTLE = 5.0          # s after the last drive command before the voltage counts as resting
CHARGING_SOUND = '/home/ws/ugv_ws/src/ugv_main/ugv_bringup/ugv_bringup/charging.wav'
# USB speaker by ALSA card name: its card index changes between boots (was 3, now 0).
SOUND_DEVICE = 'plughw:CARD=Device,DEV=0'
# Rosmaster board buzzer; distinct from the firmware's continuous low-battery beeping.
CHARGE_BEEP_COUNT = 2
CHARGE_BEEP_MS = 100
CHARGE_BEEP_PERIOD = 0.3   # s


class SpeedPIController:
    """Feedforward + PI trim controller for one motion axis (linear or
    angular), producing a signed duty value in [-DUTY_LIMIT, DUTY_LIMIT].

    The feedforward term does most of the work (it's a fit of duty vs. real
    measured speed from real hardware tests), the PI term only trims the
    residual error - this keeps the loop well-behaved without needing large,
    windup-prone gains.
    """

    def __init__(self, ff_slope, ff_offset, kp, ki, breakaway_boost=0.0, breakaway_speed=0.0):
        self.ff_slope = ff_slope
        self.ff_offset = ff_offset
        self.kp = kp
        self.ki = ki
        self.breakaway_boost = breakaway_boost
        self.breakaway_speed = breakaway_speed
        self.integral = 0.0

    def reset(self):
        self.integral = 0.0

    def update(self, target, measured, dt, closed_loop=True, offset_scale=1.0, limit=DUTY_LIMIT):
        if not closed_loop:
            # Pure feedforward: it is a fit of real measured hardware data, so
            # the robot still tracks the commanded speed reasonably well - it
            # just loses the residual trim.
            self.reset()
            measured = target

        if target == 0.0:
            # No feedforward (its stiction offset has no meaningful sign at
            # zero target), but the PI trim below KEEPS RUNNING so the axis is
            # actively held at zero. This is what makes a straight drive stay
            # straight despite the chassis' mechanical left/right asymmetry -
            # returning 0 here instead left the angular loop open whenever
            # angular.z was 0, i.e. during every straight drive.
            feedforward = 0.0
        else:
            sign = 1.0 if target > 0 else -1.0
            feedforward = sign * (self.ff_slope * abs(target) + self.ff_offset * offset_scale)
            if self.breakaway_speed > 0.0 and abs(measured) < self.breakaway_speed:
                # Faded out linearly rather than switched off at the
                # threshold: a hard step made the axis creep just past
                # breakaway_speed, lose the boost, stall, regain it, and so
                # on - a stall/kick limit cycle that feels weak and never
                # completes a turn.
                stall = 1.0 - abs(measured) / self.breakaway_speed
                feedforward += sign * self.breakaway_boost * stall * offset_scale

        error = target - measured
        proposed_integral = self.integral + error * dt
        output = feedforward + self.kp * error + self.ki * proposed_integral

        # Anti-windup: only keep the integral update if it doesn't push the
        # output past the duty limit (clamped conditional integration).
        if -limit <= output <= limit:
            self.integral = proposed_integral
        return max(-limit, min(limit, output))


class UgvDriver(Node):
    def __init__(self, name):
        super().__init__(name)
        self.car = Rosmaster(car_type=CAR_TYPE, com=SERIAL_PORT)
        # Deliberately NO create_receive_threading() here: this node is
        # write-only on the serial port. Rosmaster_Lib's receive thread reads
        # the tty one byte at a time, so running one here as well as in
        # ugv_bringup would split every incoming frame randomly between the
        # two processes and leave both with mostly checksum-failed packets.
        # Speed feedback comes from ugv_bringup's motion_raw topic instead.

        # Only log the "not implemented" servo/LED warnings once each,
        # instead of spamming on every message.
        self._warned_joint_states = False
        self._warned_led_ctrl = False

        # Custom closed-loop speed control state (see constants above).
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.measured_linear = 0.0
        self.encoder_angular = 0.0
        self.gyro_angular = 0.0
        self.last_cmd_vel_time = time.monotonic()
        self.last_motion_time = time.monotonic()
        self.last_imu_time = 0.0
        self._last_control_time = time.monotonic()

        self.use_gyro = self.declare_parameter('use_gyro_angular_feedback', True).value
        self.stall_detection = self.declare_parameter('stall_detection', True).value
        self.arc_pivot = self.declare_parameter('arc_pivot', True).value
        self._imu_sum = 0.0
        self._imu_count = 0
        self._gyro_active = False
        self._sign_mismatch = 0
        self._stall_since = None
        self._stalled_sign = 0.0
        self._stalled_at = 0.0
        self._arc_stuck_since = None
        self._pivot_sign = 0.0
        self._last_battery_warn = -LOW_BATTERY_WARN_INTERVAL
        self._last_drive_time = time.monotonic()
        self._rest_voltage = None
        self._rise_since = None
        self._contact_since = None
        self._contact_max = 0.0
        self._drop_since = None
        self._charge_announced = False
        self._beeps_left = 0
        self._beep_timer = None

        self.linear_ctrl = SpeedPIController(LINEAR_FF_SLOPE, LINEAR_FF_OFFSET, LINEAR_KP, LINEAR_KI)
        self.angular_ctrl = SpeedPIController(
            ANGULAR_FF_SLOPE, ANGULAR_FF_OFFSET, ANGULAR_KP, ANGULAR_KI,
            breakaway_boost=ANGULAR_BREAKAWAY_BOOST,
            breakaway_speed=ANGULAR_BREAKAWAY_SPEED,
        )
        self.control_timer = self.create_timer(CONTROL_PERIOD, self.control_loop)

        # Subscribe to velocity commands (cmd_vel topic)
        self.cmd_vel_sub_ = self.create_subscription(Twist, "cmd_vel", self.cmd_vel_callback, 10)

        # Board speed telemetry, republished by ugv_bringup (sole serial reader)
        self.motion_sub_ = self.create_subscription(Twist, "motion_raw", self.motion_raw_callback, 10)

        self.imu_sub_ = self.create_subscription(Imu, "imu/data_raw", self.imu_callback, 50)

        # Subscribe to joint states (ugv/joint_states topic)
        self.joint_states_sub = self.create_subscription(JointState, 'ugv/joint_states', self.joint_states_callback, 10)

        # Subscribe to LED control data (ugv/led_ctrl topic)
        self.led_ctrl_sub = self.create_subscription(Float32MultiArray, 'ugv/led_ctrl', self.led_ctrl_callback, 10)

        # Subscribe to voltage data (voltage topic)
        self.voltage_sub = self.create_subscription(Float32, 'voltage', self.voltage_callback, 10)

        # Latched for oled_display, which may start after the last change.
        self.charging_pub = self.create_publisher(
            Bool, 'charging', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.charging_pub.publish(Bool(data=False))

        # data: target_lin, target_ang, measured_lin, measured_ang, gyro_feedback,
        # duty_lin, duty_ang, left_duty, right_duty, pivoting, stall_hold
        self.debug_pub = self.create_publisher(Float32MultiArray, 'drive_debug', 10)

    # Callback for processing velocity commands - just records the latest
    # target; the actual motor control happens in control_loop() below.
    def cmd_vel_callback(self, msg):
        # target_linear positive = forward (physical direction was found
        # reversed vs. cmd_vel intent, confirmed empirically 2026-09-11 - the
        # inversion is applied once, in control_loop()'s left/right mixing,
        # NOT here too - doing it in both places would cancel out).
        # target_angular sign flip REMOVED (2026-09-17) - it was inverting
        # left/right turns vs. cmd_vel intent (confirmed via teleop testing).
        self.target_linear = msg.linear.x
        self.target_angular = msg.angular.z
        self.last_cmd_vel_time = time.monotonic()
        if msg.linear.x != 0.0 or msg.angular.z != 0.0:
            self._last_drive_time = self.last_cmd_vel_time

    def motion_raw_callback(self, msg):
        self.measured_linear = msg.linear.x * LINEAR_TELEMETRY_CORRECTION
        self.encoder_angular = msg.angular.z * ANGULAR_TELEMETRY_CORRECTION
        self.last_motion_time = time.monotonic()

    # Averaged per control cycle (IMU ~25 Hz vs. 10 Hz loop) to damp vibration.
    def imu_callback(self, msg):
        self._imu_sum += msg.angular_velocity.z
        self._imu_count += 1
        self.last_imu_time = time.monotonic()

    def angular_feedback(self, now, encoder_fresh):
        if self._imu_count:
            self.gyro_angular = self._imu_sum / self._imu_count
            self._imu_sum = 0.0
            self._imu_count = 0

        gyro_fresh = self.use_gyro and now - self.last_imu_time <= IMU_FEEDBACK_TIMEOUT

        if gyro_fresh and encoder_fresh:
            if (abs(self.gyro_angular) > SIGN_CHECK_MIN_SPEED
                    and abs(self.encoder_angular) > SIGN_CHECK_MIN_SPEED
                    and self.gyro_angular * self.encoder_angular < 0.0):
                self._sign_mismatch += 1
            else:
                self._sign_mismatch = 0
            if self._sign_mismatch >= SIGN_CHECK_CYCLES:
                self.use_gyro = False
                gyro_fresh = False
                self.angular_ctrl.reset()
                self.get_logger().error(
                    f"Gyro yaw rate ({self.gyro_angular:+.2f}) keeps opposing encoder "
                    f"({self.encoder_angular:+.2f}) - gyro angular feedback DISABLED, "
                    "using encoders. Check the IMU flip/sign in ugv_bringup."
                )

        if gyro_fresh != self._gyro_active:
            self._gyro_active = gyro_fresh
            self.angular_ctrl.reset()
            if gyro_fresh:
                self.get_logger().info("Angular feedback: gyro (imu/data_raw)")
            elif self.use_gyro:
                self.get_logger().warn("imu/data_raw stale - angular feedback: encoders")

        if gyro_fresh:
            return self.gyro_angular, True
        return self.encoder_angular, encoder_fresh

    # Runs at CONTROL_PERIOD regardless of cmd_vel message rate: reads real
    # measured speed from get_motion_data(), runs the two feedforward+PI
    # loops, mixes them into left/right duty and sends it via set_motor()
    # (bypasses the firmware's own broken speed PID - see constants above).
    def control_loop(self):
        now = time.monotonic()
        dt = now - self._last_control_time
        self._last_control_time = now
        if dt <= 0:
            return

        if now - self.last_cmd_vel_time > CMD_VEL_TIMEOUT:
            self.target_linear = 0.0
            self.target_angular = 0.0

        closed_loop = now - self.last_motion_time <= MOTION_FEEDBACK_TIMEOUT
        if not closed_loop:
            self.get_logger().warn(
                f"No motion_raw for >{MOTION_FEEDBACK_TIMEOUT}s - driving OPEN LOOP "
                "(feedforward only, no speed trim). Run ugv_bringup alongside this "
                "node for closed-loop control: it is the only process allowed to "
                "read the board's serial port, and it republishes the speed "
                "telemetry this node needs.",
                throttle_duration_sec=5.0,
            )

        measured_angular, angular_closed = self.angular_feedback(now, closed_loop)

        if self._stalled_sign != 0.0:
            same_turn = self.target_angular * self._stalled_sign > 0.0
            if same_turn and now - self._stalled_at < STALL_HOLD_TIME:
                self.drive(0, 0, measured_angular)
                return
            self._stalled_sign = 0.0
            self.get_logger().info(
                f"Stall hold of {STALL_HOLD_TIME:.0f}s over - retrying the turn" if same_turn
                else "Stall cleared by new angular command - driving again")

        target_linear = 0.0 if self.update_pivot(now, measured_angular, angular_closed) else self.target_linear

        # Full stop: cut the motors outright instead of letting the PI trim
        # brake against the measured speed.
        if self.target_linear == 0.0 and self.target_angular == 0.0:
            self.linear_ctrl.reset()
            self.angular_ctrl.reset()
            self._stall_since = None
            self.drive(0, 0, measured_angular)
            return

        # min(): a blocked robot with a forward command still needs the stiction offset.
        lin_speed = abs(target_linear)
        if closed_loop:
            lin_speed = min(lin_speed, abs(self.measured_linear))
        offset_scale = max(0.0, 1.0 - lin_speed / ANGULAR_FF_OFFSET_FADE_SPEED)

        duty_ang = self.angular_ctrl.update(
            self.target_angular, measured_angular, dt, angular_closed, offset_scale)
        # Angular first: a wound-up linear duty used to starve one side (pivot on one track).
        duty_lin = self.linear_ctrl.update(
            target_linear, self.measured_linear, dt, closed_loop,
            limit=DUTY_LIMIT - abs(duty_ang))

        if not (self.stall_detection and target_linear == 0.0):
            self._stall_since = None
        elif self.detect_stall(now, duty_ang, measured_angular, angular_closed):
            self.linear_ctrl.reset()
            self.angular_ctrl.reset()
            self.drive(0, 0, measured_angular, duty_lin, duty_ang)
            return

        # m1=front-left, m2=rear-left, m3=front-right, m4=rear-right (see
        # app_fourwheel.c's Fourwheel_Ctrl). Forward needs NEGATIVE duty on
        # all wheels (confirmed empirically); duty_ang is added/subtracted
        # so that increasing it increases measured_angular, matching a
        # positive target_angular (self-consistent regardless of which
        # physical side duty_ang happens to speed up - only the closed-loop
        # sign matters for stability; flip here if real rotation direction
        # ends up reversed vs. cmd_vel intent, same as the linear note above).
        left = -duty_lin + duty_ang
        right = -duty_lin - duty_ang

        self.drive(int(round(left)), int(round(right)), measured_angular, duty_lin, duty_ang)

    def drive(self, left, right, measured_angular, duty_lin=0.0, duty_ang=0.0):
        self.car.set_motor(left, left, right, right)
        self.debug_pub.publish(Float32MultiArray(data=[float(v) for v in (
            self.target_linear, self.target_angular, self.measured_linear, measured_angular,
            self._gyro_active, duty_lin, duty_ang, left, right,
            self._pivot_sign != 0.0, self._stalled_sign != 0.0)]))

    def update_pivot(self, now, measured_angular, angular_closed):
        """Return True while a non-turning arc is being driven as an in-place turn."""
        target = self.target_angular
        sign = 1.0 if target > 0 else -1.0
        arc = (self.arc_pivot and angular_closed and self.target_linear != 0.0
               and abs(target) >= STALL_MIN_TARGET)

        if self._pivot_sign != 0.0:
            if not arc or sign != self._pivot_sign:
                self._pivot_sign = 0.0
                # Integral wound up against the stuck turn would keep turning past the heading.
                self.angular_ctrl.reset()
                self.get_logger().info("In-place turn ended (turn command dropped) - driving on")
                return False
            return True

        if not arc or measured_angular * sign >= ARC_STUCK_FRACTION * abs(target):
            self._arc_stuck_since = None
            return False
        if self._arc_stuck_since is None:
            self._arc_stuck_since = now
            return False
        if now - self._arc_stuck_since < ARC_STUCK_TIME:
            return False

        self._arc_stuck_since = None
        self._pivot_sign = sign
        self.linear_ctrl.reset()
        self.get_logger().warn(
            f"Arc not turning (target {target:+.2f}, measured {measured_angular:+.2f} rad/s "
            f"for {ARC_STUCK_TIME:.0f}s) - turning in place")
        return True

    def detect_stall(self, now, duty_ang, measured_angular, angular_closed):
        target = self.target_angular
        sign = 1.0 if target > 0 else -1.0
        stalled_now = (
            angular_closed
            and abs(target) >= STALL_MIN_TARGET
            and abs(duty_ang) >= STALL_DUTY_FRACTION * DUTY_LIMIT
            and measured_angular * sign < STALL_SPEED_FRACTION * abs(target)
        )
        if not stalled_now:
            self._stall_since = None
            return False
        if self._stall_since is None:
            self._stall_since = now
            return False
        if now - self._stall_since < STALL_TIME:
            return False

        self._stall_since = None
        self._stalled_sign = sign
        self._stalled_at = now
        source = "gyro" if self._gyro_active else "encoder"
        self.get_logger().error(
            f"STALL: target {target:+.2f} rad/s, angular duty {duty_ang:+.0f}, "
            f"measured ({source}) {measured_angular:+.2f} rad/s for {STALL_TIME:.0f}s - "
            f"motors stopped for {STALL_HOLD_TIME:.0f}s (or until a zero/opposite angular command)."
        )
        return True

    # Callback for processing joint state updates
    def joint_states_callback(self, msg):
        # TODO: pan-tilt camera servo control not yet implemented for the new
        # board. Old board used a JSON T:134 command; Rosmaster_Lib's API is
        # different (set_pwm_servo/set_uart_servo_angle), and it's unconfirmed
        # whether the pan-tilt servo is even wired to the new board.
        if not self._warned_joint_states:
            self.get_logger().warn(
                "joint_states_callback: pan-tilt servo control not yet implemented for the new Rosmaster board"
            )
            self._warned_joint_states = True

    # Callback for processing LED control commands
    def led_ctrl_callback(self, msg):
        # TODO: same as above - LED wiring/API unconfirmed for the new board.
        if not self._warned_led_ctrl:
            self.get_logger().warn(
                "led_ctrl_callback: LED control not yet implemented for the new Rosmaster board"
            )
            self._warned_led_ctrl = True

    # Must never block: this runs on the same thread as control_loop().
    def voltage_callback(self, msg):
        voltage_value = msg.data
        now = time.monotonic()
        if voltage_value <= 0.1:
            return
        self.update_charging(voltage_value, now)
        if voltage_value >= LOW_BATTERY_VOLTAGE:
            return
        if now - self._last_battery_warn < LOW_BATTERY_WARN_INTERVAL:
            return
        self._last_battery_warn = now
        self.get_logger().warn(f"Low battery: {voltage_value:.2f} V")
        self.play_sound(LOW_BATTERY_SOUND)

    def update_charging(self, v, now):
        if self._contact_since is not None and self._last_drive_time > self._contact_since:
            # Drove off. A short contact (dock push still going) keeps the old resting
            # voltage; after charging the battery rests higher, so measure it again.
            if self._charge_announced:
                self._rest_voltage = None
                self.get_logger().info("Left the charger")
                self.charging_pub.publish(Bool(data=False))
            self._contact_since = None

        if self._contact_since is not None:
            self._contact_max = max(self._contact_max, v)
            if v > self._contact_max - CHARGE_RISE:
                self._drop_since = None
            elif self._drop_since is None:
                self._drop_since = now
            elif now - self._drop_since >= CHARGE_HOLD:
                self.get_logger().info(f"Charger contact lost ({self._contact_max:.1f} -> {v:.1f} V)")
                if self._charge_announced:
                    self.charging_pub.publish(Bool(data=False))
                self._contact_since = None
                self._rest_voltage = v
                return
            if not self._charge_announced and now - self._contact_since >= CHARGE_START_DELAY:
                self._charge_announced = True
                self.get_logger().info("Charging started")
                self.charging_pub.publish(Bool(data=True))
                self.play_sound(CHARGING_SOUND)
                self.start_charge_beep()
            return

        resting = now - self._last_drive_time >= REST_SETTLE
        if self._rest_voltage is None:
            if resting:
                self._rest_voltage = v
            return
        if v < self._rest_voltage + CHARGE_RISE:
            self._rise_since = None
            if resting:
                self._rest_voltage = v
            return
        if self._rise_since is None:
            self._rise_since = now
        elif now - self._rise_since >= CHARGE_HOLD:
            self.get_logger().info(
                f"Charger contact ({self._rest_voltage:.1f} -> {v:.1f} V), "
                f"charging should start in {CHARGE_START_DELAY:.0f} s")
            self._contact_since = self._rise_since
            self._contact_max = v
            self._drop_since = None
            self._charge_announced = False
            self._rise_since = None

    def start_charge_beep(self):
        self._beeps_left = CHARGE_BEEP_COUNT
        if self._beep_timer is None:
            self._beep_timer = self.create_timer(CHARGE_BEEP_PERIOD, self.beep_tick)
        else:
            self._beep_timer.reset()

    def beep_tick(self):
        self.car.set_beep(CHARGE_BEEP_MS)
        self._beeps_left -= 1
        if self._beeps_left <= 0:
            self._beep_timer.cancel()

    def play_sound(self, path):
        try:
            subprocess.Popen(['aplay', '-D', SOUND_DEVICE, path],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError as e:
            self.get_logger().warn(f"Sound {path} failed: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = UgvDriver("ugv_driver")

    try:
        rclpy.spin(node)  # Keep the node running and handling callbacks
    except KeyboardInterrupt:
        pass  # Graceful shutdown on user interrupt
    finally:
        node.car.set_motor(0, 0, 0, 0)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
