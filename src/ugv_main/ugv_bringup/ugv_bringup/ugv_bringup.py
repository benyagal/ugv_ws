import rclpy
from rclpy.node import Node
from std_msgs.msg import Header, Float32MultiArray, Float32, Int32MultiArray
from sensor_msgs.msg import Imu, MagneticField
from geometry_msgs.msg import Twist

from Rosmaster_Lib import Rosmaster

# Yahboom Rosmaster (STM32F103RCT6) board, replacing the original (broken)
# motor controller. CAR_TYPE=4 (CAR_FOURWHEEL) confirmed from the firmware
# source (app_motion.h) as the plain differential/skid-steer kinematics that
# matches our robot's wheelbase-based drive - NOT mecanum(1) or Ackermann(5).
# See /memories/repo/rosmaster_motor_controller.md for the full investigation.
#
# THIS NODE IS THE ONLY PROCESS ALLOWED TO READ THE BOARD'S SERIAL PORT.
# Rosmaster_Lib's receive thread reads SERIAL_PORT one byte at a time; a
# second process doing the same steals a random half of every frame from
# this one, so both end up with mostly checksum-failed, silently dropped
# packets. ugv_driver.py therefore opens the port write-only and gets its
# closed-loop feedback from the motion_raw topic published below.
CAR_TYPE = 4

# Stable udev symlink to the board's CH340: a USB hub reset (2026-11-06) moved
# it from ttyUSB0 to ttyUSB1 while the old node still held ttyUSB0 open.
SERIAL_PORT = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'

# Wheel-distance-per-encoder-pulse scale. The nominal numbers come from
# Yahboom's OWN 330RPM motor spec (app_motion.h: DISTANCE_CIRCLE=0.204203m /
# ENCODER_CIRCLE_330=1320 pulses/rev), which do not match our motors: the
# firmware's get_motion_data() speed, computed from these same constants, was
# measured to overreport real speed by 1/0.82 (see LINEAR_TELEMETRY_CORRECTION
# in ugv_driver.py), so the pulse scale carries the same error.
WHEEL_CIRCUMFERENCE_M = 0.204203
ENCODER_PULSES_PER_REV = 1320.0
ENCODER_SCALE_CORRECTION = 0.82
METERS_PER_PULSE = WHEEL_CIRCUMFERENCE_M / ENCODER_PULSES_PER_REV * ENCODER_SCALE_CORRECTION


class UgvBringup(Node):
    def __init__(self):
        super().__init__('ugv_bringup')
        self.imu_data_raw_publisher_ = self.create_publisher(Imu, "imu/data_raw", 100)
        self.imu_mag_publisher_ = self.create_publisher(MagneticField, "imu/mag", 100)
        self.odom_publisher_ = self.create_publisher(Float32MultiArray, "odom/odom_raw", 100)
        # Raw cumulative counts FL, RL, FR, RR (odom_raw only uses FL and FR).
        self.wheel_encoders_publisher_ = self.create_publisher(Int32MultiArray, "wheel_encoders", 50)
        self.motion_publisher_ = self.create_publisher(Twist, "motion_raw", 50)
        self.voltage_publisher_ = self.create_publisher(Float32, "voltage", 50)

        self.car = Rosmaster(car_type=CAR_TYPE, com=SERIAL_PORT)
        self.car.create_receive_threading()
        self.car.set_auto_report_state(True, forever=False)

        # Cumulative left/right wheel distance (meters) - same contract as
        # the old board's odl/odr, so base_node.cpp doesn't need to change.
        # CAR_FOURWHEEL encoder order is (L1, L2, R1, R2) - see app_fourwheel.c.
        self._left_m = 0.0
        self._right_m = 0.0
        self._last_encoder = None

        # Gyro bias calibration: same rationale as the old board (measured
        # ~8-34 deg/min stationary yaw drift there). Rosmaster_Lib already
        # returns physical units (rad/s), so only a static offset subtraction
        # is needed here, no unit conversion.
        self.gyro_bias_samples = {"gx": [], "gy": [], "gz": []}
        self.gyro_bias = {"gx": 0.0, "gy": 0.0, "gz": 0.0}
        self.gyro_calibrated = False
        # Upside-down IMU (az < 0) reverses gz vs. world yaw; the filter's
        # absolute yaw hid it, but any rate/delta yaw fusion turned backwards.
        self.accel_z_samples = []
        self.imu_flipped = False
        # At the 40ms feedback rate this is ~80s of stationary averaging.
        self.GYRO_CALIBRATION_SAMPLES = 2000

        # Yaw-rate scale correction (2026-09-17) - the new board's IMU chip
        # may use a different raw-to-rad/s conversion than Rosmaster_Lib
        # assumes (see the MPU9250 vs ICM20948 branches in its __parse_data,
        # which use different gyro_ratio constants) - a scale mismatch here
        # accumulates into visible yaw drift over repeated turns even though
        # the (stationary) bias calibration above is correct. Measured
        # 2026-09-18 via ugv_tools/calibrate_gyro_yaw.py (weighted fit across
        # 4 runs of ~115-516 deg, ratio range 1.011-1.036).
        GYRO_Z_SCALE_CORRECTION = 1.015
        self.gyro_z_scale_correction = GYRO_Z_SCALE_CORRECTION

        # ZUPT: 80 s startup calibration leaves ~0.0085 deg/s (1 sigma) bias error
        # (drift_room_3 Allan deviation), so while the wheels are still the yaw
        # rate is forced to 0 and the gz bias keeps averaging.
        self.ZUPT_STILL_TIME = 1.0
        # Gyro gate so a frozen encoder feed cannot zero a real rotation [rad/s].
        self.ZUPT_MAX_WZ = 0.035
        # ~120 s time constant at 25 Hz.
        self.ZUPT_BIAS_ALPHA = 0.04 / 120.0
        self._last_wheel_motion = self.get_clock().now()
        self.get_logger().info(
            f"Calibrating gyro bias ({self.GYRO_CALIBRATION_SAMPLES} samples) - keep the robot completely stationary..."
        )

        # Rosmaster's MCU auto-reports data every 40ms (AUTO_SEND_TIMEOUT) -
        # match that instead of the old board's much faster 1ms poll.
        self.feedback_timer = self.create_timer(0.04, self.feedback_loop)

    def feedback_loop(self):
        self.publish_imu_data_raw()
        self.publish_imu_mag()
        self.publish_odom_raw()
        self.publish_motion_raw()
        self.publish_voltage()

    def publish_imu_data_raw(self):
        gx, gy, gz = self.car.get_gyroscope_data()

        if not self.gyro_calibrated:
            self.gyro_bias_samples["gx"].append(gx)
            self.gyro_bias_samples["gy"].append(gy)
            self.gyro_bias_samples["gz"].append(gz)
            self.accel_z_samples.append(self.car.get_accelerometer_data()[2])
            if len(self.gyro_bias_samples["gz"]) >= self.GYRO_CALIBRATION_SAMPLES:
                for axis in ("gx", "gy", "gz"):
                    samples = self.gyro_bias_samples[axis]
                    self.gyro_bias[axis] = sum(samples) / len(samples)
                mean_az = sum(self.accel_z_samples) / len(self.accel_z_samples)
                self.imu_flipped = mean_az < 0.0
                self.gyro_calibrated = True
                self.get_logger().info(
                    f"Gyro bias calibration done: gx={self.gyro_bias['gx']:.4f} "
                    f"gy={self.gyro_bias['gy']:.4f} gz={self.gyro_bias['gz']:.4f} (rad/s), "
                    f"mean az={mean_az:.2f} m/s^2 -> imu_flipped={self.imu_flipped}"
                )
            # Don't publish until calibration completes - see old-code rationale.
            return

        ax, ay, az = self.car.get_accelerometer_data()
        wx = gx - self.gyro_bias["gx"]
        wy = gy - self.gyro_bias["gy"]
        wz = (gz - self.gyro_bias["gz"]) * self.gyro_z_scale_correction
        still_s = (self.get_clock().now() - self._last_wheel_motion).nanoseconds * 1e-9
        if still_s >= self.ZUPT_STILL_TIME and abs(wz) < self.ZUPT_MAX_WZ:
            self.gyro_bias["gz"] += self.ZUPT_BIAS_ALPHA * (gz - self.gyro_bias["gz"])
            wz = 0.0
            self.get_logger().info(
                f"ZUPT active, gz bias={self.gyro_bias['gz']:.5f} rad/s",
                throttle_duration_sec=60.0,
            )
        if self.imu_flipped:
            # 180 deg about x: y and z axes reverse, x stays.
            ay, az, wy, wz = -ay, -az, -wy, -wz

        msg = Imu()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_imu_link"
        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az
        msg.angular_velocity.x = wx
        msg.angular_velocity.y = wy
        msg.angular_velocity.z = wz
        self.imu_data_raw_publisher_.publish(msg)

    def publish_imu_mag(self):
        mx, my, mz = self.car.get_magnetometer_data()
        msg = MagneticField()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_imu_link"
        msg.magnetic_field.x = mx
        msg.magnetic_field.y = my
        msg.magnetic_field.z = mz
        self.imu_mag_publisher_.publish(msg)

    def publish_odom_raw(self):
        encoder = self.car.get_motor_encoder()
        if self._last_encoder is not None and tuple(encoder) != tuple(self._last_encoder):
            self._last_wheel_motion = self.get_clock().now()
        if self._last_encoder is not None:
            self._left_m += (encoder[0] - self._last_encoder[0]) * METERS_PER_PULSE
            self._right_m += (encoder[2] - self._last_encoder[2]) * METERS_PER_PULSE
        self._last_encoder = encoder

        msg = Float32MultiArray(data=[self._left_m, self._right_m])
        self.odom_publisher_.publish(msg)
        self.wheel_encoders_publisher_.publish(Int32MultiArray(data=[int(e) for e in encoder]))

    def publish_motion_raw(self):
        # Uncorrected firmware speed telemetry - ugv_driver applies its own
        # LINEAR/ANGULAR_TELEMETRY_CORRECTION factors to these.
        vx, vy, vz = self.car.get_motion_data()
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(vz)
        self.motion_publisher_.publish(msg)

    def publish_voltage(self):
        msg = Float32()
        msg.data = self.car.get_battery_voltage()
        self.voltage_publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = UgvBringup()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()