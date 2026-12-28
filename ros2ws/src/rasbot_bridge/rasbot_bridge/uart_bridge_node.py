#!/usr/bin/env python3
"""ROS 2 UART bridge between Raspberry Pi and RasBot ESP32-C3 firmware.

Features:
- Differential-drive /cmd_vel -> PWM mapping with watchdog stop
- Auto-reconnecting UART link to ESP32-C3 (/dev/ttyAMA0 @ 115200)
- Stationary MPU6050 gyro bias calibration + /imu/data_raw + /imu/temperature
- Battery telemetry (/battery_state, /rasbot/battery_voltage) with low-voltage warning
- Dead-reckoning /odom with realistic covariances (EKF & AMCL ready) + optional TF
- Software E-stop service (/rasbot/estop), /rasbot/reset_odom, /rasbot/recalibrate_imu
- 1 Hz /diagnostics publishing for health monitoring
"""

import math
import signal
import threading
import time
from typing import Dict, List, Optional, Tuple

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, Temperature
import serial
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

GRAVITY_MPS2 = 9.80665
DEG_TO_RAD = math.pi / 180.0


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """Convert planar yaw angle (rad) to a ROS geometry_msgs/Quaternion."""
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def parse_kv_fields(line: str) -> Dict[str, float]:
    """Parse comma-separated KEY=VALUE tokens after the message prefix."""
    fields: Dict[str, float] = {}
    for token in line.split(',')[1:]:
        if '=' not in token:
            continue
        key, raw_val = token.split('=', 1)
        try:
            fields[key.strip()] = float(raw_val.strip())
        except ValueError:
            continue
    return fields


class RasBotUARTBridge(Node):
    """Bridges /cmd_vel, IMU, battery telemetry, diagnostics, and odom over UART."""

    def __init__(self) -> None:
        super().__init__('rasbot_uart_bridge')

        # Serial parameters
        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('reconnect_interval', 2.0)

        # Frame parameters
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('imu_frame_id', 'imu_link')
        self.declare_parameter('publish_odom_tf', True)

        # Kinematics & motor mapping parameters
        self.declare_parameter('wheel_separation', 0.18)
        self.declare_parameter('max_wheel_speed', 0.35)
        self.declare_parameter('max_pwm', 180)
        self.declare_parameter('min_pwm', 0)
        self.declare_parameter('turn_min_pwm', 0)
        self.declare_parameter('left_pwm_scale', 1.0)
        self.declare_parameter('right_pwm_scale', 1.0)
        self.declare_parameter('left_sign', 1)
        self.declare_parameter('right_sign', 1)
        self.declare_parameter('swap_motors', False)
        self.declare_parameter('cmd_vel_timeout', 0.5)

        # IMU & battery parameters
        self.declare_parameter('imu_poll_hz', 20.0)
        self.declare_parameter('imu_calibration_samples', 40)
        self.declare_parameter('gyro_deadband_rad', 0.015)
        self.declare_parameter('gyro_z_scale', 1.0)
        self.declare_parameter('accel_scale', 1.0)
        self.declare_parameter('accel_offset_x', 0.0)
        self.declare_parameter('accel_offset_y', 0.0)
        self.declare_parameter('battery_min_v', 9.6)
        self.declare_parameter('battery_warn_v', 10.2)
        self.declare_parameter('battery_max_v', 12.6)

        self.port = str(self.get_parameter('port').value)
        self.baud = int(self.get_parameter('baud').value)
        self.reconnect_interval = max(0.5, float(self.get_parameter('reconnect_interval').value))

        self.odom_frame_id = str(self.get_parameter('odom_frame_id').value)
        self.base_frame_id = str(self.get_parameter('base_frame_id').value)
        self.imu_frame_id = str(self.get_parameter('imu_frame_id').value)
        self.publish_odom_tf = bool(self.get_parameter('publish_odom_tf').value)

        self.wheel_separation = float(self.get_parameter('wheel_separation').value)
        self.max_wheel_speed = max(0.05, float(self.get_parameter('max_wheel_speed').value))
        self.max_pwm = max(1, min(255, int(self.get_parameter('max_pwm').value)))
        self.min_pwm = max(0, min(254, int(self.get_parameter('min_pwm').value)))
        self.turn_min_pwm = max(self.min_pwm, min(self.max_pwm, int(self.get_parameter('turn_min_pwm').value)))
        self.left_pwm_scale = max(0.5, min(1.5, float(self.get_parameter('left_pwm_scale').value)))
        self.right_pwm_scale = max(0.5, min(1.5, float(self.get_parameter('right_pwm_scale').value)))
        self.left_sign = 1 if int(self.get_parameter('left_sign').value) >= 0 else -1
        self.right_sign = 1 if int(self.get_parameter('right_sign').value) >= 0 else -1
        self.swap_motors = bool(self.get_parameter('swap_motors').value)
        self.cmd_vel_timeout = max(0.1, float(self.get_parameter('cmd_vel_timeout').value))

        self.imu_poll_hz = max(1.0, float(self.get_parameter('imu_poll_hz').value))
        self.calib_target = max(1, int(self.get_parameter('imu_calibration_samples').value))
        self.gyro_deadband_rad = float(self.get_parameter('gyro_deadband_rad').value)
        self.gyro_z_scale = float(self.get_parameter('gyro_z_scale').value)
        self.accel_scale = float(self.get_parameter('accel_scale').value)
        self.accel_offset_x = float(self.get_parameter('accel_offset_x').value)
        self.accel_offset_y = float(self.get_parameter('accel_offset_y').value)
        self.battery_min_v = float(self.get_parameter('battery_min_v').value)
        self.battery_warn_v = float(self.get_parameter('battery_warn_v').value)
        self.battery_max_v = float(self.get_parameter('battery_max_v').value)

        # Publishers & subscribers
        self.telemetry_pub = self.create_publisher(String, '/rasbot/esp/telemetry', 10)
        self.battery_v_pub = self.create_publisher(Float32, '/rasbot/battery_voltage', 10)
        self.battery_pub = self.create_publisher(BatteryState, '/battery_state', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 20)
        self.temp_pub = self.create_publisher(Temperature, '/imu/temperature', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 20)
        self.estop_pub = self.create_publisher(Bool, '/rasbot/estop_state', 10)
        self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)

        # Control services
        self.estop_srv = self.create_service(SetBool, '/rasbot/estop', self._on_estop_srv)
        self.reset_odom_srv = self.create_service(Trigger, '/rasbot/reset_odom', self._on_reset_odom)
        self.recalib_imu_srv = self.create_service(
            Trigger, '/rasbot/recalibrate_imu', self._on_recalibrate_imu
        )

        # Serial connection
        self._serial_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self.ser: Optional[serial.Serial] = None
        self._last_reconnect_attempt = 0.0
        self._serial_connected = False

        # Runtime state
        self._running = True
        self._estop_active = False
        self._last_cmd_time = 0.0
        self._motors_active = False
        self._last_pwm: Tuple[int, int] = (0, 0)
        self._cmd_vx = 0.0
        self._cmd_wz = 0.0
        self._last_rx_time = 0.0
        self._last_tel_time = 0.0
        self._last_imu_time = 0.0
        self._last_battery_v: Optional[float] = None
        self._last_battery_warn = 0.0
        self._last_temp_c: Optional[float] = None
        self._pong_received = False
        self._info_supported = True
        self._fw_info = ''
        self._i2c_errors = 0
        self._i2c_recoveries = 0
        self._imu_glitches = 0
        self._gy_pinned_warned = False
        self._reset_reason = ''

        # Dead-reckoning odometry state
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._last_odom_time: Optional[float] = None

        # Stationary gyro bias calibration state (deg/s) and rest accel magnitude check
        self._calib_samples: List[Tuple[float, float, float]] = []
        self._calib_acc_mags: List[float] = []
        self._gyro_bias_deg = (0.0, 0.0, 0.0)
        self._calibrated = False

        self._open_serial()

        # Background UART reader thread
        self._rx_thread = threading.Thread(target=self._serial_read_loop, daemon=True)
        self._rx_thread.start()

        # Timers
        self._imu_timer = self.create_timer(1.0 / self.imu_poll_hz, self._on_imu_poll)
        self._watchdog_timer = self.create_timer(0.05, self._on_watchdog)
        self._diag_timer = self.create_timer(1.0, self._on_diagnostics)

        self._send_uart('PING')
        self._publish_estop()

    # ------------------------------------------------------------------
    # Serial I/O
    # ------------------------------------------------------------------
    def _open_serial(self) -> bool:
        self._last_reconnect_attempt = time.monotonic()
        with self._serial_lock:
            if self.ser is not None:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
            try:
                self.ser = serial.Serial(self.port, self.baud, timeout=0.1, write_timeout=1.0)
                self._serial_connected = True
                self.get_logger().info(f'UART connected: {self.port} @ {self.baud}')
                return True
            except Exception as exc:
                self._serial_connected = False
                self.get_logger().error(f'Failed to open UART {self.port}: {exc}')
                self.ser = None
                return False

    def _send_uart(self, cmd: str) -> bool:
        payload = (cmd.strip() + '\n').encode('ascii')
        with self._serial_lock:
            if self.ser is None or not self.ser.is_open:
                self._serial_connected = False
                return False
            try:
                self.ser.write(payload)
                self.ser.flush()
                return True
            except Exception as exc:
                self._serial_connected = False
                self.get_logger().error(f'UART write failed ({cmd}): {exc}')
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
                return False

    # ------------------------------------------------------------------
    # Services & Control
    # ------------------------------------------------------------------
    def _publish_estop(self) -> None:
        msg = Bool()
        with self._state_lock:
            msg.data = self._estop_active
        self.estop_pub.publish(msg)

    def _on_estop_srv(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        with self._state_lock:
            self._estop_active = bool(request.data)
            if self._estop_active:
                self._motors_active = False
                self._last_pwm = (0, 0)
                self._cmd_vx = 0.0
                self._cmd_wz = 0.0
        if request.data:
            self._send_uart('STOP')
            self.get_logger().warn('Software E-STOP ENGAGED — motors stopped')
            response.message = 'E-stop engaged'
        else:
            self.get_logger().info('Software E-STOP released')
            response.message = 'E-stop released'
        self._publish_estop()
        response.success = True
        return response

    def _on_reset_odom(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self._state_lock:
            self._x = 0.0
            self._y = 0.0
            self._yaw = 0.0
            self._last_odom_time = None
        response.success = True
        response.message = 'Odometry reset to origin (0, 0, 0)'
        self.get_logger().info(response.message)
        return response

    def _on_recalibrate_imu(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self._state_lock:
            self._calib_samples.clear()
            self._calib_acc_mags.clear()
            self._calibrated = False
        response.success = True
        response.message = f'Collecting {self.calib_target} stationary IMU samples for gyro bias'
        self.get_logger().info(response.message)
        return response

    def _twist_to_pwm(self, linear_x: float, angular_z: float) -> Tuple[int, int]:
        v_left = linear_x - (angular_z * self.wheel_separation * 0.5)
        v_right = linear_x + (angular_z * self.wheel_separation * 0.5)

        # In-place turning fights scrub + caster pivot friction on both wheels,
        # so boost the effective PWM floor to turn_min_pwm during pure rotation.
        is_pure_turn = abs(linear_x) < 0.02 and abs(angular_z) > 0.02
        pwm_floor = self.turn_min_pwm if is_pure_turn else self.min_pwm

        def scale_wheel(v: float, sign: int, trim: float) -> int:
            if abs(v) < 1e-4:
                return 0
            ratio = max(-1.0, min(1.0, v / self.max_wheel_speed))
            pwm_mag = (pwm_floor + abs(ratio) * (self.max_pwm - pwm_floor)) * trim
            pwm = int(round(math.copysign(pwm_mag, ratio))) * sign
            return max(-self.max_pwm, min(self.max_pwm, pwm))

        left_pwm = scale_wheel(v_left, self.left_sign, self.left_pwm_scale)
        right_pwm = scale_wheel(v_right, self.right_sign, self.right_pwm_scale)
        if self.swap_motors:
            return right_pwm, left_pwm
        return left_pwm, right_pwm

    def _on_cmd_vel(self, msg: Twist) -> None:
        now = time.monotonic()
        with self._state_lock:
            if self._estop_active:
                self._motors_active = False
                self._last_pwm = (0, 0)
                self._cmd_vx = 0.0
                self._cmd_wz = 0.0
                return

        left_pwm, right_pwm = self._twist_to_pwm(msg.linear.x, msg.angular.z)
        with self._state_lock:
            self._last_cmd_time = now
            self._cmd_vx = float(msg.linear.x)
            self._cmd_wz = float(msg.angular.z)
            self._motors_active = (left_pwm != 0 or right_pwm != 0)
            changed = (left_pwm, right_pwm) != self._last_pwm
            self._last_pwm = (left_pwm, right_pwm)

        if left_pwm == 0 and right_pwm == 0:
            if changed:
                self._send_uart('STOP')
        else:
            self._send_uart(f'SPEED {left_pwm} {right_pwm}')

    def _on_watchdog(self) -> None:
        now = time.monotonic()
        if not self._serial_connected and (now - self._last_reconnect_attempt) >= self.reconnect_interval:
            if self._open_serial():
                self._send_uart('PING')

        should_stop = False
        with self._state_lock:
            if self._motors_active and (now - self._last_cmd_time) > self.cmd_vel_timeout:
                self._motors_active = False
                self._last_pwm = (0, 0)
                self._cmd_vx = 0.0
                self._cmd_wz = 0.0
                should_stop = True

        if should_stop:
            self._send_uart('STOP')
            self.get_logger().debug('cmd_vel watchdog triggered: sent STOP')

    def _on_imu_poll(self) -> None:
        if self._serial_connected:
            self._send_uart('IMU')

    # ------------------------------------------------------------------
    # Serial Receive Loop
    # ------------------------------------------------------------------
    def _serial_read_loop(self) -> None:
        while self._running and rclpy.ok():
            if not self._serial_connected:
                time.sleep(0.2)
                continue
            with self._serial_lock:
                ser = self.ser
                if ser is None or not ser.is_open:
                    time.sleep(0.2)
                    continue
            try:
                raw = ser.readline()
            except Exception as exc:
                if self._running and self._serial_connected:
                    self.get_logger().warning(f'UART read error: {exc}')
                time.sleep(0.2)
                continue

            if not raw:
                continue
            line = raw.decode('utf-8', errors='replace').strip()
            if not line:
                continue

            self._last_rx_time = time.monotonic()
            if line == 'PONG':
                self._pong_received = True
                self.get_logger().info('ESP32-C3 replied: PONG')
                if self._info_supported:
                    self._send_uart('INFO')
            elif line.startswith('INFO,'):
                self._fw_info = line[5:]
                info_fields = parse_kv_fields(line)
                if 'I2CE' in info_fields:
                    self._i2c_errors = int(info_fields['I2CE'])
                if 'I2CR' in info_fields:
                    self._i2c_recoveries = int(info_fields['I2CR'])
                if 'RST' in info_fields:
                    self._reset_reason = str(int(info_fields['RST']))
                self.get_logger().info(f'ESP32-C3 info: {self._fw_info}')
            elif line == 'WATCHDOG_STOP':
                with self._state_lock:
                    self._motors_active = False
                    self._last_pwm = (0, 0)
                    self._cmd_vx = 0.0
                    self._cmd_wz = 0.0
                self.get_logger().warn('ESP32-C3 hardware watchdog stopped motors')
            elif line.startswith('TEL,'):
                self._last_tel_time = self._last_rx_time
                msg = String()
                msg.data = line
                self.telemetry_pub.publish(msg)
                fields = parse_kv_fields(line)
                if 'BAT' in fields:
                    self._publish_battery(fields['BAT'])
                if 'TEMP' in fields:
                    self._publish_temp(fields['TEMP'])
            elif line.startswith('IMU,'):
                self._last_imu_time = self._last_rx_time
                fields = parse_kv_fields(line)
                self._handle_imu_fields(fields)
                if 'TEMP' in fields:
                    self._publish_temp(fields['TEMP'])
            elif line == 'ERROR,UNKNOWN_COMMAND=INFO':
                if self._info_supported:
                    self._info_supported = False
                    self._fw_info = 'v1.x'
                    self.get_logger().info('ESP32-C3 firmware v1.x detected (no INFO command)')
            elif line.startswith('ERROR,'):
                self.get_logger().warn(f'ESP32-C3 error: {line}')
            elif line.startswith('BOOT'):
                self.get_logger().info(f'ESP32-C3 boot event: {line}')

    def _publish_battery(self, voltage: float) -> None:
        self._last_battery_v = float(voltage)
        v_msg = Float32()
        v_msg.data = float(voltage)
        self.battery_v_pub.publish(v_msg)

        b_msg = BatteryState()
        b_msg.header.stamp = self.get_clock().now().to_msg()
        b_msg.voltage = float(voltage)
        span = max(0.1, self.battery_max_v - self.battery_min_v)
        b_msg.percentage = max(0.0, min(1.0, (voltage - self.battery_min_v) / span))
        b_msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        b_msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        b_msg.present = True
        self.battery_pub.publish(b_msg)

        now = time.monotonic()
        if voltage < self.battery_warn_v and (now - self._last_battery_warn) > 30.0:
            self._last_battery_warn = now
            self.get_logger().warn(
                f'Low battery warning: {voltage:.2f} V (threshold {self.battery_warn_v:.2f} V)'
            )

    def _publish_temp(self, temp_c: float) -> None:
        self._last_temp_c = float(temp_c)
        t_msg = Temperature()
        t_msg.header.stamp = self.get_clock().now().to_msg()
        t_msg.header.frame_id = self.imu_frame_id
        t_msg.temperature = float(temp_c)
        t_msg.variance = 0.25
        self.temp_pub.publish(t_msg)

    def _handle_imu_fields(self, fields: Dict[str, float]) -> None:
        required = ('AX', 'AY', 'AZ', 'GX', 'GY', 'GZ')
        if not all(k in fields for k in required):
            return

        ax_g, ay_g, az_g = fields['AX'], fields['AY'], fields['AZ']
        gx_deg, gy_deg, gz_deg = fields['GX'], fields['GY'], fields['GZ']

        # Protect 2D navigation from MPU6050 I2C EMI glitches:
        # - Drop frame only if yaw rate (GZ) or |a| is corrupted
        # - Clamp stuck/pinned roll/pitch gyro axes (e.g. GY latched at +250.13 deg/s)
        #   so planar /imu/data_raw and /odom keep running uninterrupted
        raw_acc_norm = math.sqrt(ax_g * ax_g + ay_g * ay_g + az_g * az_g)
        if abs(gz_deg) >= 249.0 or raw_acc_norm < 0.35 or raw_acc_norm > 1.95:
            self._imu_glitches += 1
            return
        if abs(gx_deg) >= 249.0:
            gx_deg = 0.0
            self._imu_glitches += 1
        if abs(gy_deg) >= 249.0:
            if not self._gy_pinned_warned:
                self._gy_pinned_warned = True
                self.get_logger().warn(
                    f'MPU6050 GY rail-pinned ({gy_deg:.2f} deg/s) — clamping GY to 0.0; '
                    'power-cycle robot to reset MPU6050 register'
                )
            gy_deg = 0.0
            self._imu_glitches += 1

        with self._state_lock:
            if not self._calibrated:
                self._calib_samples.append((gx_deg, gy_deg, gz_deg))
                self._calib_acc_mags.append(math.sqrt(ax_g * ax_g + ay_g * ay_g + az_g * az_g))
                if len(self._calib_samples) >= self.calib_target:
                    n = float(len(self._calib_samples))
                    self._gyro_bias_deg = (
                        sum(s[0] for s in self._calib_samples) / n,
                        sum(s[1] for s in self._calib_samples) / n,
                        sum(s[2] for s in self._calib_samples) / n,
                    )
                    mean_g = sum(self._calib_acc_mags) / n
                    self._calibrated = True
                    self.get_logger().info(
                        f'IMU gyro calibrated ({int(n)} samples): '
                        f'bias deg/s=({self._gyro_bias_deg[0]:.2f}, '
                        f'{self._gyro_bias_deg[1]:.2f}, {self._gyro_bias_deg[2]:.2f}), '
                        f'rest |a|={mean_g:.3f}g'
                    )
                return
            bx, by, bz = self._gyro_bias_deg

        now_ros = self.get_clock().now().to_msg()
        now_mono = time.monotonic()

        wx = (gx_deg - bx) * DEG_TO_RAD
        wy = (gy_deg - by) * DEG_TO_RAD
        wz = (gz_deg - bz) * DEG_TO_RAD * self.gyro_z_scale
        if abs(wz) < self.gyro_deadband_rad:
            wz = 0.0

        imu_msg = Imu()
        imu_msg.header.stamp = now_ros
        imu_msg.header.frame_id = self.imu_frame_id
        imu_msg.orientation_covariance[0] = -1.0
        imu_msg.angular_velocity.x = wx
        imu_msg.angular_velocity.y = wy
        imu_msg.angular_velocity.z = wz
        imu_msg.angular_velocity_covariance[0] = 0.01
        imu_msg.angular_velocity_covariance[4] = 0.01
        imu_msg.angular_velocity_covariance[8] = 0.01
        imu_msg.linear_acceleration.x = (ax_g + self.accel_offset_x) * self.accel_scale * GRAVITY_MPS2
        imu_msg.linear_acceleration.y = (ay_g + self.accel_offset_y) * self.accel_scale * GRAVITY_MPS2
        imu_msg.linear_acceleration.z = az_g * self.accel_scale * GRAVITY_MPS2
        imu_msg.linear_acceleration_covariance[0] = 0.1
        imu_msg.linear_acceleration_covariance[4] = 0.1
        imu_msg.linear_acceleration_covariance[8] = 0.1
        self.imu_pub.publish(imu_msg)

        self._update_and_publish_odom(now_ros, now_mono, wz)

    def _update_and_publish_odom(self, stamp, now_mono: float, imu_wz: float) -> None:
        with self._state_lock:
            vx = self._cmd_vx if (now_mono - self._last_cmd_time) <= self.cmd_vel_timeout else 0.0
            cmd_wz = self._cmd_wz if (now_mono - self._last_cmd_time) <= self.cmd_vel_timeout else 0.0

            if self._last_odom_time is None:
                self._last_odom_time = now_mono
                return

            dt = min(0.5, max(0.0, now_mono - self._last_odom_time))
            self._last_odom_time = now_mono

            # Use IMU yaw rate when moving or rotating; zero out when idle to suppress drift
            wz = (
                imu_wz
                if (abs(vx) > 1e-4 or abs(cmd_wz) > 1e-4 or abs(imu_wz) >= self.gyro_deadband_rad)
                else 0.0
            )

            yaw_mid = self._yaw + 0.5 * wz * dt
            self._x += vx * math.cos(yaw_mid) * dt
            self._y += vx * math.sin(yaw_mid) * dt
            self._yaw = math.atan2(math.sin(self._yaw + wz * dt), math.cos(self._yaw + wz * dt))
            x, y, yaw = self._x, self._y, self._yaw

        q = yaw_to_quaternion(yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation = q
        odom.pose.covariance = [
            0.05, 0.0,  0.0,  0.0,  0.0,  0.0,
            0.0,  0.05, 0.0,  0.0,  0.0,  0.0,
            0.0,  0.0,  1e6,  0.0,  0.0,  0.0,
            0.0,  0.0,  0.0,  1e6,  0.0,  0.0,
            0.0,  0.0,  0.0,  0.0,  1e6,  0.0,
            0.0,  0.0,  0.0,  0.0,  0.0,  0.03,
        ]
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        odom.twist.covariance = [
            0.05, 0.0,  0.0,  0.0,  0.0,  0.0,
            0.0,  1e6,  0.0,  0.0,  0.0,  0.0,
            0.0,  0.0,  1e6,  0.0,  0.0,  0.0,
            0.0,  0.0,  0.0,  1e6,  0.0,  0.0,
            0.0,  0.0,  0.0,  0.0,  1e6,  0.0,
            0.0,  0.0,  0.0,  0.0,  0.0,  0.02,
        ]
        self.odom_pub.publish(odom)

        if self.publish_odom_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self.odom_frame_id
            tf_msg.child_frame_id = self.base_frame_id
            tf_msg.transform.translation.x = x
            tf_msg.transform.translation.y = y
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation = q
            self.tf_broadcaster.sendTransform(tf_msg)

    # ------------------------------------------------------------------
    # Diagnostics
    # ------------------------------------------------------------------
    def _on_diagnostics(self) -> None:
        now = time.monotonic()
        tel_age = (now - self._last_tel_time) if self._last_tel_time > 0 else -1.0
        imu_age = (now - self._last_imu_time) if self._last_imu_time > 0 else -1.0

        status = DiagnosticStatus()
        status.name = 'rasbot_uart_bridge: ESP32-C3'
        status.hardware_id = self.port

        if not self._serial_connected:
            status.level = DiagnosticStatus.ERROR
            status.message = 'UART disconnected'
        elif self._estop_active:
            status.level = DiagnosticStatus.WARN
            status.message = 'Software E-stop engaged'
        elif self._last_battery_v is not None and self._last_battery_v < self.battery_warn_v:
            status.level = DiagnosticStatus.WARN
            status.message = f'Low battery ({self._last_battery_v:.2f} V)'
        elif tel_age < 0 or tel_age > 3.0:
            status.level = DiagnosticStatus.WARN
            status.message = 'Telemetry stale'
        else:
            status.level = DiagnosticStatus.OK
            status.message = 'Nominal'

        with self._state_lock:
            pwm_l, pwm_r = self._last_pwm
            estop = self._estop_active
            cal = self._calibrated

        status.values = [
            KeyValue(key='serial_connected', value=str(self._serial_connected)),
            KeyValue(key='pong_received', value=str(self._pong_received)),
            KeyValue(key='telemetry_age_s', value=f'{tel_age:.2f}'),
            KeyValue(key='imu_age_s', value=f'{imu_age:.2f}'),
            KeyValue(key='imu_calibrated', value=str(cal)),
            KeyValue(
                key='battery_v',
                value=f'{self._last_battery_v:.2f}' if self._last_battery_v is not None else 'n/a',
            ),
            KeyValue(
                key='imu_temp_c',
                value=f'{self._last_temp_c:.1f}' if self._last_temp_c is not None else 'n/a',
            ),
            KeyValue(key='estop', value=str(estop)),
            KeyValue(key='last_pwm', value=f'{pwm_l},{pwm_r}'),
            KeyValue(key='fw_info', value=self._fw_info or 'n/a'),
            KeyValue(key='i2c_errors', value=str(self._i2c_errors)),
            KeyValue(key='i2c_recoveries', value=str(self._i2c_recoveries)),
            KeyValue(key='imu_glitches_dropped', value=str(self._imu_glitches)),
            KeyValue(key='reset_reason', value=self._reset_reason or 'n/a'),
        ]

        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status.append(status)
        self.diag_pub.publish(arr)

    def destroy_node(self) -> None:
        self._running = False
        self._send_uart('STOP')
        if self._rx_thread.is_alive():
            self._rx_thread.join(timeout=0.5)
        with self._serial_lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except Exception:
                    pass
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RasBotUARTBridge()

    def _sigterm_handler(_signum, _frame):
        node._send_uart('STOP')
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _sigterm_handler)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
