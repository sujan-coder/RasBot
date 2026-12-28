# RasBot

RasBot is a full-stack ROS 2 Jazzy mobile robot built on a **Raspberry Pi 4 (8GB)**, **ESP32-C3** (differential-drive motor control, MPU6050 IMU, 3S battery ADC), **Slamtec RPLIDAR C1**, and **OV5647 CSI Camera**.

## Hardware

- Raspberry Pi 4 (8GB) running Ubuntu 24.04 LTS + ROS 2 Jazzy
- ESP32-C3 DevKitM-1 connected over PL011 UART (`/dev/ttyAMA0` @ 115200 baud, `dtoverlay=disable-bt`)
- TB6612FNG-style motor driver + DC motors (differential drive)
- MPU6050 6-axis IMU on ESP32-C3 I2C (`0x68`, SDA=GPIO3, SCL=GPIO4)
- 3S LiPo/Li-ion battery divider on ESP32-C3 ADC (GPIO2)
- Slamtec RPLIDAR C1 (`/dev/ttyUSB0` or `/dev/rplidar` @ 460800 baud)
- 5MP OV5647 Raspberry Pi CSI Camera (`libcamera` + `camera_ros`)

## Software Stack

| Layer | Package / Tool | Purpose |
| --- | --- | --- |
| Firmware | `firmware/ESP_C3` | PlatformIO ESP32-C3 firmware (motors, MPU6050, battery, UART protocol) |
| Hardware Bridge | `ros2ws/src/rasbot_bridge` | `/cmd_vel` watchdog, auto-reconnecting UART, IMU gyro calibration, `/odom`, `/battery_state`, `/imu/temperature`, E-stop, `/diagnostics` |
| Bringup & Nav | `ros2ws/src/rasbot_bringup` | URDF/Xacro, optional EKF (`robot_localization`), SLAM Toolbox, Nav2 (Regulated Pure Pursuit + Collision Monitor + Velocity Smoother), RViz2 layout, health check & helper scripts |
| LiDAR Driver | `rplidar_ros` (via `ros2ws/rasbot.repos`) | Slamtec RPLIDAR C1 `/scan` driver |
| Camera Driver | `camera_ros` (via `ros2ws/rasbot.repos`) | libcamera `/camera/image_raw` + compressed transport |
| Visualization | `foxglove_bridge` (port `8765`) / RViz2 | Remote telemetry, map, camera, laser scan, TF, teleop |

## Project Structure

```text
RasBot/
├── docs/
├── firmware/
│   └── ESP_C3/
├── hardware/
├── maps/
└── ros2ws/
    ├── rasbot.repos
    └── src/
        ├── rasbot_bridge/
        └── rasbot_bringup/
```

## Setup on Raspberry Pi

Clone upstream sensor drivers into `ros2ws/src/` (excluded from git via `.gitignore`):

```bash
cd ~/RasBot/ros2ws/src
git clone -b ros2 https://github.com/Slamtec/rplidar_ros.git
git clone https://github.com/christianrauch/camera_ros.git
```

Build the workspace:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/RasBot/ros2ws
colcon build --packages-select rasbot_bridge rasbot_bringup
source install/setup.bash
```

Optional persistent udev symlink (`/dev/rplidar`):

```bash
bash ~/RasBot/ros2ws/src/rasbot_bringup/scripts/setup_udev.sh
```

## Running the Robot

### 1. Base Hardware + Sensors + Foxglove
```bash
ros2 launch rasbot_bringup robot.launch.py
```
Launch arguments:
- `use_camera:=true|false`
- `use_lidar:=true|false`
- `use_foxglove:=true|false`
- `use_ekf:=false|true` (switches TF ownership from `uart_bridge` to `robot_localization` EKF)
- `serial_port:=/dev/ttyAMA0`
- `lidar_port:=/dev/ttyUSB0` (or `/dev/rplidar` after udev setup)
- `lidar_yaw:=0.0` (set `3.14159` if LiDAR is mounted reversed)

### 2. SLAM Mapping
```bash
ros2 launch rasbot_bringup slam.launch.py
```
Drive slowly with `ros2 run teleop_twist_keyboard teleop_twist_keyboard`, then save the map:
```bash
bash ~/RasBot/ros2ws/src/rasbot_bringup/scripts/save_map.sh my_room
```

### 3. Autonomous Navigation (Full Stack)
Live SLAM + Nav2 in one command:
```bash
ros2 launch rasbot_bringup full_stack.launch.py mode:=slam
```
Localization (AMCL + `map_server`) + Nav2 on a saved map:
```bash
ros2 launch rasbot_bringup full_stack.launch.py mode:=localization map:=$HOME/RasBot/maps/my_room.yaml
```

### 4. Health Check & Diagnostics
```bash
ros2 run rasbot_bringup health_check
# or when SLAM/map is active:
ros2 run rasbot_bringup health_check --check-map
```

### 5. Interactive Motor Sign Calibration (Lift Wheels First!)
```bash
python3 ~/RasBot/ros2ws/src/rasbot_bringup/scripts/motor_test.py
```
Update `left_sign`, `right_sign`, `swap_motors`, and `wheel_separation` in `ros2ws/src/rasbot_bringup/config/rasbot_params.yaml`, then rebuild `rasbot_bringup`.

## Key Topics & Services

| Name | Type | Description |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | Robot velocity command (0.5s watchdog) |
| `/odom` | `nav_msgs/Odometry` | Dead-reckoning odometry with covariances |
| `/scan` | `sensor_msgs/LaserScan` | RPLIDAR C1 360° scan (`laser` frame) |
| `/camera/image_raw` | `sensor_msgs/Image` | OV5647 BGR888 image (`camera_optical_frame`) |
| `/imu/data_raw` | `sensor_msgs/Imu` | Bias-corrected MPU6050 IMU (`imu_link`) |
| `/imu/temperature` | `sensor_msgs/Temperature` | MPU6050 die temperature |
| `/battery_state` | `sensor_msgs/BatteryState` | 3S battery voltage & percentage |
| `/rasbot/estop_state` | `std_msgs/Bool` | Software E-stop state |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | UART, telemetry, battery, IMU health |
| `/rasbot/estop` | `std_srvs/SetBool` | Engage/release software E-stop |
| `/rasbot/reset_odom` | `std_srvs/Trigger` | Zero `/odom` pose |
| `/rasbot/recalibrate_imu` | `std_srvs/Trigger` | Re-run stationary gyro bias calibration |

## Progress

- [x] Ubuntu 24.04 & ROS 2 Jazzy installed on Raspberry Pi 4
- [x] ESP32-C3 firmware built & live over `/dev/ttyAMA0` (motors, MPU6050, battery)
- [x] Slamtec RPLIDAR C1 integrated & health verified (`10 Hz`, `/scan`)
- [x] OV5647 CSI Camera integrated via `camera_ros` (`640x480 BGR888`)
- [x] `rasbot_bridge` upgraded (auto-reconnect, gyro calibration, `accel_scale`, E-stop, covariances, `/diagnostics`, temp, v2.0 FW hooks)
- [x] `rasbot_bringup` upgraded (consistent `base_footprint` frames, RPi 4 tuned Nav2 RPP + Collision Monitor, EKF config, SLAM Toolbox, RViz2, full-stack launch, health check)
- [x] Sensor calibration measured: RPLIDAR C1 `10.01 Hz` (`720` beams, `range_min=0.15 m`), OV5647 `28.03 FPS`, MPU6050 rest `|a|=1.1691 g` (`accel_scale=0.8553`), right motor sign (`right_sign=-1`)
- [x] ESP32-C3 v2.0 hardened firmware written & compiled (100 kHz I2C + timeout + recovery, non-blocking UART, PWM slew limiter, 800 ms motor watchdog, reset-reason diagnostics) + `firmware/ESP_C3/flash_from_pi.py`
- [ ] Flash ESP32-C3 v2.0 from Pi (needs BCM GPIO numbers for `BOOT`/`RST`) and re-validate PWM > 120
- [ ] First saved room map & autonomous Nav2 goal run

## Measured Calibration Summary (2026-12-28)

| Sensor / Subsystem | Measured Result | Configured Value |
| --- | --- | --- |
| MPU6050 static accel | `AX=-0.006g`, `AY=-0.014g`, `AZ=+1.169g` (`\|a\|=1.1691g`), tilt `roll=-0.66°`, `pitch=+0.29°` | `accel_scale: 0.8553` |
| MPU6050 static gyro | `GX=+1.18°/s`, `GY=+1.58°/s`, `GZ=+0.12°/s` | Auto-calibrated on startup (`40` samples) |
| RPLIDAR C1 | `10.01 Hz` (`dt_std=1.8 ms`), `720` beams, `range=[0.15, 16.0] m` | `min_laser_range: 0.15`, `max_laser_range: 12.0` |
| OV5647 CSI camera | `28.03 FPS`, `640×480 rgb8` | `640×480 BGR888` |
| Motor signs | Right motor wired inverted | `left_sign: 1`, `right_sign: -1` |
| v1.0 FW PWM load sweep | `0–90`: clean; `120–150`: I2C `Wire` glitches; `180/255`: ESP32 reset | Safe cap `max_pwm: 120` until v2.0 flashed |

## Flashing ESP32-C3 v2.0 From the Raspberry Pi

Confirmed wiring: `ESP32-C3 GPIO9 (BOOT) <-> Raspberry Pi BCM 17 (pin 11)`, `EN/RST` not wired.
Firmware v2.0.0 sets `RTC_CNTL_FORCE_DOWNLOAD_BOOT` before `esp_restart()` so future reflashes from the Pi require **no button press**.

```bash
python3 ~/RasBot/firmware/ESP_C3/flash_from_pi.py \
  --boot-gpio 17 \
  --bin ~/RasBot/firmware/ESP_C3/esp32c3_v2_firmware.bin
```

## Safety Notes

- Verify wheel spin directions with the chassis lifted before running Nav2 or teleop on the floor.
- The `rasbot_uart_bridge` enforces a 0.5 s `/cmd_vel` watchdog and sends `STOP` on shutdown, `SIGINT`, `SIGTERM`, and E-stop.
- Keep `collision_monitor` enabled during autonomous runs and test at low speeds first (`desired_linear_vel: 0.22`).
- Note: OV5647 camera intrinsic calibration can be generated with `ros2 run camera_calibration cameracalibrator` and saved to `~/.ros/camera_info/`.

## Goal

Build a fully autonomous ROS 2 robot capable of mapping, localization, and navigation.
