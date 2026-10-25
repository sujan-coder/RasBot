# RasBot 🤖

RasBot is a ROS 2 mobile robot built using a Raspberry Pi 4, ESP32, and Slamtec RPLIDAR C1. The goal of this project is to learn and implement robotics concepts such as SLAM, autonomous navigation, and sensor integration.

## Hardware

- Raspberry Pi 4 (8GB)
- ESP32
- Slamtec RPLIDAR C1
- Robot chassis
- DC motors
- Motor driver
- Battery pack

## Software

- Ubuntu 24.04
- ROS 2 Jazzy
- SLAM Toolbox
- Navigation2 (Nav2)
- RViz2

## Progress

- [x] Ubuntu 24.04 installed
- [x] ROS 2 Jazzy installed
- [x] ESP32-C3 firmware added for motor control, MPU6050, battery monitoring, and Raspberry Pi UART
- [x] RPLIDAR ROS 2 driver built in the local workspace (source is excluded from this repository)
- [ ] Validate the RPLIDAR C1 and ESP32-C3 on the robot hardware
- [ ] Connect ROS 2 control and telemetry to the ESP32-C3
- [ ] SLAM mapping
- [ ] Autonomous navigation

## Project Structure

```text
RasBot/
├── docs/
├── firmware/
│   └── ESP_C3/
├── hardware/
├── maps/
└── ros2ws/
```

See [firmware/ESP_C3/README.md](firmware/ESP_C3/README.md) for the ESP32-C3 pinout, serial protocol, and build instructions. Hardware validation is still pending.

## Goal

Build a fully autonomous ROS 2 robot capable of mapping, localization, and navigation.
