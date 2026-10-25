# RasBot ESP32-C3 firmware

PlatformIO firmware for the ESP32-C3 DevKitM-1. It provides differential motor
commands, MPU6050 readings, battery-voltage readings, and a newline-delimited
UART interface for the Raspberry Pi.

The source is in `src/main.cpp`; pin assignments and calibration constants are
defined there. Confirm them against the actual board wiring before powering the
motors. This firmware has not yet been hardware-validated or connected to a ROS
2 command node.

## Pin assignments

| Function | ESP32-C3 GPIO |
| --- | ---: |
| Motor A PWM | 5 |
| Motor A direction 1 / 2 | 7 / 6 |
| Motor B PWM | 1 |
| Motor B direction 1 / 2 | 0 / 10 |
| Motor driver standby | 8 |
| Battery ADC | 2 |
| MPU6050 SDA / SCL | 3 / 4 |
| Raspberry Pi UART RX / TX | 20 / 21 |
| Remote boot input | 9 |

Connect the Pi's UART TX to ESP32-C3 GPIO20 and UART RX to GPIO21, with a shared
ground and compatible 3.3 V UART levels. GPIO9 is also a boot-strapping pin;
verify the board's boot behavior and external circuitry before using remote
boot.

## Serial protocol

UART runs at 115200 baud, 8 data bits, no parity, and 1 stop bit. Send one
newline-terminated command at a time:

| Command | Result |
| --- | --- |
| `PING` | Replies `PONG` |
| `STATUS` | Replies with battery, IMU, motor, and boot-input values |
| `IMU` | Replies with current MPU6050 readings |
| `BATTERY` | Replies with ADC raw value and calibrated voltage |
| `STOP` | Stops both motors |
| `FWD <speed>` / `BACK <speed>` | Drives both motors in the requested direction |
| `LEFT <speed>` / `RIGHT <speed>` | Rotates by driving motors in opposite directions |
| `SPEED <left> <right>` | Sets each motor independently; signed values reverse direction |
| `BOOT` | Stops motors and waits up to five seconds for GPIO9 to go low |

Motor speeds are clamped to 0–255 for the directional commands and -255–255 for
`SPEED`. The firmware also emits a `TEL,...` telemetry line every 500 ms.

## Build and upload

Install PlatformIO Core or the PlatformIO IDE extension, then run from this
directory:

```sh
pio run -e esp32-c3
pio run -e esp32-c3 -t upload
pio device monitor -b 115200
```

PlatformIO selects the upload and monitor port automatically by default. If
multiple serial devices are connected, pass the desired port explicitly to the
upload or monitor command rather than committing a machine-specific port here.
