#!/usr/bin/env python3
"""Flash ESP32-C3 directly from Raspberry Pi over UART using remote BOOT (GPIO9).

Zero extra apt dependencies required when ~/.local/share/rasbot_esptool/esptool.py
is present: uses libgpiod if installed, otherwise uses Linux /dev/gpiochip0 ioctls.

Usage:
  python3 flash_from_pi.py --boot-gpio <BCM> --bin firmware.bin
  python3 flash_from_pi.py --boot-gpio <BCM> --rst-gpio <BCM> --bin firmware.bin
  python3 flash_from_pi.py --boot-gpio <BCM> --stby-gpio <BCM> --bin firmware.bin

Strapping note for ESP32-C3:
  GPIO8 (STBY) MUST be HIGH and GPIO9 (BOOT) MUST be LOW during reset to enter
  UART ROM download mode cleanly.
"""

import argparse
import ctypes
import fcntl
import os
import shutil
import struct
import subprocess
import sys
import time

import serial

# Linux gpio character device v1 ioctls (works on Ubuntu 24.04 ARM64)
GPIOHANDLE_REQUEST_OUTPUT = 0x02
GPIO_GET_LINEHANDLE_IOCTL = 0xC16CB403
GPIOHANDLE_SET_LINE_VALUES_IOCTL = 0xC040B409


class _GpioLine:
    """Minimal output GPIO wrapper using python3-libgpiod or /dev/gpiochip0 ioctl."""

    def __init__(self, chip_name: str, line_num: int, initial_value: int) -> None:
        self._mode = None
        self._chip = None
        self._line = None
        self._chip_fd = None
        self._line_fd = None

        try:
            import gpiod  # type: ignore

            self._chip = gpiod.Chip(chip_name)
            self._line = self._chip.get_line(line_num)
            self._line.request(
                consumer='rasbot_esp_flash',
                type=gpiod.LINE_REQ_DIR_OUT,
                default_vals=[initial_value],
            )
            self._mode = 'gpiod'
            return
        except ImportError:
            pass

        chip_path = chip_name if chip_name.startswith('/dev/') else f'/dev/{chip_name}'
        self._chip_fd = os.open(chip_path, os.O_RDONLY)
        # struct gpiohandle_request:
        #   u32 lineoffsets[64] (256B), u32 flags (4B), u8 default_values[64] (64B),
        #   char consumer_label[32] (32B), u32 lines (4B), int fd (4B) -> 364 bytes
        req = bytearray(364)
        struct.pack_into('<I', req, 0, line_num)
        struct.pack_into('<I', req, 256, GPIOHANDLE_REQUEST_OUTPUT)
        req[260] = 1 if initial_value else 0
        label = b'rasbot_esp_flash'
        req[324:324 + len(label)] = label
        struct.pack_into('<I', req, 356, 1)
        fcntl.ioctl(self._chip_fd, GPIO_GET_LINEHANDLE_IOCTL, req)
        self._line_fd = struct.unpack_from('<i', req, 360)[0]
        self._mode = 'ioctl'

    def set(self, value: int) -> None:
        v = 1 if value else 0
        if self._mode == 'gpiod':
            self._line.set_value(v)
        elif self._mode == 'ioctl' and self._line_fd is not None:
            buf = bytearray(64)
            buf[0] = v
            fcntl.ioctl(self._line_fd, GPIOHANDLE_SET_LINE_VALUES_IOCTL, buf)

    def close(self) -> None:
        try:
            self.set(1)
        except Exception:
            pass
        if self._mode == 'gpiod':
            for obj, method in ((self._line, 'release'), (self._chip, 'close')):
                try:
                    getattr(obj, method)()
                except Exception:
                    pass
        elif self._mode == 'ioctl':
            for fd in (self._line_fd, self._chip_fd):
                if fd is not None:
                    try:
                        os.close(fd)
                    except Exception:
                        pass


def resolve_esptool_cmd() -> list:
    for name in ('esptool', 'esptool.py'):
        path = shutil.which(name)
        if path:
            return [path]
    local = os.path.expanduser('~/.local/share/rasbot_esptool/esptool.py')
    if os.path.isfile(local):
        return [sys.executable, local]
    raise FileNotFoundError(
        'esptool not found on PATH or ~/.local/share/rasbot_esptool/esptool.py'
    )


def main() -> int:
    parser = argparse.ArgumentParser(description='Flash ESP32-C3 over Pi UART')
    parser.add_argument('--port', default='/dev/ttyAMA0', help='Pi UART device')
    parser.add_argument('--baud', type=int, default=115200, help='UART app baudrate')
    parser.add_argument('--flash-baud', type=int, default=115200, help='esptool flash baudrate')
    parser.add_argument('--chip', default='gpiochip0', help='gpiochip name')
    parser.add_argument('--boot-gpio', type=int, required=True, help='Pi BCM GPIO wired to ESP32-C3 GPIO9 (BOOT)')
    parser.add_argument('--rst-gpio', type=int, default=None, help='Optional Pi BCM GPIO wired to ESP32-C3 EN/RST')
    parser.add_argument('--stby-gpio', type=int, default=None, help='Optional Pi BCM GPIO wired to ESP32-C3 GPIO8 (STBY strap, held HIGH)')
    parser.add_argument('--bin', required=True, help='Path to firmware.bin (offset 0x10000)')
    parser.add_argument('--bootloader', default=None, help='Optional bootloader.bin (0x0)')
    parser.add_argument('--partitions', default=None, help='Optional partitions.bin (0x8000)')
    args = parser.parse_args()

    if not os.path.isfile(args.bin):
        print(f'ERROR: firmware binary not found: {args.bin}', file=sys.stderr)
        return 1

    esptool_cmd = resolve_esptool_cmd()
    boot = rst = stby = None
    try:
        # Hold GPIO8 (STBY) HIGH if controlled by Pi — required for ESP32-C3 download mode
        if args.stby_gpio is not None:
            stby = _GpioLine(args.chip, args.stby_gpio, 1)

        if args.rst_gpio is not None:
            print(f'Entering ROM bootloader via BOOT=BCM{args.boot_gpio}, RST=BCM{args.rst_gpio}...')
            boot = _GpioLine(args.chip, args.boot_gpio, 0)
            rst = _GpioLine(args.chip, args.rst_gpio, 0)
            time.sleep(0.15)
            rst.set(1)
            time.sleep(0.25)
            boot.set(1)
        else:
            print(f'Entering ROM bootloader via UART BOOT command + BOOT=BCM{args.boot_gpio}...')
            boot = _GpioLine(args.chip, args.boot_gpio, 1)
            with serial.Serial(args.port, args.baud, timeout=0.5, write_timeout=0.5) as ser:
                ser.write(b'STOP\n')
                ser.flush()
                time.sleep(0.1)
                ser.reset_input_buffer()
                ser.write(b'BOOT\n')
                ser.flush()
                t0 = time.time()
                ready = False
                while time.time() - t0 < 2.0:
                    line = ser.readline().decode('utf-8', errors='replace').strip()
                    if line:
                        print(f'  ESP32: {line}')
                    if 'BOOT_READY' in line:
                        ready = True
                        break
                if not ready:
                    print('ERROR: ESP32 did not acknowledge BOOT_READY', file=sys.stderr)
                    return 2
                boot.set(0)
                time.sleep(0.35)
            boot.set(1)
            time.sleep(0.1)

        cmd = esptool_cmd + [
            '--chip', 'esp32c3',
            '--port', args.port,
            '--baud', str(args.flash_baud),
            '--before', 'no_reset',
            '--after', 'hard_reset',
            'write_flash',
        ]
        if args.bootloader and os.path.isfile(args.bootloader):
            cmd += ['0x0', args.bootloader]
        if args.partitions and os.path.isfile(args.partitions):
            cmd += ['0x8000', args.partitions]
        cmd += ['0x10000', args.bin]

        print('Running:', ' '.join(cmd))
        res = subprocess.run(cmd)
        if res.returncode != 0:
            return res.returncode

        if rst is not None:
            boot.set(1)
            time.sleep(0.05)
            rst.set(0)
            time.sleep(0.15)
            rst.set(1)
        print('Flash complete!')
        return 0
    finally:
        for pin in (rst, boot, stby):
            if pin is not None:
                pin.close()


if __name__ == '__main__':
    sys.exit(main())
