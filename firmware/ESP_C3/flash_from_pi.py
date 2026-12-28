#!/usr/bin/env python3
"""Flash ESP32-C3 directly from Raspberry Pi over UART using remote BOOT (GPIO9).

Usage (from Raspberry Pi):
  python3 flash_from_pi.py --boot-gpio <BCM> --bin firmware.bin
  python3 flash_from_pi.py --boot-gpio <BCM> --rst-gpio <BCM> --bin firmware.bin

Supports two modes:
1. With --rst-gpio (hardware EN/RST wired): holds BOOT low, pulses RST low->high,
   releases BOOT after ROM bootloader catches download mode, then runs esptool.
2. Without --rst-gpio (only GPIO9 wired): sends 'BOOT\\n' over UART to the running
   RasBot firmware, pulls BOOT low so ESP32-C3 calls ESP.restart() into ROM download
   mode, then runs esptool.
"""

import argparse
import os
import subprocess
import sys
import time

import serial


def set_gpio(chip_name: str, line_num: int, value: int, gpiod_mod):
    chip = gpiod_mod.Chip(chip_name)
    line = chip.get_line(line_num)
    line.request(consumer='rasbot_esp_flash', type=gpiod_mod.LINE_REQ_DIR_OUT, default_vals=[value])
    return chip, line


def release_gpio(chip, line) -> None:
    try:
        line.set_value(1)
    except Exception:
        pass
    try:
        line.release()
    except Exception:
        pass
    try:
        chip.close()
    except Exception:
        pass


def main() -> int:
    parser = argparse.ArgumentParser(description='Flash ESP32-C3 over Pi UART')
    parser.add_argument('--port', default='/dev/ttyAMA0', help='Pi UART device')
    parser.add_argument('--baud', type=int, default=115200, help='UART app baudrate')
    parser.add_argument('--flash-baud', type=int, default=115200, help='esptool flash baudrate')
    parser.add_argument('--chip', default='gpiochip0', help='libgpiod chip name')
    parser.add_argument('--boot-gpio', type=int, required=True, help='Pi BCM GPIO wired to ESP32-C3 GPIO9 (BOOT)')
    parser.add_argument('--rst-gpio', type=int, default=None, help='Optional Pi BCM GPIO wired to ESP32-C3 EN/RST')
    parser.add_argument('--bin', required=True, help='Path to firmware.bin (app offset 0x10000)')
    parser.add_argument('--bootloader', default=None, help='Optional bootloader.bin (0x0000)')
    parser.add_argument('--partitions', default=None, help='Optional partitions.bin (0x8000)')
    args = parser.parse_args()

    if not os.path.isfile(args.bin):
        print(f'ERROR: firmware binary not found: {args.bin}', file=sys.stderr)
        return 1

    try:
        import gpiod
    except ImportError:
        print('ERROR: python3-libgpiod not installed (sudo apt install python3-libgpiod)', file=sys.stderr)
        return 1

    boot_chip = boot_line = None
    rst_chip = rst_line = None
    try:
        if args.rst_gpio is not None:
            print(f'Entering ROM bootloader via BOOT=BCM{args.boot_gpio}, RST=BCM{args.rst_gpio}...')
            boot_chip, boot_line = set_gpio(args.chip, args.boot_gpio, 0, gpiod)
            rst_chip, rst_line = set_gpio(args.chip, args.rst_gpio, 0, gpiod)
            time.sleep(0.15)
            rst_line.set_value(1)
            time.sleep(0.25)
            boot_line.set_value(1)
        else:
            print(f'Entering ROM bootloader via UART BOOT command + BOOT=BCM{args.boot_gpio}...')
            boot_chip, boot_line = set_gpio(args.chip, args.boot_gpio, 1, gpiod)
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
                boot_line.set_value(0)
                time.sleep(0.35)
            boot_line.set_value(1)
            time.sleep(0.1)

        cmd = [
            'esptool',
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

        # If RST is wired, guarantee a clean normal boot with BOOT released high
        if rst_line is not None:
            boot_line.set_value(1)
            time.sleep(0.05)
            rst_line.set_value(0)
            time.sleep(0.15)
            rst_line.set_value(1)
        print('Flash complete!')
        return 0
    finally:
        if boot_chip and boot_line:
            release_gpio(boot_chip, boot_line)
        if rst_chip and rst_line:
            release_gpio(rst_chip, rst_line)


if __name__ == '__main__':
    sys.exit(main())
