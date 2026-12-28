#!/usr/bin/env python3
"""Safe interactive motor direction & sign test for RasBot (via ESP32-C3 UART).

Lift the robot wheels off the ground before running!
Always sends STOP on exit, Ctrl-C, or SIGTERM.
"""

import argparse
import signal
import sys
import time
import serial


def main() -> int:
    parser = argparse.ArgumentParser(description='Interactive RasBot motor sign test')
    parser.add_argument('--port', default='/dev/ttyAMA0')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--pwm', type=int, default=90, help='Low test PWM (clamped to 120)')
    parser.add_argument('--duration', type=float, default=0.8, help='Pulse duration in seconds')
    args = parser.parse_args()

    pwm = max(20, min(120, args.pwm))
    dur = max(0.2, min(2.0, args.duration))

    ser = serial.Serial(args.port, args.baud, timeout=0.5, write_timeout=0.5)

    def send_stop(*_args):
        try:
            ser.write(b'STOP\n')
            ser.flush()
        except Exception:
            pass

    def sig_handler(_signum, _frame):
        send_stop()
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, sig_handler)

    try:
        ser.write(b'PING\n')
        ser.flush()
        time.sleep(0.2)
        print('Ensure wheels are LIFTED off the ground!')
        tests = [
            ('LEFT motor forward', f'SPEED {pwm} 0'),
            ('RIGHT motor forward', f'SPEED 0 {pwm}'),
            ('BOTH forward', f'SPEED {pwm} {pwm}'),
            ('SPIN CCW (left turn)', f'SPEED {-pwm} {pwm}'),
        ]
        for label, cmd in tests:
            input(f'Press Enter to run: {label} ({cmd}, {dur:.1f}s) ...')
            ser.write((cmd + '\n').encode('ascii'))
            ser.flush()
            time.sleep(dur)
            send_stop()
            print('  Stopped.')
        print('Done! Update left_sign, right_sign, swap_motors in rasbot_params.yaml if needed.')
    except KeyboardInterrupt:
        print('\nInterrupted — stopping motors.')
    finally:
        send_stop()
        ser.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
