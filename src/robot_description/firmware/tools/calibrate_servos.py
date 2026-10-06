#!/usr/bin/env python3
"""Guided two-point servo calibration for the robot_esp32 firmware, over USB.

You judge the poses by eye; this script moves the joints in small steps,
records the pulses and checks each servo. It needs the robot_esp32 firmware
with this robot's channel map (`pos` shows a JOINT column).

    python3 calibrate_servos.py                 # /dev/ttyUSB0
    python3 calibrate_servos.py --port /dev/ttyACM0
    python3 calibrate_servos.py --dry-run       # no hardware, prints commands

Robot on a stand, feet in the air. Close the Arduino Serial Monitor first
(only one program can use the port). Results go to ~/robot_calibration.json.
"""
import argparse
import json
import os
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

US_PER_DEG = 2000.0 / 180.0   # MG995 nominal: 500..2500 us over 180 deg
SCALE_TOL = 0.15              # same plausibility limit the firmware uses at boot
STEP_US, STEP_S = 20, 0.04    # ramp: 20 us every 40 ms (~500 us/s)

# This robot's wiring (robot_esp32.ino channelOf): leg -> hip, knee, shoulder channel.
LEGS: List[Tuple[str, int, int, int]] = [('FL', 6, 2, 10), ('FR', 7, 3, 11),
                                         ('RL', 4, 0, 8), ('RR', 5, 1, 9)]
# Reference angles = firmware CAL_Q_A/B (deg); 'fit' = joint angle at 1500 us
# (the assembly pose) per the reassembly plan.
JOINTS: Dict[str, dict] = {
    'hip': dict(A=0.0, B=-60.0, fit=-45.0,
                a='line hip shaft -> knee bearing VERTICAL',
                b='that line at 60 deg, knee toward the REAR'),
    'knee': dict(A=0.0, B=90.0, fit=60.0,
                 a='lower leg STRAIGHT, in line with the upper leg',
                 b='lower leg at 90 deg to the upper leg, foot toward the HEAD'),
    'shoulder': dict(A=0.0, B=25.0, fit=0.0,
                     a='leg hanging STRAIGHT DOWN (look from the front)',
                     b="25 deg, foot toward the robot's RIGHT side"),
}
KEYS = {'+': 20, '-': -20, '++': 100, '--': -100, 'f+': 5, 'f-': -5}
HELP = ("  + / -   20 us     ++ / --  100 us     f+ / f-  5 us     <number>  go to that pulse\n"
        "  r  record this point     s  skip this point     q  quit (saves what you have)")


class FakeSerial:
    """--dry-run: prints what would be sent."""

    def write(self, data: bytes) -> None:
        print(f'    [would send] {data.decode().strip()}')

    def readline(self) -> bytes:
        time.sleep(0.1)
        return b''

    def close(self) -> None:
        pass


class Robot:
    def __init__(self, port: str, dry: bool) -> None:
        self.us = [1500] * 12
        self.lines: List[str] = []
        if dry:
            self.ser = FakeSerial()
            self.lines.append(' CH | JOINT       | STATE')  # pretend the right firmware answered
            return
        import serial  # python3-serial
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = port, 115200, 0.1
        self.ser.dtr = self.ser.rts = False   # avoid the auto-reset on open (most boards)
        try:
            self.ser.open()
        except serial.SerialException as e:
            sys.exit(f'Cannot open {port}: {e}\n'
                     'Busy: close the Arduino Serial Monitor (or the IDE). '
                     'Permission denied: log out and in after joining the dialout group.')
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self) -> None:
        while True:
            line = self.ser.readline().decode(errors='replace').strip()
            if line:
                self.lines.append(line)
                if not line.startswith('ch') and 'manual mode' not in line:
                    print(f'    esp32> {line}')

    def send(self, cmd: str) -> None:
        self.ser.write((cmd + '\n').encode())

    def move(self, ch: int, target: int) -> None:
        """Ramp one servo to target in small steps (no jumps)."""
        target = max(500, min(2500, int(target)))
        while self.us[ch] != target:
            d = target - self.us[ch]
            self.us[ch] += max(-STEP_US, min(STEP_US, d))
            self.send(f'jog {ch} {self.us[ch]}')
            time.sleep(STEP_S)


def check_firmware(robot: Robot, dry: bool) -> None:
    if not dry:
        time.sleep(2.0)               # in case the ESP32 did reset on open
    robot.send('pos')
    time.sleep(1.0)
    if not any('JOINT' in ln for ln in robot.lines):
        sys.exit('The ESP32 did not answer `pos` with a JOINT column: wrong firmware (flash the '
                 'robot_esp32 sketch with your channel map) or wrong port.')
    robot.send('home')                # all servos to 1500 = assembly pose
    time.sleep(1.0)
    robot.us = [1500] * 12


def find_point(robot: Robot, ch: int, name: str, text: str) -> Optional[int]:
    print(f'\n  >> {name}: {text}')
    print(f'     now at {robot.us[ch]} us. Adjust until it looks right, then r.')
    while True:
        cmd = input(f'  {name} [{robot.us[ch]}] > ').strip().lower()
        if cmd in KEYS:
            robot.move(ch, robot.us[ch] + KEYS[cmd])
        elif cmd.isdigit():
            if abs(int(cmd) - robot.us[ch]) > 300:
                print('     more than 300 us away: use ++/-- steps so nothing swings into the stand')
            else:
                robot.move(ch, int(cmd))
        elif cmd == 'r':
            print(f'     recorded {robot.us[ch]} us')
            return robot.us[ch]
        elif cmd == 's':
            return None
        elif cmd == 'q':
            raise KeyboardInterrupt
        else:
            print(HELP)


def check_servo(kind: str, a: int, b: int) -> Tuple[bool, str]:
    j = JOINTS[kind]
    scale = (b - a) / (j['B'] - j['A'])                 # us per deg, sign = direction
    fit_deg = j['A'] + (1500 - a) / scale if scale else float('nan')
    ok = abs(abs(scale) / US_PER_DEG - 1) <= SCALE_TOL
    msg = (f'scale {abs(scale):.1f} us/deg (nominal {US_PER_DEG:.1f}), horn fitted at {fit_deg:+.0f} deg '
           f'(planned {j["fit"]:+.0f})')
    if not ok:
        msg += ' -> scale implausible: one of the two poses was probably misjudged'
    elif abs(fit_deg - j['fit']) > 25:
        msg += ' -> horn far from plan: check the poses, or the servo has little travel left one way'
    return ok, msg


def calibrate_joint(robot: Robot, leg: str, kind: str, ch: int, res: Dict[int, List[int]]) -> None:
    j = JOINTS[kind]
    while True:
        # Start each point from 1500 so every target is approached the same
        # way (outward from the assembly pose): gear play then shifts nothing.
        robot.move(ch, 1500)
        a = find_point(robot, ch, f'{leg} {kind} (ch {ch}) A', j['a'])
        robot.move(ch, 1500)
        b = find_point(robot, ch, f'{leg} {kind} (ch {ch}) B', j['b']) if a is not None else None
        if a is None or b is None:
            print(f'     {leg} {kind} skipped')
            return
        ok, msg = check_servo(kind, a, b)
        print(f'     {msg}')
        if ok or input('     redo this servo? [Y/n] ').strip().lower() == 'n':
            res[ch] = [a, b]
            return


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--out', default=os.path.expanduser('~/robot_calibration.json'))
    args = ap.parse_args()

    robot = Robot(args.port, args.dry_run)
    res: Dict[int, List[int]] = {}
    try:
        check_firmware(robot, args.dry_run)
        print('Robot on the stand, feet in the air? Each leg: hip, knee, shoulder.\n' + HELP)
        for leg, hip, knee, shoulder in LEGS:
            print(f'\n===== {leg} leg (hip ch {hip}, knee ch {knee}, shoulder ch {shoulder}) =====')
            calibrate_joint(robot, leg, 'hip', hip, res)
            if hip in res:
                print('     hip back to its A pulse: upper leg vertical for the knee')
                robot.move(hip, res[hip][0])
            calibrate_joint(robot, leg, 'knee', knee, res)
            robot.move(knee, 1500)
            robot.move(hip, 1500)
            calibrate_joint(robot, leg, 'shoulder', shoulder, res)
            robot.move(shoulder, 1500)
    except KeyboardInterrupt:
        print('\nstopped')
    finally:
        robot.send('home')
        time.sleep(0.5)
        robot.ser.close()

    with open(args.out, 'w') as f:
        json.dump({'time': time.strftime('%Y-%m-%d %H:%M'),
                   'A': {ch: v[0] for ch, v in sorted(res.items())},
                   'B': {ch: v[1] for ch, v in sorted(res.items())}}, f, indent=1)
    names = {ch: f'{leg}{k[0]}' for leg, *chs in LEGS for k, ch in zip(('hip', 'knee', 'shoulder'), chs)}
    print(f'\nSaved {len(res)}/12 servos to {args.out}. Send this to Claude:')
    print('ch: ' + ''.join(f'{ch:>6}' for ch in range(12)))
    print('    ' + ''.join(f'{names[ch]:>6}' for ch in range(12)))
    for i, row in enumerate('AB'):
        print(f'{row}:  ' + ''.join(f'{res[ch][i] if ch in res else "----":>6}' for ch in range(12)))


if __name__ == '__main__':
    main()
