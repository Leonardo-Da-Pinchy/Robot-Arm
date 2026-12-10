#!/usr/bin/env python3
"""Read or set the STS3215 position-loop gains (P 21, D 22, I 23) on the arm's servos.

Run with the robot stack STOPPED (the serial port must be free). No goals are sent.

  python3 tools/servo_gains.py show
  python3 tools/servo_gains.py set-i 2 --joints shoulder_lift elbow_flex wrist_flex

By default a write is temporary: the EEPROM lock stays on, so the servo uses the new value
until it loses power and then returns to its saved value. --persist unlocks the EEPROM, saves
the value and relocks it. Every write is read back.
"""
import argparse
import json
from pathlib import Path

from servo_setup import SetupBus

ROOT = Path(__file__).resolve().parents[1]
REGISTERS = {'P': 21, 'D': 22, 'I': 23, 'min_force': 24, 'deadzone_cw': 26, 'deadzone_ccw': 27, 'torque_on': 40, 'eeprom_lock': 55}


def show(bus, ids):
    rows = {}
    for name, servo in ids.items():
        bus.servo_id = servo
        rows[name] = {key: bus.byte(address) for key, address in REGISTERS.items()}
        print(f'{name:14s} id {servo}  ' + '  '.join(f'{k} {v}' for k, v in rows[name].items()))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('show', help='Read the gains of all six servos')
    seti = sub.add_parser('set-i', help='Set the integral gain on some joints')
    seti.add_argument('value', type=int)
    seti.add_argument('--joints', nargs='+', required=True)
    seti.add_argument('--persist', action='store_true', help='Save to EEPROM (survives power-off)')
    args = parser.parse_args()
    arm = json.loads((ROOT / 'calibration/arm.json').read_text())
    ids = {name: joint['servo_id'] for name, joint in arm['joints'].items()}
    bus = SetupBus(arm['port'], 1000000, None)
    try:
        if args.command == 'show':
            show(bus, ids)
            return 0
        if not 0 <= args.value <= 50:
            raise SystemExit('Keep the I gain small (0-50)')
        unknown = set(args.joints) - set(ids)
        if unknown:
            raise SystemExit('Unknown joints: ' + ', '.join(sorted(unknown)))
        before = show(bus, ids)
        for name in args.joints:
            bus.servo_id = ids[name]
            try:
                if args.persist:
                    bus.write_byte(55, 0)
                bus.write_byte(REGISTERS['I'], args.value)
            finally:
                if args.persist:
                    bus.write_byte(55, 1)
            got = bus.byte(REGISTERS['I'])
            if got != args.value:
                raise SystemExit(f'{name}: I reads back {got}, not {args.value}')
            print(f'{name}: I {before[name]["I"]} -> {got}' + (' (saved)' if args.persist else ' (until power-off)'))
        return 0
    finally:
        bus.close()


if __name__ == '__main__':
    raise SystemExit(main())
