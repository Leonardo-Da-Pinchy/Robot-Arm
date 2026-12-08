"""Capture known loads through the running monitor, or review a measured curve.

This subscriber opens no I2C bus and has no motion client. Default mode is mock.
Loading and unloading curves belong in separate files to expose hysteresis.
"""
import argparse
import json
from pathlib import Path
import sys
import time

from .calibration import CaptureWindow, append_capture, finite, review
from .feedback import fresh_sample


def capture(args):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from std_msgs.msg import String

    window = CaptureWindow(args.hardware, args.samples, args.max_stddev, args.max_span, args.excitation)
    if not finite(args.timeout) or not 0 < args.timeout <= 120 or not finite(args.force_newtons) or args.force_newtons < 0:
        raise ValueError('Capture needs a finite nonnegative known load and timeout in (0,120] s')
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('pinchy_force_calibration_capture', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    done, errors = [], []

    def receive(message):
        if done or errors:
            return
        try:
            now = time.monotonic()
            data = fresh_sample(json.loads(message.data), now, args.hardware, now)
            if window.add(data):
                done.append(True)
        except (ValueError, TypeError) as error:
            errors.append(str(error))

    node.create_subscription(String, '/pinchy_force/status', receive,
                             QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE))
    try:
        deadline = time.monotonic()+args.timeout
        while not done and not errors:
            if time.monotonic() >= deadline:
                raise ValueError(f'Timed out waiting for distinct fresh ADC samples ({len(window.values)}/{args.samples})')
            executor.spin_once(timeout_sec=.05)
        if errors:
            raise ValueError(errors[0])
        point = window.point(args.force_newtons)
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
    data = append_capture(args.calibration, point, excitation=args.excitation, resistor=args.resistor,
                          hardware=args.hardware, context=args.assembly_id, direction=args.direction)
    return dict(saved=str(args.calibration), capture=point, review=review(data))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    p = commands.add_parser('capture')
    p.add_argument('--calibration', type=Path, required=True)
    p.add_argument('--force-newtons', type=float, required=True)
    p.add_argument('--assembly-id', required=True, help='Identify sensor/pen/holder/preload/circuit setup')
    p.add_argument('--hardware', action='store_true', help='Require the existing hardware monitor; no I2C is opened')
    p.add_argument('--excitation', type=float, required=True, help='Meter-measured divider excitation, not an inferred ADC baseline')
    p.add_argument('--resistor', type=float, required=True)
    p.add_argument('--direction', choices=('loading', 'unloading'), default='loading')
    p.add_argument('--samples', type=int, default=64)
    p.add_argument('--max-stddev', type=float, default=.02)
    p.add_argument('--max-span', type=float, default=.10)
    p.add_argument('--timeout', type=float, default=15.)
    p = commands.add_parser('review')
    p.add_argument('--calibration', type=Path, required=True)
    p.add_argument('--compare', type=Path, help='Independent unloading/validation curve from the same assembly')
    args = parser.parse_args(argv)
    try:
        if args.command == 'capture':
            result = capture(args)
        else:
            data = json.loads(args.calibration.read_text())
            result = review(data)
            if args.compare:
                from .calibration import read_calibration
                other = json.loads(args.compare.read_text())
                for key in ('assembly_id', 'excitation_v', 'resistor_ohm', 'mock_only'):
                    if data.get(key) != other.get(key):
                        raise ValueError('Cannot compare different assemblies/circuits/modes')
                curve = read_calibration(args.calibration, data['excitation_v'], data['resistor_ohm'],
                                         not data['mock_only'], data.get('assembly_id'))
                result['comparison'] = []
                review(other)
                for point in other['points']:
                    estimate, state = curve.curve.force(point['voltage_v'])
                    result['comparison'].append(dict(voltage_v=point['voltage_v'], known_force_n=point['force_n'],
                        estimated_force_n=estimate, error_n=None if estimate is None else estimate-point['force_n'], status=state))
        print(json.dumps(result, indent=2, allow_nan=False))
        return 0
    except (ValueError, TypeError, OSError, KeyboardInterrupt) as error:
        print(str(error) or 'Capture interrupted; no sample saved', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
