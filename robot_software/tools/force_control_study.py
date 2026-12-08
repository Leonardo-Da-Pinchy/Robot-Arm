#!/usr/bin/python3
"""Export a hardware-free normal-pressure control experiment and plot."""
import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/pinchy_force'))
from pinchy_force.regulation import simulate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--plot', type=Path)
    args = parser.parse_args()
    result = simulate()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    if args.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        rows = result['samples']
        times = [r['time_s'] for r in rows]
        fig, axes = plt.subplots(2, 1, figsize=(8, 5), sharex=True, layout='constrained')
        axes[0].plot(times, [r['actual_force_n'] for r in rows], label='Simulated axial load')
        axes[0].axhspan(.45, .55, color='green', alpha=.15, label='Synthetic target band')
        axes[0].set_ylabel('Force (N)');axes[0].legend()
        axes[1].plot(times, [1000*r['normal_offset_m'] for r in rows], label='Outward correction')
        axes[1].plot(times, [1000*r['disturbance_m'] for r in rows], label='Surface disturbance', linestyle='--')
        axes[1].set_ylabel('Displacement (mm)');axes[1].set_xlabel('Time (s)');axes[1].legend()
        fig.suptitle('Offline pressure reference — synthetic mechanics; no robot commands')
        args.plot.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(args.plot, dpi=150)
        plt.close(fig)
    print(json.dumps({k:v for k,v in result.items() if k != 'samples'}, indent=2))


if __name__ == '__main__':
    main()
