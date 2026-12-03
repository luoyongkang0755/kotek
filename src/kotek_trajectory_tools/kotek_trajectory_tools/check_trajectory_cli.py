"""CLI: run the offline checks over a recorded trajectory.

    ros2 run kotek_trajectory_tools check_trajectory <trajectory.jsonl>

Exit code 0 = data checks PASS (still NOT "safe to run on the real arm" --
that verdict additionally requires the station-side replay path; see
trajectory_check's module docstring and docs/station_replay_integration.md).
Exit code 1 = FAIL.
"""
import json
import sys

from .record_format import load_samples
from .trajectory_check import check_trajectory


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print(__doc__)
        return 2
    path = argv[0]
    meta_path = path.replace('trajectory.jsonl', 'meta.json')
    meta = {}
    try:
        with open(meta_path, 'r', encoding='utf-8') as f:
            meta = json.load(f)
    except OSError:
        print(f'note: no {meta_path} found; base-park evidence unavailable')
    samples = load_samples(path)
    report = check_trajectory(samples, meta)
    print(report.render())
    return 0 if report.ok else 1


if __name__ == '__main__':
    sys.exit(main())
