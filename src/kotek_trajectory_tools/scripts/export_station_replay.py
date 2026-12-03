"""Export MCAP with the exact station decoder, without ROS initialization."""

import argparse
import hashlib
import json
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--station-source', required=True)
    parser.add_argument('--mcap', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    sys.path.insert(0, args.station_source)
    from kotek_teleop.bag_replay import load_mcap

    trajectory = load_mcap(args.mcap)
    trajectory.validate_real()
    sources = {}
    for name in ('bag_replay.py', 'leader_mapping.py', 'piper_leader_node.py'):
        path = Path(args.station_source) / 'kotek_teleop' / name
        sources[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    result = {
        'source_mcap_sha256': hashlib.sha256(Path(args.mcap).read_bytes()).hexdigest(),
        'station_source_sha256': sources,
        'duplicates': trajectory.duplicates,
        'duration_s': trajectory.duration,
        'samples': [sample.__dict__ for sample in trajectory.samples],
    }
    Path(args.output).write_text(json.dumps(result), encoding='utf-8')
    print(f'Exported {len(trajectory.samples)} points, {trajectory.duration}s')


if __name__ == '__main__':
    main()
