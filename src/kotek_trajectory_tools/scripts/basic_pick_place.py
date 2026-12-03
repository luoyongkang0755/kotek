"""One-command candidate verification and full isolated Isaac pick/place replay."""

import argparse
import fcntl
import json
import os
from pathlib import Path
import subprocess
import sys
from datetime import datetime, timezone


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', nargs='?', choices=('check', 'simulate'), default='simulate')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[3]
    candidate = root / 'data/station_replay_candidate_07'
    recording = root / 'src/bags/pick_place_07/pick_place_07_0.mcap'
    config_path = root / 'src/kotek_bringup/config/bag_replay_validation_65mm.yaml'
    sys.path.insert(0, str(candidate / 'runtime'))
    import yaml
    from kotek_teleop.prepared_replay import load_prepared_trajectory

    config = yaml.safe_load(config_path.read_text())
    trajectory = load_prepared_trajectory(
        candidate / 'replay_trajectory.json', recording, candidate / 'runtime/kotek_teleop',
        config['bag_reference_phase_window_s'], config['bag_min_contact_gap_m'])
    print(f'PASS: recording/runtime checks; trajectory {trajectory.duration:.2f} s', flush=True)
    print('Real start pose (rad):', trajectory.feedback_at(0).joints, flush=True)
    print('Gripper start width (m):', trajectory.feedback_at(0).width_m, flush=True)
    if args.action == 'check':
        print('File checks only; no motion command sent.', flush=True)
        return 0

    with open(f'/tmp/kotek-basic-pick-place-{os.getuid()}.lock', 'w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('another one-command replay is running') from None
        for proc in Path('/proc').iterdir():
            if not proc.name.isdecimal():
                continue
            try:
                command = (proc / 'cmdline').read_bytes().split(b'\0')
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                continue
            if command and Path(os.fsdecode(command[0])).name.startswith('python') and any(
                    Path(os.fsdecode(arg)).name in ('run_wall_stage.py', 'replay_wall_bag_test.py')
                    for arg in command[1:] if arg):
                raise RuntimeError('an Isaac source/replay process is already running')
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
        output = root / 'data/recording_pick_place_07' / ('one_click_' + stamp)
        log = output.with_suffix('.log')
        environment = os.environ.copy()
        environment.update(ROS_DOMAIN_ID='78', KOTEK_WITH_ROS='1')
        command = [str(root / 'run_isaac.sh'), str(root /
                   'src/kotek_isaac_stage/kotek_isaac_stage/replay_wall_bag_test.py'),
                   '--station-source', str(candidate / 'runtime'),
                   '--trajectory', str(candidate / 'replay_trajectory.json'),
                   '--config', str(config_path), '--output-dir', str(output), '--gate-tests']
        print('Starting isolated Isaac replay; no real-arm publisher. Log:', log, flush=True)
        with log.open('w') as stream:
            result = subprocess.run(command, cwd=root, env=environment,
                                    stdout=stream, stderr=subprocess.STDOUT, check=False)
        result_path = output / 'result.json'
        if result.returncode or not result_path.is_file():
            raise RuntimeError(f'Isaac replay failed; inspect {log}')
        verdict = subprocess.run([
            sys.executable, str(root / 'src/kotek_trajectory_tools/scripts/summarize_isaac_replay.py'),
            '--result', str(result_path), '--log', str(log), '--config', str(config_path)],
            cwd=root, check=False)
        report = json.loads(result_path.read_text())
        print('Simulation verdict:', 'PASS' if verdict.returncode == 0 else 'FAIL', flush=True)
        print('Result:', result_path, flush=True)
        print('Hardware execution validated:', report['physical_summary']['hardware_execution_validated'],
              flush=True)
        return verdict.returncode


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (RuntimeError, ValueError, OSError) as error:
        print(f'STOP: {error}', file=sys.stderr)
        sys.exit(1)
