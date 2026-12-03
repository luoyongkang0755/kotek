"""Sample (de)serialization for the sim trajectory recorder.

Format: one JSON object per line (JSONL). Each sample carries both clocks the
replay path needs:

- ``t_sim``  -- the message header stamp (Isaac sim time). Trajectory geometry
  and event ordering live on this clock; the sim runs at ~0.5-1.0x wall speed,
  so sim-time deltas are the only faithful inter-sample intervals.
- ``t_wall`` -- the recorder's receive time (host wall clock, unix seconds).
  Lets the offline checker detect recording gaps (executor stalls, DDS loss)
  independently of sim time.

Per sample: ``{"t_sim": float, "t_wall": float, "pos": {name: rad, ...},
"vel": {name: rad/s, ...}}``. ``vel`` is informational only -- it must never
be mapped onto the real arm's MOVE-J speed parameter (see
``real_arm_command``).
"""
import json

SAMPLE_KEYS = ('t_sim', 't_wall', 'pos', 'vel')


def sample_to_line(t_sim: float, t_wall: float, pos: dict, vel: dict) -> str:
    """Serialize one recorder sample to a JSONL line."""
    return json.dumps({
        't_sim': float(t_sim),
        't_wall': float(t_wall),
        'pos': {str(k): float(v) for k, v in pos.items()},
        'vel': {str(k): float(v) for k, v in vel.items()},
    })


def line_to_sample(line: str) -> dict:
    """Parse one JSONL line back into a sample dict."""
    obj = json.loads(line)
    missing = [k for k in SAMPLE_KEYS if k not in obj]
    if missing:
        raise ValueError(f'sample missing keys {missing}: {line[:80]!r}')
    if set(obj['pos'].keys()) != set(obj['vel'].keys()):
        raise ValueError('pos/vel joint-name mismatch')
    return obj


def load_samples(path: str) -> list:
    """Load a JSONL trajectory file, skipping blank lines."""
    samples = []
    with open(path, 'r', encoding='utf-8') as f:
        for lineno, line in enumerate(f, 1):
            if not line.strip():
                continue
            try:
                samples.append(line_to_sample(line))
            except ValueError as exc:
                raise ValueError(f'{path}:{lineno}: {exc}') from exc
    return samples
