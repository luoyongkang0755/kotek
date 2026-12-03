"""Tests for record_format: JSONL sample (de)serialization."""
import math

import pytest

from kotek_trajectory_tools.record_format import (
    line_to_sample,
    load_samples,
    sample_to_line,
)


def _pos(t=0.0):
    names = [f'joint{i}' for i in range(1, 7)] + ['joint7', 'joint8']
    return {n: 0.01 + t for n in names}, {n: 0.0 for n in names}


def test_round_trip():
    pos, vel = _pos(1.0)
    line = sample_to_line(10.5, 1699999999.25, pos, vel)
    s = line_to_sample(line)
    assert s['t_sim'] == 10.5
    assert s['t_wall'] == 1699999999.25
    assert s['pos'] == pos
    assert s['vel'] == vel


def test_rejects_missing_keys():
    with pytest.raises(ValueError, match='missing keys'):
        line_to_sample('{"t_sim": 1.0, "pos": {}, "vel": {}}')


def test_rejects_pos_vel_mismatch():
    pos, vel = _pos()
    del vel['joint8']
    with pytest.raises(ValueError, match='mismatch'):
        line_to_sample(sample_to_line(0.0, 0.0, pos, vel))


def test_load_samples_skips_blank_lines_and_reports_lineno(tmp_path):
    pos, vel = _pos()
    good = sample_to_line(0.0, 0.0, pos, vel)
    p = tmp_path / 'trajectory.jsonl'
    p.write_text(good + '\n\n' + good.replace('"t_sim": 0.0', '"t_sim": 0.1') + '\n')
    samples = load_samples(str(p))
    assert len(samples) == 2
    assert [s['t_sim'] for s in samples] == [0.0, 0.1]

    p.write_text(good + '\n{"bogus": true}\n')
    with pytest.raises(ValueError, match=r':2:'):
        load_samples(str(p))


def test_nan_round_trips_as_nonfinite():
    pos, vel = _pos()
    pos['joint3'] = float('nan')
    s = line_to_sample(sample_to_line(0.0, 0.0, pos, vel))
    assert math.isnan(s['pos']['joint3'])
