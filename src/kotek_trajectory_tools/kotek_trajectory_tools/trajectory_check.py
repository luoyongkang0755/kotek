"""Offline data-quality checks for a recorded sim trajectory.

Scope, stated plainly: a PASS here means "the data is complete, well-ordered
and self-consistent enough to HAND to the station replay path". It does NOT
mean the trajectory is safe to run on the real arm -- that additionally
requires the station-side replay node (deadman, e-stop, joint clamps, start-
pose match against the real arm's current state) which lives in the station
repository, outside this workspace.

Checks:
- required joints (joint1..6, joint7, joint8) present in every sample
- all values finite
- t_sim strictly monotonic; duplicate timestamps; inter-sample jumps
- t_wall monotonic (recording-gap detection)
- duration within [min_duration, max_duration]
- optional expected start/end arm poses (tolerance-gated)
- gripper width (joint7 - joint8, see gripper_width.py) within physical stroke
- base-park evidence: cmd_vel sample count + max abs linear/angular command.
  The wall-mount stage pins the chassis with a world-anchored parking brake
  and the wall-mount launch brings up NO base controller, so the expected
  evidence is "no /cmd_vel publisher at all" (count 0) or all-zero samples.
"""
import math

from . import gripper_width

REQUIRED_SIM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5',
                       'joint6', 'joint7', 'joint8']

# Sim-side noise floors, from measured behavior (bridge publishes at
# ~50-60 Hz effective; PhysX settling noise is sub-milliradian).
DEFAULT_MAX_DT_JUMP_S = 0.5       # gap > 0.5 s in sim time = dropped stretch
DEFAULT_POSE_TOL_RAD = 0.05
CMD_VEL_ZERO_TOL = 1e-6


class Finding:
    """One check outcome: 'ok' | 'warn' | 'fail'."""

    def __init__(self, level, check, detail):
        self.level = level
        self.check = check
        self.detail = detail

    def __repr__(self):
        return f'[{self.level.upper()}] {self.check}: {self.detail}'


class Report:
    def __init__(self):
        self.findings = []

    def add(self, level, check, detail):
        self.findings.append(Finding(level, check, detail))

    @property
    def ok(self):
        return not any(f.level == 'fail' for f in self.findings)

    def render(self):
        order = {'fail': 0, 'warn': 1, 'ok': 2}
        lines = [repr(f) for f in sorted(self.findings, key=lambda f: order[f.level])]
        lines.append(f"VERDICT: {'PASS' if self.ok else 'FAIL'} "
                     f'({sum(1 for f in self.findings if f.level == "fail")} fail / '
                     f'{sum(1 for f in self.findings if f.level == "warn")} warn)')
        return '\n'.join(lines)


def _finite(values):
    return all(math.isfinite(v) for v in values)


def check_trajectory(samples, meta=None, *,
                     expected_start_pose=None,
                     expected_end_pose=None,
                     pose_tol_rad=DEFAULT_POSE_TOL_RAD,
                     min_duration_s=10.0,
                     max_duration_s=3600.0,
                     max_dt_jump_s=DEFAULT_MAX_DT_JUMP_S):
    """Run all offline checks over ``samples`` (see record_format.load_samples).

    ``meta`` is the recorder's metadata dict; base-park evidence is read from
    ``meta['cmd_vel'] = {'samples': int, 'max_abs_linear': float,
    'max_abs_angular': float}``. ``expected_start_pose``/``expected_end_pose``
    are optional {joint_name: rad} dicts checked against the first/last
    sample's arm joints.
    """
    report = Report()

    if not samples:
        report.add('fail', 'nonempty', 'trajectory has zero samples')
        return report

    # -- joint completeness + finiteness --------------------------------
    names = set(samples[0]['pos'].keys())
    missing = [j for j in REQUIRED_SIM_JOINTS if j not in names]
    if missing:
        report.add('fail', 'joints.complete',
                   f'required joints missing from recording: {missing}')
    for i, s in enumerate(samples):
        if not set(s['pos'].keys()) >= set(REQUIRED_SIM_JOINTS):
            report.add('fail', 'joints.complete',
                       f'sample {i}: joints {set(REQUIRED_SIM_JOINTS) - set(s["pos"].keys())} missing')
            break
        if not (_finite(s['pos'].values()) and _finite(s['vel'].values())
                and math.isfinite(s['t_sim']) and math.isfinite(s['t_wall'])):
            report.add('fail', 'values.finite', f'sample {i}: non-finite value')
            break
    else:
        report.add('ok', 'joints.complete',
                   f'all {len(samples)} samples carry {sorted(names)}')
        report.add('ok', 'values.finite', 'all positions/velocities/stamps finite')

    # -- time ordering ----------------------------------------------------
    t_sims = [s['t_sim'] for s in samples]
    t_walls = [s['t_wall'] for s in samples]
    dts = [b - a for a, b in zip(t_sims, t_sims[1:])]
    nonpositive = sum(1 for d in dts if d <= 0.0)
    if nonpositive:
        report.add('fail', 'time.monotonic',
                   f'{nonpositive} non-positive sim-time deltas (duplicates/rewinds)')
    else:
        report.add('ok', 'time.monotonic', f'{len(dts)} sim-time deltas all positive')
    jumps = [d for d in dts if d > max_dt_jump_s]
    if jumps:
        report.add('warn', 'time.jumps',
                   f'{len(jumps)} sim-time gaps > {max_dt_jump_s}s '
                   f'(max {max(jumps):.3f}s) -- dropped stretches; replay timing '
                   'will compress them')
    wall_regressions = sum(1 for a, b in zip(t_walls, t_walls[1:]) if b < a)
    if wall_regressions:
        report.add('fail', 'time.wall', f'{wall_regressions} wall-clock regressions')
    else:
        report.add('ok', 'time.wall', 'wall clock monotonic')

    duration = t_sims[-1] - t_sims[0]
    if not (min_duration_s <= duration <= max_duration_s):
        report.add('fail', 'duration',
                   f'{duration:.1f}s outside [{min_duration_s}, {max_duration_s}]s')
    else:
        report.add('ok', 'duration', f'{duration:.1f}s')

    # -- start/end pose ---------------------------------------------------
    arm = REQUIRED_SIM_JOINTS[:6]
    for label, expected, sample in (
            ('start', expected_start_pose, samples[0]),
            ('end', expected_end_pose, samples[-1])):
        if expected is None:
            continue
        worst = max(abs(sample['pos'][j] - expected[j]) for j in expected)
        if worst <= pose_tol_rad:
            report.add('ok', f'pose.{label}',
                       f'max deviation {worst:.4f} rad <= {pose_tol_rad}')
        else:
            report.add('fail', f'pose.{label}',
                       f'max deviation {worst:.4f} rad > {pose_tol_rad}')

    # -- gripper width ------------------------------------------------------
    widths = [gripper_width.fingers_to_width(s['pos']['joint7'], s['pos']['joint8'])
              for s in samples]
    w_min, w_max = min(widths), max(widths)
    if w_min < -1e-6 or w_max > gripper_width.GRIPPER_MAX_WIDTH_M + 1e-6:
        report.add('fail', 'gripper.width',
                   f'width range [{w_min:.4f}, {w_max:.4f}]m outside physical stroke '
                   f'[0, {gripper_width.GRIPPER_MAX_WIDTH_M}]m -- finger sign '
                   'convention mismatch?')
    else:
        report.add('ok', 'gripper.width',
                   f'width range [{w_min:.4f}, {w_max:.4f}]m within stroke; '
                   f'open-anchor max {w_max:.4f}m (yaml gripper_open=0.04)')

    # -- base parked ---------------------------------------------------------
    cmd_vel = (meta or {}).get('cmd_vel')
    if cmd_vel is None:
        report.add('warn', 'base.parked',
                   'no cmd_vel evidence recorded; cannot confirm base parked '
                   '(wall-mount stage pins chassis via parking brake, but '
                   'independent evidence is missing)')
    else:
        n = cmd_vel.get('samples', 0)
        max_lin = cmd_vel.get('max_abs_linear', 0.0)
        max_ang = cmd_vel.get('max_abs_angular', 0.0)
        if n == 0:
            report.add('ok', 'base.parked',
                       'zero /cmd_vel samples -- no base controller commanded '
                       'anything (wall-mount launch has no base_control)')
        elif max_lin <= CMD_VEL_ZERO_TOL and max_ang <= CMD_VEL_ZERO_TOL:
            report.add('ok', 'base.parked',
                       f'{n} /cmd_vel samples, all zero')
        else:
            report.add('fail', 'base.parked',
                       f'{n} /cmd_vel samples, max |v|={max_lin:.4g} '
                       f'm/s max |w|={max_ang:.4g} rad/s -- base moved')

    return report
