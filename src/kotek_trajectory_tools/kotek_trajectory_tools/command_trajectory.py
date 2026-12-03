"""Named command merging and reference tracking for station replay validation.

Import with the reviewed station package on PYTHONPATH. This module never
initializes ROS or sends commands. Recorded achieved feedback remains distinct
from commanded positions, especially when fingers are blocked by an object.
"""

import math
from bisect import bisect_left, bisect_right

from kotek_teleop.bag_replay import Replay, Sample, Trajectory
from kotek_teleop.leader_mapping import JOINT_AXIS_SIGN


NAMES = tuple(f'joint{i}' for i in range(1, 9))


def checked_positions(names, values, complete=False):
    """Reject unknown, missing, duplicated and nonfinite coordinates."""
    if len(names) != len(values) or len(set(names)) != len(names) or not names:
        raise ValueError('invalid names/positions')
    positions = dict(zip(names, values))
    if any(name not in NAMES for name in names):
        raise ValueError('unknown command joint')
    if complete and set(names) != set(NAMES):
        raise ValueError('incomplete reference feedback')
    if not all(math.isfinite(value) for value in values):
        raise ValueError('nonfinite position')
    return positions


def samples_from_snapshots(snapshots, origin):
    """Keep true arm radians and total jaw opening as independent coordinates."""
    return [{'time_s': (stamp - origin) / 1e9,
             'joints': [positions[name] for name in NAMES[:6]],
             'width_m': positions['joint7'] - positions['joint8']}
            for stamp, positions in snapshots]


def build_payload(commands, feedback, pre_roll_s, phase_events=()):
    """Use last received joint update at each sim stamp, preserving raw bag.

    commands/feedback are tuples of (header_ns, receipt_ns, names, positions)
    in bag order. Receipt order breaks ties only; it never replaces sim time.
    A same-time arm update cannot erase an independent gripper update.
    """
    if not math.isfinite(pre_roll_s) or pre_roll_s <= 0:
        raise ValueError('pre-roll must be positive')
    if not commands or not feedback:
        raise ValueError('command and feedback streams are both required')
    refs = {}
    previous_stamp = previous_receipt = None
    for stamp, receipt, names, positions in feedback:
        if previous_stamp is not None and stamp < previous_stamp:
            raise ValueError('backward feedback timestamp')
        if previous_receipt is not None and receipt < previous_receipt:
            raise ValueError('backward feedback receipt order')
        refs[stamp] = checked_positions(names, positions, complete=True)
        previous_stamp, previous_receipt = stamp, receipt
    first_command = commands[0][0]
    origin = max(min(refs), first_command - round(pre_roll_s * 1e9))
    earlier = [stamp for stamp in refs if stamp <= origin]
    if not earlier:
        raise ValueError('no initial feedback before commands')
    initial = refs[max(earlier)].copy()
    if max(refs) < commands[-1][0]:
        raise ValueError('feedback does not cover final command')
    targets = initial.copy()
    snapshots = {origin: targets.copy()}
    previous_stamp = previous_receipt = None
    same_stamp = {}
    changed = duplicates = 0
    max_finger_center = 0.0
    for stamp, receipt, names, positions in commands:
        update = checked_positions(names, positions)
        if stamp < origin:
            raise ValueError('command precedes chosen origin')
        if previous_stamp is not None and stamp < previous_stamp:
            raise ValueError('backward command timestamp')
        if previous_receipt is not None and receipt < previous_receipt:
            raise ValueError('backward command receipt order')
        if stamp == previous_stamp:
            duplicates += 1
            changed += sum(name in same_stamp and same_stamp[name] != value
                           for name, value in update.items())
        else:
            same_stamp = {}
        same_stamp.update(update)
        targets.update(update)  # omitted coordinates hold; they never become zero
        snapshots[stamp] = targets.copy()
        max_finger_center = max(max_finger_center,
                               abs((targets['joint7'] + targets['joint8']) / 2))
        previous_stamp, previous_receipt = stamp, receipt
    end = max(refs)
    snapshots[end] = targets.copy()  # preserve final holding/settling interval
    reference_snapshots = [(origin, initial)] + [
        (stamp, positions) for stamp, positions in refs.items() if stamp > origin]
    contact_windows = []
    contact_start = None
    for stamp, receipt, stage, progress in sorted(phase_events):
        if not math.isfinite(progress) or not 0 <= progress <= 1:
            raise ValueError('invalid recorded action progress')
        if stage == 'CLOSE_GRIPPER' and progress >= 1:
            if contact_start is None:
                contact_start = stamp
        elif stage == 'OPEN_GRIPPER' or (stage == 'CLOSE_GRIPPER' and progress < 1):
            if contact_start is not None:
                contact_windows.append([(contact_start - origin) / 1e9,
                                        (stamp - origin) / 1e9])
                contact_start = None
    if contact_start is not None:
        contact_windows.append([(contact_start - origin) / 1e9, (end - origin) / 1e9])
    return {
        'format': 'station_command_reference_v1',
        'policy': ('last received update per joint per header stamp; '
                   'zero-order held commands, interpolated feedback'),
        'origin_sim_stamp_ns': origin,
        'raw_command_count': len(commands), 'duplicate_command_stamps': duplicates,
        'changed_same_stamp_joint_updates': changed,
        'max_finger_center_offset_m': max_finger_center,
        'contact_windows_s': contact_windows,
        'phase_clock_policy': 'latest received /clock at action-feedback receipt',
        'command_samples': samples_from_snapshots(sorted(snapshots.items()), origin),
        'reference_samples': samples_from_snapshots(reference_snapshots, origin),
        'hardware_execution_validated': False,
    }


def make_trajectory(samples, coordinate_frame='real'):
    """Decode prepared samples with exactly one explicit coordinate conversion.

    Station's MCAP loader now flips Isaac J6. Prepared JSON must not depend on
    that loader's changing implicit convention: this boundary owns conversion.
    Reuse the station interpolation and real-limit methods on validated samples.
    """
    if coordinate_frame not in ('real', 'isaac_urdf'):
        raise ValueError('unknown joint coordinate frame')
    result = Trajectory.__new__(Trajectory)
    result.samples = []
    result.duplicates = 0
    for sample in samples:
        stamp = float(sample['time_s'])
        joints = tuple(float(x) for x in sample['joints'])
        width = float(sample['width_m'])
        if len(joints) != 6 or not all(math.isfinite(x) for x in (stamp, width) + joints):
            raise ValueError('invalid prepared sample')
        if (not result.samples and stamp != 0) or (
                result.samples and stamp <= result.samples[-1].time_s):
            raise ValueError('prepared timestamps must start at zero and strictly increase')
        if coordinate_frame == 'isaac_urdf':
            joints = tuple(JOINT_AXIS_SIGN[name] * value
                           for name, value in zip(NAMES[:6], joints))
        result.samples.append(Sample(stamp, joints, width))
    if len(result.samples) < 2:
        raise ValueError('trajectory requires at least two samples')
    result.times = [sample.time_s for sample in result.samples]
    result.duration = result.times[-1]
    result.validate_real()
    return result


class CommandTrajectory:
    """Outgoing command trajectory paired with expected achieved feedback."""

    def __init__(self, payload):
        if payload['format'] != 'station_command_reference_v1':
            raise ValueError('unsupported command payload')
        self.joint_coordinate_frame = payload.get('joint_coordinate_frame', 'real')
        self.commands = make_trajectory(payload['command_samples'], self.joint_coordinate_frame)
        self.reference = make_trajectory(payload['reference_samples'], self.joint_coordinate_frame)
        self.arm_target_mode = payload.get('arm_target_mode', 'recorded_command')
        if self.arm_target_mode not in ('recorded_command', 'recorded_feedback'):
            raise ValueError('unsupported arm target mode')
        if abs(self.commands.duration - self.reference.duration) > 1e-9:
            raise ValueError('command/reference coverage mismatch')
        self.samples = self.commands.samples
        self.duration = self.commands.duration
        self.contact_windows = payload['contact_windows_s']
        self.reference_phase_window_s = float(payload.get('reference_phase_window_s', 0.25))
        if not math.isfinite(self.reference_phase_window_s) or self.reference_phase_window_s < 0:
            raise ValueError('invalid reference phase window')
        self.minimum_contact_gap_m = float(payload.get('minimum_contact_gap_m', 0.003))
        if not math.isfinite(self.minimum_contact_gap_m) or self.minimum_contact_gap_m <= 0:
            raise ValueError('invalid minimum contact gap')
        self._contact_profiles = {}
        previous_end = 0.0
        for start, end in self.contact_windows:
            if (not all(math.isfinite(x) for x in (start, end))
                    or not previous_end <= start < end <= self.duration):
                raise ValueError('invalid contact validation window')
            previous_end = end
        self.checkpoints = sorted({point for window in self.contact_windows for point in window})

    def target_at(self, elapsed):
        """Return desired positions, including the ORIGINAL squeeze command."""
        # Position targets latch. Do not interpolate into a future update
        # across a dwell and start opening/closing earlier than recorded.
        elapsed = max(0.0, min(self.duration, elapsed))
        index = max(0, bisect_right(self.commands.times, elapsed) - 1)
        sample = self.samples[index]
        # A separately selected experiment follows the achieved arm path,
        # while retaining the squeeze/open commands. Never substitute blocked
        # jaw feedback: doing so would remove the grasping force target.
        joints = (self.feedback_at(elapsed).joints
                  if self.arm_target_mode == 'recorded_feedback' else sample.joints)
        return Sample(elapsed, joints, sample.width_m)

    def feedback_at(self, elapsed):
        """Return recorded achieved positions, including blocked finger opening."""
        return self.reference.target_at(elapsed)

    def nearest_feedback(self, elapsed, actual):
        """Match all six joints to ONE recorded pose within a bounded phase window.

        Never choose a different time for each joint. At start/end use exact
        reference poses. Dense recorded knots plus interpolated window edges
        bound time uncertainty independently of the angular error tolerance.
        """
        if actual is None or elapsed <= 0 or elapsed >= self.duration:
            return self.feedback_at(elapsed)
        lower = max(0.0, elapsed - self.reference_phase_window_s)
        upper = min(self.duration, elapsed + self.reference_phase_window_s)
        first = bisect_left(self.reference.times, lower)
        last = bisect_right(self.reference.times, upper)
        candidates = self.reference.samples[first:last] + [
            self.feedback_at(lower), self.feedback_at(elapsed), self.feedback_at(upper)]
        return min(candidates, key=lambda sample: (
            max(abs(x-y) for x, y in zip(actual.joints, sample.joints)),
            abs(sample.time_s - elapsed)))

    def tracking_target_at(self, elapsed, actual=None):
        """Check geometric path error with bounded phase; keep jaw contact checks."""
        command = self.target_at(elapsed)
        recorded_width = self.feedback_at(elapsed).width_m
        window = self.contact_window_at(elapsed)
        if window is not None:
            lower, upper = self.contact_profile(window)
            width = (recorded_width if actual is None
                     else max(lower, min(upper, actual.width_m)))
        elif actual is None:
            width = command.width_m
        else:
            # During a recorded free stroke, allow the opening between its
            # command and recorded response, with the unchanged tolerance.
            # Recorded CLOSE completion instead requires the object width.
            lower = min(command.width_m, recorded_width)
            upper = max(command.width_m, recorded_width)
            width = max(lower, min(upper, actual.width_m))
        reference = self.nearest_feedback(elapsed, actual)
        return Sample(command.time_s, reference.joints, width)

    def contact_window_at(self, elapsed, before_open=False):
        """Optionally include the preceding hold when checking an opening boundary."""
        for start, end in self.contact_windows:
            if start <= elapsed < end or (before_open and elapsed == end):
                return start, end
        return None

    def contact_profile(self, window):
        """A rotated rigid object need not have identical width at identical times.

        Bound width by the recorded holding interval. The same 3 mm readback
        tolerance is applied by Replay.matches; empty-air rejection below is
        independent of this envelope. See gripperContactReadback in the C++
        manipulator and docs/pick_and_delivery_report.md section 4.16.
        """
        if window not in self._contact_profiles:
            start, end = window
            values = [sample.width_m for sample in self.reference.samples
                      if start <= sample.time_s < end]
            values += [self.feedback_at(start).width_m, self.feedback_at(end - 1e-9).width_m]
            self._contact_profiles[window] = min(values), max(values)
        return self._contact_profiles[window]

    def contact_present(self, actual, elapsed, before_open=False):
        """Reuse the original blocked-closure criterion: total gap > 2*1.5 mm."""
        window = self.contact_window_at(elapsed, before_open)
        if window is None:
            return True
        command_time = min(elapsed, window[1] - 1e-9)
        command = self.target_at(command_time)
        return actual.width_m - command.width_m > self.minimum_contact_gap_m + 1e-12

    def checkpoint_target(self, elapsed, actual):
        """Exact six-axis reference, plus bounded physically blocked grip."""
        reference = self.feedback_at(elapsed)
        window = self.contact_window_at(elapsed, before_open=True)
        width = reference.width_m
        if window is not None:
            lower, upper = self.contact_profile(window)
            width = max(lower, min(upper, actual.width_m))
        return Sample(elapsed, reference.joints, width)

    def validate_real(self):
        """Reject either stream when outside the existing station bounds."""
        self.commands.validate_real()
        self.reference.validate_real()


class CommandReplay(Replay):
    """Reuse station gates and time handling, checking the recorded reference.

    No tolerance is increased and no feedback check is skipped. An empty
    gripper closing to the command instead of the recorded object width will
    still fail reference tracking. This is a local validation adapter, not a
    deployed hardware control change.
    """

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._last_actual = self._pause_actual = None
        self._passed_checkpoints = set()
        self._checkpoint_wait = None

    def matches(self, actual, target):
        """Keep 0.03 rad geometric tolerance; time slack is separately bounded."""
        if (actual is None or len(actual.joints) != 6
                or not all(math.isfinite(x) for x in actual.joints + (actual.width_m,))):
            return False
        if self.state in ('idle', 'aborted', 'complete', 'ready'):
            return super().matches(actual, self.trajectory.feedback_at(self.elapsed
                                    if self.state == 'ready' else 0.0))
        if self.state == 'paused' and self._pause_actual is not None:
            return super().matches(actual, self._pause_actual)
        if not self.trajectory.contact_present(actual, target.time_s):
            return False
        return super().matches(actual, self.trajectory.tracking_target_at(target.time_s, actual))

    def start(self, actual):
        """An explicit restart still requires the exact recorded start pose."""
        super().start(actual)
        self._last_actual = self._pause_actual = None
        self._passed_checkpoints = set()
        self._checkpoint_wait = None

    def pause(self):
        """Resume checks the first paused pose, not a continuously drifting pose."""
        if self.state in ('ready', 'running') and self._pause_actual is None:
            self._pause_actual = self._last_actual
        super().pause()
        self._checkpoint_wait = None

    def step(self, now, allowed, estop, actual):
        """Do not cross close/open boundaries until exact reference pose is met."""
        self._last_actual = actual
        old_elapsed, old_state = self.elapsed, self.state
        target = super().step(now, allowed, estop, actual)
        if target is None:
            return None
        if old_state == 'paused' and self.state == 'running':
            self._pause_actual = None
        for point in self.trajectory.checkpoints:
            if point in self._passed_checkpoints or not old_elapsed <= point <= self.elapsed:
                continue
            reference = self.trajectory.checkpoint_target(point, actual)
            if (self.trajectory.contact_present(actual, point, before_open=True)
                    and Replay.matches(self, actual, reference)):
                self._passed_checkpoints.add(point)
                self._checkpoint_wait = None
                continue
            if self._checkpoint_wait is None or self._checkpoint_wait[0] != point:
                self._checkpoint_wait = (point, now)
            self.elapsed = max(old_elapsed, point - 1e-9)
            if now - self._checkpoint_wait[1] > self.tracking_timeout_s:
                self.abort(f'close/open checkpoint timeout at {point:.6f}s')
                return None
            # Never emit the first opening/lifting target while this gate fails.
            return self.trajectory.target_at(self.elapsed)
        return target
