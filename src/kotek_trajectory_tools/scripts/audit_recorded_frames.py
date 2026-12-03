"""Read recorded sensor TF without ROS initialization or command publishers."""

import argparse
import csv
import json
import math
from pathlib import Path
import re


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mcap')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.mcap, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    frames = {}
    invalid = backwards = 0
    output = Path(args.output)
    with output.with_suffix('.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['stamp_ns', 'receipt_ns', 'parent', 'child',
                         'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
        while reader.has_next():
            topic, data, receipt = reader.read_next()
            if topic not in ('/tf', '/tf_static'):
                continue
            for transform in deserialize_message(data, TFMessage).transforms:
                if not re.search(r'(^|/)sensor_cam_\d+$', transform.child_frame_id):
                    continue
                p, q = transform.transform.translation, transform.transform.rotation
                values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
                if not all(math.isfinite(x) for x in values):
                    invalid += 1
                    continue
                stamp = (transform.header.stamp.sec * 1000000000
                         + transform.header.stamp.nanosec)
                key = transform.header.frame_id + ' -> ' + transform.child_frame_id
                if key not in frames:
                    frames[key] = {'count': 0, 'first_stamp_ns': stamp,
                                   'first_position': values[:3], 'max_z': p.z,
                                   'min_z': p.z, 'last_stamp_ns': stamp}
                frame = frames[key]
                if stamp < frame['last_stamp_ns']:
                    backwards += 1
                frame['last_stamp_ns'] = stamp
                frame['last_position'] = values[:3]
                frame['count'] += 1
                frame['max_z'] = max(frame['max_z'], p.z)
                frame['min_z'] = min(frame['min_z'], p.z)
                writer.writerow([stamp, receipt, transform.header.frame_id,
                                 transform.child_frame_id] + values)
    for frame in frames.values():
        frame['max_rise_in_parent_frame_m'] = frame['max_z'] - frame['first_position'][2]
    result = {'sensor_frames': frames, 'nonfinite_transforms': invalid,
              'backward_timestamps': backwards,
              'note': 'positions are in each named parent frame; do not assume world coordinates'}
    output.write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))
    return 0 if frames and not invalid and not backwards else 2


if __name__ == '__main__':
    raise SystemExit(main())
