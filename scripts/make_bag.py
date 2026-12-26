import csv
import re
import sys
from pathlib import Path

import cv2
import numpy as np
from rosbags.rosbag2 import Writer
from rosbags.serde import serialize_cdr
from rosbags.typesys import Stores, get_typestore

src, out = Path(sys.argv[1]).expanduser(), Path(sys.argv[2]).expanduser()
mav = next(p.parent for p in src.rglob('imu0') if '__MACOSX' not in p.parts)
store = get_typestore(Stores.ROS2_FOXY)
T = store.types
Header, Time = T['std_msgs/msg/Header'], T['builtin_interfaces/msg/Time']
Image, Imu = T['sensor_msgs/msg/Image'], T['sensor_msgs/msg/Imu']
Vec, Quat = T['geometry_msgs/msg/Vector3'], T['geometry_msgs/msg/Quaternion']


def rows(sensor):
    with open(mav / sensor / 'data.csv') as f:
        return [r for r in csv.reader(f) if r and not r[0].startswith('#')]


def header(ns, frame):
    return Header(stamp=Time(sec=ns // 10**9, nanosec=ns % 10**9), frame_id=frame)


events = []
for sensor in ('imu0', 'cam0', 'cam1'):
    events += [(int(r[0]), sensor, r) for r in rows(sensor)]
events.sort(key=lambda e: (e[0], e[1]))
zero = np.zeros(9)

with Writer(out) as bag:
    topics = {'imu0': ('/imu0', Imu),
              'cam0': ('/cam0/image_raw', Image),
              'cam1': ('/cam1/image_raw', Image)}
    conns = {k: bag.add_connection(name, kind.__msgtype__, typestore=store)
             for k, (name, kind) in topics.items()}
    for ns, sensor, r in events:
        if sensor == 'imu0':
            w = [float(v) for v in r[1:4]]
            a = [float(v) for v in r[4:7]]
            msg = Imu(header=header(ns, 'imu0'),
                      orientation=Quat(x=0.0, y=0.0, z=0.0, w=1.0),
                      orientation_covariance=zero,
                      angular_velocity=Vec(x=w[0], y=w[1], z=w[2]),
                      angular_velocity_covariance=zero,
                      linear_acceleration=Vec(x=a[0], y=a[1], z=a[2]),
                      linear_acceleration_covariance=zero)
        else:
            img = cv2.imread(str(mav / sensor / 'data' / r[1].strip()), cv2.IMREAD_GRAYSCALE)
            if img is None:
                sys.exit('Cannot read image ' + r[1])
            msg = Image(header=header(ns, sensor), height=img.shape[0],
                        width=img.shape[1], encoding='mono8', is_bigendian=0,
                        step=img.shape[1], data=img.reshape(-1))
        bag.write(conns[sensor], ns, serialize_cdr(msg, msg.__msgtype__))

meta = out / 'metadata.yaml'
meta.write_text(re.sub(r'(?m)^  version: \d+', '  version: 4', meta.read_text()))
print('Wrote', len(events), 'messages to', out)
