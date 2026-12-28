"""OpenCamera Sensors recording -> ROS 2 bag. Usage: phone_bag.py FOLDER OUTBAG"""
import glob, os, re, sys
from pathlib import Path
import cv2
import numpy as np
from rosbags.rosbag2 import Writer
from rosbags.serde import serialize_cdr
from rosbags.typesys import Stores, get_typestore

src, out = Path(sys.argv[1]).expanduser(), Path(sys.argv[2]).expanduser()

def one(pattern, what):
    hits = [p for p in glob.glob(str(src / '**' / pattern), recursive=True) if '__MACOSX' not in p]
    if not hits:
        sys.exit('MISSING: ' + what)
    return hits

gyro_file = max(one('*gyro.csv', 'gyro.csv (was IMU recording on?)'), key=os.path.getsize)
stem = os.path.basename(gyro_file)[:-len('gyro.csv')]
video = one(stem + '.mp4', 'video ' + stem + '.mp4')[0]
folder = os.path.dirname(gyro_file)
gyro = np.loadtxt(gyro_file, delimiter=',')
acc = np.loadtxt(os.path.join(folder, stem + 'accel.csv'), delimiter=',')
stamps = np.loadtxt(os.path.join(folder, stem + '_imu_timestamps.csv')).astype(np.int64)
print('video', video, '| frames', len(stamps), '| seconds', (stamps[-1] - stamps[0]) / 1e9)

store = get_typestore(Stores.ROS2_FOXY)
T = store.types
Header, Time = T['std_msgs/msg/Header'], T['builtin_interfaces/msg/Time']
Image, Imu = T['sensor_msgs/msg/Image'], T['sensor_msgs/msg/Imu']
Vec, Quat = T['geometry_msgs/msg/Vector3'], T['geometry_msgs/msg/Quaternion']
head = lambda ns, f: Header(stamp=Time(sec=ns // 10**9, nanosec=ns % 10**9), frame_id=f)
zero = np.zeros(9)

cap = cv2.VideoCapture(video)
if hasattr(cv2, 'CAP_PROP_ORIENTATION_AUTO'):
    cap.set(cv2.CAP_PROP_ORIENTATION_AUTO, 0)  # keep the sensor orientation

with Writer(out) as bag:
    ci = bag.add_connection('/cam0/image_raw', Image.__msgtype__, typestore=store)
    cm = bag.add_connection('/imu0', Imu.__msgtype__, typestore=store)
    for row in gyro:
        ns = int(row[3])
        a = [float(np.interp(ns, acc[:, 3], acc[:, k])) for k in range(3)]
        msg = Imu(header=head(ns, 'imu0'), orientation=Quat(x=0.0, y=0.0, z=0.0, w=1.0),
                  orientation_covariance=zero,
                  angular_velocity=Vec(x=float(row[0]), y=float(row[1]), z=float(row[2])),
                  angular_velocity_covariance=zero,
                  linear_acceleration=Vec(x=a[0], y=a[1], z=a[2]),
                  linear_acceleration_covariance=zero)
        bag.write(cm, ns, serialize_cdr(msg, msg.__msgtype__))
    n = 0
    for ns in stamps:
        ok, frame = cap.read()
        if not ok:
            break
        if frame.shape[0] > frame.shape[1]:
            sys.exit('Frames came out upright; tell the assistant.')
        g = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (1280, 720), interpolation=cv2.INTER_AREA)
        msg = Image(header=head(int(ns), 'cam0'), height=720, width=1280, encoding='mono8',
                    is_bigendian=0, step=1280, data=g.reshape(-1))
        bag.write(ci, int(ns), serialize_cdr(msg, msg.__msgtype__))
        n += 1

meta = out / 'metadata.yaml'
meta.write_text(re.sub(r'(?m)^  version: \d+', '  version: 4', meta.read_text()))
print('Wrote', n, 'images and', len(gyro), 'IMU readings')
