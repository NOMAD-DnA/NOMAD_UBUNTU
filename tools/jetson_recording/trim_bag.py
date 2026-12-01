"""2026-11-14 녹화 bag 앞뒤 자르기 (원본은 읽기만).
usage: python3 trim_bag.py IN_BAG OUT_BAG START_S END_S [REF_NS]
- START_S/END_S: REF_NS(기본: 첫 OAK IMU header stamp) 기준 초. 녹화 시각(bag timestamp)으로 자른다.
- 한 번만 나오는 latched 토픽(/tf_static, /oak/calibration/factory, /oak/device_depth/camera_info)은
  구간 앞에 있던 마지막 메시지를 잘린 시작 시각에 다시 넣어 보존한다.
- 토픽 메타데이터(QoS 포함)는 원본 그대로, 저장은 sqlite3 한 파일."""
import sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

LATCHED = {"/tf_static", "/oak/calibration/factory", "/oak/device_depth/camera_info"}
src, dst, s0, s1 = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])


def reader(topics=None):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=src, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    if topics:
        r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return r


if len(sys.argv) > 5:
    ref = int(sys.argv[5])
else:
    r = reader(["/oak/imu/data"])
    _, d, _ = r.read_next()
    m = deserialize_message(d, Imu)
    ref = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
start, end = ref + int(s0 * 1e9), ref + int(s1 * 1e9)

r = reader()
metas = r.get_all_topics_and_types()
w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri=dst, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
for meta in metas:
    w.create_topic(meta)
latched, n_in, n_out = {}, 0, 0
counts = {}
first = True
while r.has_next():
    topic, data, t = r.read_next()
    n_in += 1
    if t < start:
        if topic in LATCHED:
            latched[topic] = data
        continue
    if t > end:
        if topic in LATCHED and topic not in counts:
            pass
        continue
    if first:  # put latched messages at the cut start
        for lt, ld in latched.items():
            w.write(lt, ld, start)
            counts[lt] = counts.get(lt, 0) + 1
            n_out += 1
        first = False
    w.write(topic, data, t)
    counts[topic] = counts.get(topic, 0) + 1
    n_out += 1
del w
print(f"ref_ns={ref} start_ns={start} end_ns={end} 읽음={n_in} 씀={n_out} latched_재삽입={sorted(latched)}")
for k in sorted(counts):
    print(f"  {k} {counts[k]}")
