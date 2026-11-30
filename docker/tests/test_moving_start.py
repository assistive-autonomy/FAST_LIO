#!/usr/bin/env python3
"""Exercise headless moving-start initialization and output-only startup deskew.

Run inside a sourced FAST_LIO headless image:
  python3 docker/tests/test_moving_start.py

Uses the installed, unchanged top_autoware_front_imu.yaml. Four tiny scans are
necessary: three bootstrap frames followed by one optimized frame. Assertions
cover initialization conventions, per-point motion, and exact record preservation,
not SLAM accuracy on this deliberately artificial scene. No real input data is needed.
"""

import argparse
from collections import Counter
import math
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile
import unittest

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Path as PathMessage
from rclpy.serialization import deserialize_message, serialize_message
import rosbag2_py
from sensor_msgs.msg import Imu, PointCloud2, PointField
from tf2_msgs.msg import TFMessage


NS = 1_000_000_000
START_NS = NS
SCAN_COUNT = 4
POINT_COUNT = 1537  # Includes the final point after the configured stride of 3.
SCAN_PERIOD_NS = 100_000_000
IMU_FRAME = "imu_fsp_r_sensor"
LIDAR_TOPIC = "/sensor/lidar/top/points"
IMU_TOPIC = "/sensor/imu/front/data"
TWIST_TOPIC = "/vehicle/twist"
CONFIG = None
BINARY = None


def stamp(message, ns, frame):
    message.header.stamp.sec = ns // NS
    message.header.stamp.nanosec = ns % NS
    message.header.frame_id = frame
    return message


def static_tf():
    transform = stamp(TransformStamped(), START_NS - 20_000_000, IMU_FRAME)
    transform.child_frame_id = "base_footprint"
    # imu_from_base: a 180-degree yaw and a nonzero lever arm.
    transform.transform.rotation.z = 1.0
    transform.transform.rotation.w = 0.0
    transform.transform.translation.x = 0.3
    transform.transform.translation.y = 0.4
    transform.transform.translation.z = 0.2
    return TFMessage(transforms=[transform])


def cloud(ns):
    message = stamp(PointCloud2(), ns, "lidar_top")
    count = POINT_COUNT
    message.height = 1
    message.width = count
    message.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.UINT8, count=1),
        PointField(name="channel", offset=14, datatype=PointField.UINT16, count=1),
        PointField(name="time_stamp", offset=16, datatype=PointField.UINT32, count=1),
    ]
    message.is_bigendian = False
    message.point_step = 20
    message.row_step = count * 20
    message.is_dense = True
    records = bytearray()
    for index in range(count):
        angle = 2 * math.pi * index / (count - 1)
        radius = 12.0 + 2.0 * math.sin(3.0 * angle)
        records.extend(struct.pack(
            "<fffBBHI", radius * math.cos(angle), radius * math.sin(angle),
            -1.2 + (index % 16) * 0.15, 40, 0, index % 128,
            index * SCAN_PERIOD_NS // (count - 1),
        ))
    message.data = bytes(records)
    return message


def imu(ns, orientation_available):
    message = stamp(Imu(), ns, IMU_FRAME)
    if orientation_available:
        # Known world_from_imu pitch, plus dynamic acceleration and real yaw
        # rate: these must not be reclassified as gravity or gyro bias.
        message.orientation.y = math.sin(0.1 / 2)
        message.orientation.w = math.cos(0.1 / 2)
        message.orientation_covariance[0] = 0.001
        message.linear_acceleration.x = 2.5
        message.linear_acceleration.z = 9.81
        message.angular_velocity.z = -0.35
    else:
        # Explicitly unavailable attitude; stationary samples exercise the
        # existing fallback without making claims about a moving fallback.
        message.orientation.w = 1.0
        message.orientation_covariance[0] = -1.0
        message.linear_acceleration.z = 9.81
    return message


def twist(ns, alternate=False):
    message = stamp(TwistStamped(), ns, "base_footprint")
    message.twist.linear.x = 99.0 if alternate else 7.0
    message.twist.linear.y = 1.0
    message.twist.angular.z = 0.4
    return message


def fixture_records(orientation_available=True, velocity="valid"):
    records = []

    def add(topic, record_ns, message):
        records.append((topic, bytes(serialize_message(message)), record_ns))

    # Real split bags sometimes record the first static transform after the
    # first twist samples, even though the transform is valid for the whole bag.
    static_offset_ms = 210 if velocity.startswith("late_tf_") else -20
    add("/tf_static", START_NS + static_offset_ms * 1_000_000, static_tf())
    for index in range(SCAN_COUNT):
        ns = START_NS + index * SCAN_PERIOD_NS
        add(LIDAR_TOPIC, ns, cloud(ns))
    for index in range(91):
        ns = START_NS + index * 5_000_000
        add(IMU_TOPIC, ns, imu(ns, orientation_available))
    # The second scan, which initializes the IMU, ends at START_NS + 200 ms.
    if velocity in ("valid", "future"):
        ns = START_NS + 195_000_000
        add(TWIST_TOPIC, ns, twist(ns))
        if velocity == "future":
            # Bag record order can deliver a future ROS header before the
            # initializer runs. It must choose the earlier true prior.
            add(TWIST_TOPIC, START_NS + 196_000_000,
                twist(START_NS + 250_000_000, alternate=True))
    elif velocity == "stale":
        ns = START_NS - 10_000_000
        add(TWIST_TOPIC, ns, twist(ns))  # Age 210 ms at initialization.
    elif velocity == "boundary":
        add(TWIST_TOPIC, START_NS, twist(START_NS))  # Exactly 200 ms old.
    elif velocity in ("straight_dense", "straight_sparse", "straight_gap", "stationary",
                       "late_tf_dense", "late_tf_control"):
        offsets = {
            "straight_dense": (0, 50, 100, 150, 195, 250, 300, 350, 400),
            "straight_sparse": (195,),
            "straight_gap": (0, 299),
            "stationary": (0, 50, 100, 150, 195, 250, 300, 350, 400),
            "late_tf_dense": (185, 195, 235, 270, 295, 350),
            "late_tf_control": (235, 270, 295, 350),
        }[velocity]
        for offset_ms in offsets:
            ns = START_NS + offset_ms * 1_000_000
            message = stamp(TwistStamped(), ns, "base_footprint")
            message.twist.linear.x = 0.0 if velocity == "stationary" else 7.0
            add(TWIST_TOPIC, ns, message)
    elif velocity != "missing":
        raise ValueError(velocity)
    return sorted(records, key=lambda item: item[2])


def write_bag(path, records):
    types = {
        LIDAR_TOPIC: "sensor_msgs/msg/PointCloud2",
        IMU_TOPIC: "sensor_msgs/msg/Imu",
        TWIST_TOPIC: "geometry_msgs/msg/TwistStamped",
        "/tf_static": "tf2_msgs/msg/TFMessage",
    }
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    for topic in dict.fromkeys(record[0] for record in records):
        writer.create_topic(rosbag2_py.TopicMetadata(
            name=topic, type=types[topic], serialization_format="cdr"))
    for topic, data, ns in records:
        writer.write(topic, data, ns)
    if hasattr(writer, "close"):
        writer.close()
    del writer


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    result = []
    while reader.has_next():
        topic, data, ns = reader.read_next()
        result.append((topic, bytes(data), ns))
    if hasattr(reader, "close"):
        reader.close()
    del reader
    return result


def initialization_fields(stdout):
    line = next(line for line in stdout.splitlines()
                if "Headless IMU initialization:" in line)
    return dict(item.strip().split("=", 1) for item in
                line.split("Headless IMU initialization:", 1)[1].split(","))


def stamp_ns(header):
    return NS * header.stamp.sec + header.stamp.nanosec


def xyz(vector):
    return vector.x, vector.y, vector.z


def xyzw(quaternion):
    return quaternion.x, quaternion.y, quaternion.z, quaternion.w


def rotate(q, v):
    """Apply a unit xyzw quaternion to one vector."""
    x, y, z, w = q
    a, b, c = v
    t = 2 * (y * c - z * b), 2 * (z * a - x * c), 2 * (x * b - y * a)
    i, j, k = t
    return a + w * i + y * k - z * j, b + w * j + z * i - x * k, c + w * k + x * j - y * i


def point_xyz_and_intensity(cloud):
    fields = {field.name: field for field in cloud.fields}
    for name in ("x", "y", "z", "intensity"):
        assert fields[name].datatype == PointField.FLOAT32
    assert cloud.height == 1 and not cloud.is_bigendian
    data = bytes(cloud.data)
    return [tuple(struct.unpack_from("<f", data, i * cloud.point_step + fields[name].offset)[0]
                  for name in ("x", "y", "z", "intensity")) for i in range(cloud.width)]


class MovingStartInitializerTest(unittest.TestCase):
    def run_case(self, *, orientation_available=True, velocity="valid", expected_deskewed=0):
        with tempfile.TemporaryDirectory(prefix="fastlio-moving-start-") as directory:
            root = Path(directory)
            input_bag, output_bag = root / "input", root / "result"
            write_bag(input_bag, fixture_records(orientation_available, velocity))
            original = read_bag(input_bag)
            completed = subprocess.run(
                [str(BINARY), "--input", str(input_bag), "--output", str(output_bag),
                 "--config", str(CONFIG)],
                capture_output=True, text=True, timeout=45,
            )
            self.assertEqual(completed.returncode, 0, completed.stdout + completed.stderr)
            result = read_bag(output_bag)
            # Original topics, serialized payloads, timestamps and ordering
            # must remain exact; additions are restricted to generated topics.
            remaining = iter(original)
            expected = next(remaining, None)
            generated_topics = {"/tf", "/tf_static", "/path", "/cloud_registered"}
            for record in result:
                if record == expected:
                    expected = next(remaining, None)
                else:
                    self.assertIn(record[0], generated_topics)
            self.assertIsNone(expected, "an original record changed or disappeared")
            result_counts = Counter(result)
            for record, count in Counter(original).items():
                self.assertEqual(result_counts[record], count)
            self.assertEqual(sum(topic == LIDAR_TOPIC for topic, _, _ in original), SCAN_COUNT)
            self.assertEqual(sum(topic == "/cloud_registered" for topic, _, _ in result), SCAN_COUNT)
            poses = [transform for topic, data, _ in result if topic == "/tf"
                     for transform in deserialize_message(data, TFMessage).transforms
                     if transform.header.frame_id == "map" and transform.child_frame_id == "body"]
            self.assertEqual(len(poses), SCAN_COUNT)
            clouds = [deserialize_message(data, PointCloud2) for topic, data, _ in result
                      if topic == "/cloud_registered"]
            paths = [deserialize_message(data, PathMessage) for topic, data, _ in result
                     if topic == "/path"]
            self.assertEqual(len(paths), 1)
            self.assertEqual(len(paths[0].poses), SCAN_COUNT)
            for index, (pose, registered, path_pose) in enumerate(zip(poses, clouds, paths[0].poses)):
                self.assertAlmostEqual(stamp_ns(pose.header), START_NS + (index + 1) * SCAN_PERIOD_NS,
                                       delta=1)
                self.assertEqual(registered.header, pose.header)
                self.assertEqual(path_pose.header, pose.header)
                self.assertEqual(xyz(path_pose.pose.position), xyz(pose.transform.translation))
                self.assertEqual(path_pose.pose.orientation, pose.transform.rotation)
            for label in ("lidar records fed", "all result frames", "registered scans"):
                self.assertRegex(completed.stdout, rf"{re.escape(label)}:\s*{SCAN_COUNT}\b")
            self.assertRegex(completed.stdout, r"bootstrap estimates:\s*3\b")
            self.assertRegex(completed.stdout, r"optimized solutions:\s*1\b")
            self.assertRegex(completed.stdout,
                             rf"startup scans deskewed using vehicle twist:\s*{expected_deskewed}\b")
            self.assertRegex(completed.stdout, rf"verified input records:\s*{len(original)}\b")
            fields = initialization_fields(completed.stdout)
            print(f"{velocity}, orientation_available={orientation_available}: {fields}")
            return fields, completed, poses, clouds

    def assert_vector(self, value, expected):
        actual = [float(item) for item in value.split()]
        self.assertEqual(len(actual), 3)
        for component, wanted in zip(actual, expected):
            self.assertAlmostEqual(component, wanted, delta=1e-4)

    def assert_moving_seed(self, fields):
        self.assertEqual(fields["gravity_method"], "provided_orientation")
        self.assertEqual(fields["gyro_bias_method"], "zero_prior")
        self.assertEqual(float(fields["acceleration_scale"]), 1.0)
        self.assert_vector(fields["gyro_bias"], (0, 0, 0))
        self.assert_vector(fields["gravity"],
                           (9.809 * math.sin(0.1), 0, -9.809 * math.cos(0.1)))
        self.assertEqual(fields["velocity_method"], "vehicle_twist_prior")
        # Rz(pi)*[7,1,0] - [0,0,.4] cross [.3,.4,.2].
        self.assert_vector(fields["initial_velocity"], (-6.84, -1.12, 0))

    def test_moving_orientation_and_lever_arm_velocity(self):
        fields, *_ = self.run_case()
        self.assert_moving_seed(fields)

    def test_future_velocity_does_not_displace_valid_prior(self):
        fields, *_ = self.run_case(velocity="future")
        self.assert_moving_seed(fields)

    def test_velocity_exactly_200_ms_old_is_accepted(self):
        fields, *_ = self.run_case(velocity="boundary")
        self.assert_moving_seed(fields)

    def test_stale_velocity_falls_back_to_zero(self):
        fields, completed, *_ = self.run_case(velocity="stale")
        self.assertEqual(fields["gravity_method"], "provided_orientation")
        self.assertEqual(fields["velocity_method"], "zero_prior")
        self.assert_vector(fields["initial_velocity"], (0, 0, 0))
        self.assertEqual(completed.stderr.count("no valid /vehicle/twist prior"), 1)

    def test_unavailable_orientation_retains_stationary_fallback(self):
        fields, completed, *_ = self.run_case(orientation_available=False, velocity="missing")
        self.assertEqual(fields["gravity_method"], "stationary_acceleration")
        self.assertEqual(fields["gyro_bias_method"], "stationary_mean")
        self.assertAlmostEqual(float(fields["acceleration_scale"]), 1.0, delta=1e-5)
        self.assert_vector(fields["gravity"], (0, 0, -9.809))
        self.assert_vector(fields["gyro_bias"], (0, 0, 0))
        self.assertEqual(fields["velocity_method"], "zero_prior")
        self.assertIn("moving split-bag start is ambiguous", completed.stderr)

    def test_dense_twist_corrects_early_points_and_poses_only(self):
        # The sparse control gives the EKF the same initialization prior, but
        # lacks enough temporal coverage for output-only reconstruction.
        anchor_index = 2  # Third scan initializes the map with an already deskewed cloud.
        old_fields, control, old_poses, old_clouds = self.run_case(velocity="straight_sparse")
        new_fields, _, new_poses, new_clouds = self.run_case(
            velocity="straight_dense", expected_deskewed=anchor_index)
        self.assertIn("missing trustworthy vehicle twist coverage", control.stderr)
        self.assertEqual(new_fields, old_fields)
        self.assert_vector(new_fields["initial_velocity"], (-7, 0, 0))

        # Neither the anchor nor optimized outputs may change; compare actual
        # data fields, not unrelated PCL serialization padding bytes.
        self.assertEqual(new_poses[anchor_index:], old_poses[anchor_index:])
        for old, new in zip(old_clouds[anchor_index:], new_clouds[anchor_index:]):
            self.assertEqual(point_xyz_and_intensity(new), point_xyz_and_intensity(old))

        anchor = new_poses[anchor_index]
        anchor_xyz = xyz(anchor.transform.translation)
        anchor_q = xyzw(anchor.transform.rotation)
        world_velocity = rotate(anchor_q, (-7, 0, 0))
        anchor_ns = stamp_ns(anchor.header)
        first_old, second_old = [xyz(p.transform.translation) for p in old_poses[:2]]
        first_new, second_new = [xyz(p.transform.translation) for p in new_poses[:2]]
        self.assertLess(math.dist(first_old, second_old), 1e-9)
        self.assertAlmostEqual(math.dist(first_new, second_new), 0.7, delta=1e-6)

        def position_at(ns):
            dt = (ns - anchor_ns) / NS
            return tuple(p + dt * v for p, v in zip(anchor_xyz, world_velocity))

        for index in range(anchor_index):
            old_pose, new_pose = old_poses[index], new_poses[index]
            new_xyz = xyz(new_pose.transform.translation)
            self.assertLess(math.dist(new_xyz, position_at(stamp_ns(new_pose.header))), 1e-6)
            self.assertLess(math.dist(xyzw(new_pose.transform.rotation), anchor_q), 1e-9)

            before = point_xyz_and_intensity(old_clouds[index])
            after = point_xyz_and_intensity(new_clouds[index])
            raw_indices = range(0, POINT_COUNT, 3)
            self.assertEqual(len(before), len(raw_indices))
            self.assertEqual(len(after), len(raw_indices))
            old_xyz = xyz(old_pose.transform.translation)
            x, y, z, w = xyzw(old_pose.transform.rotation)
            for raw_index, old, new in zip(raw_indices, before, after):
                dt = raw_index * SCAN_PERIOD_NS // (POINT_COUNT - 1)
                acquisition_ns = START_NS + index * SCAN_PERIOD_NS + dt
                point_body = rotate((-x, -y, -z, w), tuple(p - t for p, t in zip(old, old_xyz)))
                point_world = rotate(anchor_q, point_body)
                expected = tuple(p + t for p, t in zip(point_world, position_at(acquisition_ns)))
                self.assertLess(math.dist(new[:3], expected), 5e-6)
                self.assertEqual(new[3], old[3])

    def test_twist_gap_cannot_move_bootstrap_poses(self):
        _, completed, poses, _ = self.run_case(velocity="straight_gap")
        self.assertIn("missing trustworthy vehicle twist coverage", completed.stderr)
        self.assertEqual(xyz(poses[0].transform.translation), (0., 0., 0.))

    def test_stationary_twist_keeps_bootstrap_poses(self):
        _, completed, poses, _ = self.run_case(velocity="stationary", orientation_available=False)
        self.assertIn("stationary vehicle; leaving bootstrap scans unchanged", completed.stdout)
        self.assertEqual(xyz(poses[0].transform.translation), (0., 0., 0.))

    def test_late_static_transform_resolves_early_twists_only_for_export(self):
        # At IMU initialization (+200 ms), neither case has a resolved prior.
        # Only the dense case has buffered samples inside the export coverage
        # bound; all later, immediately resolved samples are identical.
        old_fields, control, old_poses, old_clouds = self.run_case(velocity="late_tf_control")
        new_fields, _, new_poses, new_clouds = self.run_case(
            velocity="late_tf_dense", expected_deskewed=2)
        self.assertIn("missing trustworthy vehicle twist coverage", control.stderr)
        self.assertEqual(new_fields, old_fields)
        self.assertEqual(new_fields["velocity_method"], "zero_prior")
        self.assert_vector(new_fields["initial_velocity"], (0, 0, 0))
        first_old, second_old = [xyz(p.transform.translation) for p in old_poses[:2]]
        first_new, second_new = [xyz(p.transform.translation) for p in new_poses[:2]]
        self.assertLess(math.dist(first_old, second_old), 1e-9)
        self.assertAlmostEqual(math.dist(first_new, second_new), 0.7, delta=1e-6)
        self.assertEqual(new_poses[2:], old_poses[2:])
        for old, new in zip(old_clouds[2:], new_clouds[2:]):
            self.assertEqual(point_xyz_and_intensity(new), point_xyz_and_intensity(old))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path)
    parser.add_argument("--config", type=Path)
    options, remaining = parser.parse_known_args()
    BINARY = options.binary or Path(get_package_prefix("fast_lio")) / "lib/fast_lio/fastlio_headless"
    CONFIG = options.config or Path(get_package_share_directory("fast_lio")) / "config/top_autoware_front_imu.yaml"
    unittest.main(argv=[sys.argv[0], *remaining], verbosity=2)
