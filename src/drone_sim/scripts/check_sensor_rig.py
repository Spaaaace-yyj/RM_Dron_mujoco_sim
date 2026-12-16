#!/usr/bin/env python3
"""Read-only ROS2 sensor/TF check; does not arm or command the simulator."""
import argparse
import math
import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, Imu
from tf2_msgs.msg import TFMessage


def stamp(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    assert abs(x*x+y*y+z*z+w*w-1) < 1e-5, 'non-unit TF quaternion'
    return ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
            (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
            (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=15)
    parser.add_argument('--tof-rows', type=int, default=8)
    parser.add_argument('--tof-cols', type=int, default=8)
    parser.add_argument('--layout', choices=['front', 'down'], help='Check a bundled stereo orientation preset')
    args = parser.parse_args()
    rclpy.init()
    node = Node('sensor_rig_check')
    qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
    tf_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL)
    topics = ['/sensors/stereo/left', '/sensors/stereo/right', '/sensors/mono']
    frames = ['stereo_left_optical_frame', 'stereo_right_optical_frame', 'mono_optical_frame']
    seen, transforms, subscriptions = {}, {}, []
    images = [set(), set(), set()]
    tof_samples = {}

    def receive(key, message):
        seen[key] = message
        if key.startswith('image'):
            index = int(key[-1])
            images[index].add(stamp(message))
            if len(images[index]) > 256:
                images[index].remove(min(images[index]))
        if key.startswith('tof_'):
            records = tof_samples.setdefault(stamp(message), {})
            records[key] = message
            if len(tof_samples) > 128:
                del tof_samples[min(tof_samples)]

    def subscribe(cls, topic, key):
        subscriptions.append(node.create_subscription(cls, topic, lambda m: receive(key, m), qos))

    def tf_receive(message):
        for tf in message.transforms:
            transforms[tf.child_frame_id] = tf

    for i, prefix in enumerate(topics):
        subscribe(Image, prefix + '/image_raw', 'image' + str(i))
        subscribe(CameraInfo, prefix + '/camera_info', 'info' + str(i))
    for suffix, cls in [('range', Image), ('valid', Image), ('camera_info', CameraInfo), ('points', PointCloud2)]:
        subscribe(cls, '/sensors/tof/' + suffix, 'tof_' + suffix)
    subscribe(Imu, '/imu/data', 'imu')
    subscriptions.append(node.create_subscription(TFMessage, '/tf_static', tf_receive, tf_qos))
    required = {f'{kind}{i}' for kind in ['image', 'info'] for i in range(3)}
    required |= {'tof_range', 'tof_valid', 'tof_camera_info', 'tof_points', 'imu'}
    required_frames = set(frames + ['imu_link', 'tof_optical_frame'])
    try:
        deadline = time.monotonic() + args.timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            complete_tof = [v for v in tof_samples.values() if {'tof_range', 'tof_valid', 'tof_camera_info', 'tof_points'} <= v.keys()]
            if required <= seen.keys() and required_frames <= transforms.keys() and len(images[0] & images[1]) >= 3 and len(complete_tof) >= 2:
                break
        assert required <= seen.keys(), 'missing topics: ' + str(required - seen.keys())
        assert required_frames <= transforms.keys(), 'missing TF: ' + str(required_frames - transforms.keys())
        assert len(images[0] & images[1]) >= 3, 'not enough synchronized stereo timestamps'
        for i, frame in enumerate(frames):
            image, info = seen['image' + str(i)], seen['info' + str(i)]
            assert image.header.frame_id == info.header.frame_id == frame
            assert image.encoding == 'mono8' and image.step == image.width
            assert len(image.data) == image.step * image.height
            assert (image.width, image.height) == (info.width, info.height)
            assert info.k[0] > 0 and info.k[4] > 0
            assert transforms[frame].header.frame_id == 'base_link'
        left = transforms[frames[0]].transform
        right = transforms[frames[1]].transform
        R = rotation(left.rotation)
        delta = [getattr(right.translation, a) - getattr(left.translation, a) for a in ['x', 'y', 'z']]
        baseline = [sum(R[j][i]*delta[j] for j in range(3)) for i in range(3)]
        assert baseline[0] > 0 and abs(baseline[1]) < 1e-6 and abs(baseline[2]) < 1e-6
        assert abs(seen['info1'].p[3] + seen['info1'].k[0]*baseline[0]) < 1e-4, 'right projection/TF baseline mismatch'
        if args.layout:
            forward = (1, 0, 0)
            downward = (0, 0, -1)
            expected = [forward, forward, downward] if args.layout == 'front' else [downward, downward, forward]
            for frame, direction in zip(frames, expected):
                matrix = rotation(transforms[frame].transform.rotation)
                assert all(abs(matrix[j][2] - direction[j]) < 1e-6 for j in range(3)), 'layout/TF orientation mismatch: ' + frame
        assert seen['imu'].header.frame_id == 'imu_link'
        assert complete_tof, 'no ToF messages with matching timestamps'
        records = complete_tof[-1]
        rg, valid, info, cloud = [records['tof_' + s] for s in ['range', 'valid', 'camera_info', 'points']]
        for message in [rg, valid, info, cloud]:
            assert message.header.frame_id == 'tof_optical_frame'
            assert (message.width, message.height) == (args.tof_cols, args.tof_rows)
        assert rg.encoding == '32FC1' and rg.step == 4*rg.width and len(rg.data) == rg.step*rg.height
        assert valid.encoding == 'mono8' and valid.step == valid.width and len(valid.data) == valid.width*valid.height
        assert cloud.point_step == 16 and cloud.row_step == 16*cloud.width and len(cloud.data) == cloud.row_step*cloud.height
        assert [field.name for field in cloud.fields] == ['x', 'y', 'z', 'range']
        endian = '>' if rg.is_bigendian else '<'
        cloud_endian = '>' if cloud.is_bigendian else '<'
        count = 0
        for q in range(rg.width*rg.height):
            distance = struct.unpack_from(endian + 'f', rg.data, 4*q)[0]
            x, y, z, ray_range = struct.unpack_from(cloud_endian + 'ffff', cloud.data, 16*q)
            if valid.data[q]:
                assert valid.data[q] == 255 and math.isfinite(distance) and distance > 0
                assert abs(math.sqrt(x*x+y*y+z*z)-distance) < 2e-5
                assert abs(ray_range-distance) < 1e-6 and z > 0
                row, col = divmod(q, rg.width)
                assert abs(x/z - (col-info.k[2])/info.k[0]) < 2e-5
                assert abs(y/z - (row-info.k[5])/info.k[4]) < 2e-5
                count += 1
            else:
                assert all(math.isnan(v) for v in [distance, x, y, z, ray_range])
        print(f'PASS: three cameras, synchronized stereo, baseline={baseline[0]:.4f} m, static TF, IMU, '
              f'{rg.width}x{rg.height} ToF and organized cloud ({count} valid zones).')
        print('No valid ToF return is permitted at rest below the minimum range; this is reported, not treated as a transport failure.')
        return 0
    except AssertionError as exc:
        print(f'FAIL: {exc}')
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
