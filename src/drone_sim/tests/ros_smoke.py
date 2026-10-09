#!/usr/bin/env python3
"""Run with an active simulator; checks real ROS2 transport and basic outputs."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, CameraInfo, Imu, Joy
from tf2_msgs.msg import TFMessage
from px4_msgs.msg import SensorCombined, VehicleStatus, VehicleCommand, VehicleCommandAck
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint

rclpy.init()
n = Node('drone_sim_smoke')
qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
received = {}
subscriptions = []
for topic, cls in [('/fmu/out/sensor_combined', SensorCombined), ('/imu/data', Imu),
                   ('/camera/rgb/image_raw', Image), ('/camera/gray/image_raw', Image),
                   ('/camera/depth/image_raw', Image), ('/camera/camera_info', CameraInfo),
                   ('/fmu/out/vehicle_status', VehicleStatus), ('/fmu/out/vehicle_command_ack', VehicleCommandAck)]:
    subscriptions.append(n.create_subscription(cls, topic, lambda m, t=topic: received.__setitem__(t, m), qos))
from rclpy.qos import DurabilityPolicy
static_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
subscriptions.append(n.create_subscription(TFMessage, '/tf_static', lambda m: received.__setitem__('/tf_static', m), static_qos))
cmd = n.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos)
hb = n.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
sp = n.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)

def wait(seconds, stream=False):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if stream:
            h = OffboardControlMode(); h.position = True; hb.publish(h)
            s = TrajectorySetpoint(); s.position = [0.0, 0.0, -1.5]
            s.velocity = [math.nan] * 3; s.acceleration = [math.nan] * 3
            s.yaw = math.pi/2; sp.publish(s)
        rclpy.spin_once(n, timeout_sec=0.03)

def command(code, p1, p2=0.0):
    c = VehicleCommand(); c.command = code; c.param1, c.param2 = float(p1), float(p2)
    c.target_system = c.target_component = c.source_system = c.source_component = 1
    c.from_external = True; cmd.publish(c)

try:
    wait(3)
    for key in ['/fmu/out/sensor_combined', '/imu/data', '/camera/rgb/image_raw',
                '/camera/gray/image_raw', '/camera/depth/image_raw', '/camera/camera_info', '/tf_static']:
        assert key in received, 'missing ' + key
    assert received['/camera/rgb/image_raw'].encoding == 'rgb8'
    assert received['/camera/gray/image_raw'].encoding == 'mono8'
    assert received['/camera/depth/image_raw'].encoding == '32FC1'
    s = received['/fmu/out/sensor_combined']; assert s.gyro_integral_dt > 0
    assert abs(s.accelerometer_m_s2[2] + 9.81) < 1.0  # FRD, resting on floor
    frames = {t.child_frame_id for t in received['/tf_static'].transforms}
    assert {'imu_link', 'camera_optical_frame'} <= frames
    wait(1.3, True)
    command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
    wait(0.5, True)
    assert received['/fmu/out/vehicle_status'].nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
    command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)
    wait(3, True)
    assert received['/fmu/out/vehicle_status'].arming_state == VehicleStatus.ARMING_STATE_ARMED
    assert received['/fmu/out/vehicle_command_ack'].result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED
    wait(1)
    assert received['/fmu/out/vehicle_status'].nav_state == VehicleStatus.NAVIGATION_STATE_POSCTL
    command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0)
    wait(0.5)
    assert received['/fmu/out/vehicle_status'].arming_state == VehicleStatus.ARMING_STATE_STANDBY
    print('ROS2 smoke PASS: images, SensorCombined, TF, commands, offboard/arming/timeout')
finally:
    n.destroy_node(); rclpy.shutdown()
