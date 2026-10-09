#!/usr/bin/env python3
"""Position setpoint example for this embedded-PX4-core simulator (NED)."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus

class Demo(Node):
    def __init__(self):
        super().__init__('offboard_demo')
        self.set_parameters([Parameter('use_sim_time', value=True)])
        self.north = self.declare_parameter('north', 0.0).value
        self.east = self.declare_parameter('east', 0.0).value
        self.altitude = self.declare_parameter('altitude', 1.5).value
        self.yaw = self.declare_parameter('yaw', math.pi / 2).value
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.heartbeat = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.setpoint = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.command = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', qos)
        self.subscription = self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status', self.status_cb, qos)
        self.state = None
        self.started = time.monotonic()
        self.last_command = 0.0
        # Keep proof-of-life flowing even when the viewer is paused.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.tick, clock=self.wall_clock)
        self.get_logger().info('Streaming NED targets; will request OFFBOARD then arm after >1 s.')

    def status_cb(self, msg):
        self.state = msg

    def send_command(self, command, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.get_clock().now().nanoseconds // 1000
        msg.command = command
        msg.param1, msg.param2 = float(p1), float(p2)
        msg.target_system = msg.target_component = 1
        msg.source_system = msg.source_component = 1
        msg.from_external = True
        self.command.publish(msg)

    def tick(self):
        stamp = self.get_clock().now().nanoseconds // 1000
        heartbeat = OffboardControlMode()
        heartbeat.timestamp, heartbeat.position = stamp, True
        self.heartbeat.publish(heartbeat)
        target = TrajectorySetpoint()
        target.timestamp = stamp
        target.position = [float(self.north), float(self.east), -float(self.altitude)]
        target.velocity = [float('nan')] * 3
        target.acceleration = [float('nan')] * 3
        target.yaw, target.yawspeed = float(self.yaw), 0.0
        self.setpoint.publish(target)
        now = time.monotonic()
        if now - self.started < 1.2 or self.state is None or now - self.last_command < 0.5:
            return
        self.last_command = now
        if self.state.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        elif self.state.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

def main():
    rclpy.init()
    node = Demo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Stopping the stream triggers the simulator's HOLD fallback.
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
