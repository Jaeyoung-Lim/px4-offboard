#!/usr/bin/env python
############################################################################
#
#   Copyright (C) 2022 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################

__author__ = "Jaeyoung Lim"
__contact__ = "jalim@ethz.ch"

import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from px4_msgs.msg import OffboardControlMode
from px4_msgs.msg import TrajectorySetpoint
from px4_msgs.msg import VehicleStatus
from px4_msgs.msg import VehicleLocalPosition


class OffboardControl(Node):

    def __init__(self):
        super().__init__('minimal_publisher')

                # QoS profiles
        qos_profile_pub = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=0
        )

        qos_profile_sub = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=0
        )

        self.status_sub = self.create_subscription(
            VehicleStatus,
            'fmu/out/vehicle_status',
            self.vehicle_status_callback,
            qos_profile_sub)
        self.status_sub_v1 = self.create_subscription(
            VehicleStatus,
            'fmu/out/vehicle_status_v1',
            self.vehicle_status_callback,
            qos_profile_sub)
        self.local_pos_sub = self.create_subscription(
            VehicleLocalPosition,
            'fmu/out/vehicle_local_position',
            self.local_position_callback,
            qos_profile_sub)
        self.local_pos_sub_v1 = self.create_subscription(
            VehicleLocalPosition,
            'fmu/out/vehicle_local_position_v1',
            self.local_position_callback,
            qos_profile_sub)
        self.publisher_offboard_mode = self.create_publisher(OffboardControlMode, 'fmu/in/offboard_control_mode', qos_profile_pub)
        self.publisher_trajectory = self.create_publisher(TrajectorySetpoint, 'fmu/in/trajectory_setpoint', qos_profile_pub)
        timer_period = 0.02  # seconds
        self.timer = self.create_timer(timer_period, self.cmdloop_callback)
        self.dt = timer_period
        self.declare_parameter('radius', 10.0)
        self.declare_parameter('omega', 5.0)
        self.declare_parameter('altitude', 5.0)
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        # Note: no parameter callbacks are used to prevent sudden inflight changes of radii and omega
        # which would result in large discontinuities in setpoints
        self.theta = 0.0
        self.local_pose = None  # (timestamp, x, y, z, heading) in NED
        self.offboard_entry_ts = None
        self.anchor = None  # (x, y, z, heading) captured on Offboard entry/re-entry
        self.climb_rate = 1.0  # m/s
        self.radius_rate = 0.5  # m/s
        self.cur_z = 0.0
        self.cur_radius = 0.0
        self.radius = self.get_parameter('radius').value
        self.omega = self.get_parameter('omega').value
        self.altitude = self.get_parameter('altitude').value

    def vehicle_status_callback(self, msg):
        # TODO: handle NED->ENU transformation
        print("NAV_STATUS: ", msg.nav_state)
        print("  - offboard status: ", VehicleStatus.NAVIGATION_STATE_OFFBOARD)
        if (msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                and self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD):
            self.offboard_entry_ts = msg.timestamp
            self.anchor = None
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state

    def local_position_callback(self, msg):
        if msg.xy_valid and msg.z_valid:
            self.local_pose = (msg.timestamp, float(msg.x), float(msg.y), float(msg.z), float(msg.heading))

    def cmdloop_callback(self):
        # Publish offboard control modes
        offboard_msg = OffboardControlMode()
        offboard_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        offboard_msg.position=True
        offboard_msg.velocity=False
        offboard_msg.acceleration=False
        self.publisher_offboard_mode.publish(offboard_msg)
        if self.local_pose is None:
            return
        lp_ts, x, y, z, heading = self.local_pose

        active = (self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
                  and self.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        if not active:
            self.anchor = None
            self.theta = 0.0
            self.cur_radius = 0.0
            self.cur_z = min(z, 0.0)
            trajectory_msg = TrajectorySetpoint()
            trajectory_msg.position = [x, y, z]
            trajectory_msg.yaw = heading
            self.publisher_trajectory.publish(trajectory_msg)
            return

        if self.anchor is None:
            # Wait for a fresh valid position sample after Offboard entry/re-entry
            if self.offboard_entry_ts is not None and lp_ts < self.offboard_entry_ts:
                return
            self.anchor = (x, y, z, heading)
            self.theta = 0.0
            self.cur_radius = 0.0
            self.cur_z = min(z, 0.0)
        x0, y0, _, yaw0 = self.anchor

        target_z = -self.altitude
        step = self.climb_rate * self.dt
        self.cur_z += max(-step, min(step, target_z - self.cur_z))
        px, py = x0, y0

        if abs(target_z - self.cur_z) <= 0.2:
            self.cur_radius = min(self.radius, self.cur_radius + self.radius_rate * self.dt)
            px = x0 + self.cur_radius * (np.cos(self.theta) - 1.0)
            py = y0 + self.cur_radius * np.sin(self.theta)
            self.theta = self.theta + self.omega * self.dt

        trajectory_msg = TrajectorySetpoint()
        trajectory_msg.position = [float(px), float(py), float(self.cur_z)]
        trajectory_msg.yaw = float(yaw0)
        self.publisher_trajectory.publish(trajectory_msg)


def main(args=None):
    rclpy.init(args=args)

    offboard_control = OffboardControl()

    rclpy.spin(offboard_control)

    offboard_control.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
