#!/usr/bin/env python3
"""Publish mecanum odometry from wheel joint positions.

`odom_drift` (0-3, default 0: none) adds the error of a worse odometry, to test SLAM against
(SLAM plan, Stage 8). The wheel encoders here measure the simulated wheels exactly, and the
only error left is wheel slip (motion_profile), so SLAM never had much to correct. Per
launch, from `odom_drift_seed`, a **systematic** error with a fixed size per level and a
random sign: forward and sideways scale, rotation scale, and (level 3) a heading bias per
metre driven; then every step a **random walk**, Gaussian, its standard deviation growing
with the square root of the distance and rotation of the step. The pose, the TF and the
twist all carry it, as a real odometry's error would. See DRIFT_LEVELS.
"""

import math
import random

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster


POSE_COVARIANCE_DIAGONAL = (0.001, 0.001, 0.001, 0.001, 0.001, 0.01)
TWIST_COVARIANCE_DIAGONAL = (0.001, 0.001, 0.001, 0.001, 0.001, 0.01)


# level: (scale, yaw scale, heading bias rad per m, random walk m per sqrt(m),
#         random walk rad per sqrt(rad turned)), the scales as fractions.
DRIFT_LEVELS = {
    0: (0.0, 0.0, 0.0, 0.0, 0.0),
    1: (0.02, 0.02, 0.0, 0.01, 0.01),
    2: (0.05, 0.05, 0.0, 0.02, 0.02),
    3: (0.10, 0.10, 0.02, 0.04, 0.04),
}


class OdometryDrift:
    """The odometry error of one launch (see the module docstring)."""

    def __init__(self, level, seed):
        if level not in DRIFT_LEVELS:
            raise ValueError(f"odom_drift must be one of {sorted(DRIFT_LEVELS)}, not {level}")
        scale, yaw_scale, bias, self.walk_xy, self.walk_yaw = DRIFT_LEVELS[level]
        self.rng = random.Random(seed)
        sign = lambda: self.rng.choice((-1.0, 1.0))  # noqa: E731
        self.scale_x = 1.0 + sign() * scale
        self.scale_y = 1.0 + sign() * scale
        self.scale_yaw = 1.0 + sign() * yaw_scale
        self.bias = sign() * bias
        self.level = level

    def apply(self, dx, dy, dyaw):
        """The step (robot frame) as this odometry measures it."""
        dist = math.hypot(dx, dy)
        dx, dy = dx * self.scale_x, dy * self.scale_y
        dyaw = dyaw * self.scale_yaw + self.bias * dist
        if self.walk_xy > 0.0 and dist > 0.0:
            sd = self.walk_xy * math.sqrt(dist)
            dx += self.rng.gauss(0.0, sd)
            dy += self.rng.gauss(0.0, sd)
        if self.walk_yaw > 0.0 and (dyaw or dist):
            dyaw += self.rng.gauss(0.0, self.walk_yaw * math.sqrt(abs(dyaw) + dist))
        return dx, dy, dyaw

    def describe(self):
        return (f"level {self.level}: scale x {self.scale_x:.3f}, y {self.scale_y:.3f}, "
                f"yaw {self.scale_yaw:.3f}, heading bias {self.bias:+.3f} rad/m, "
                f"random walk {self.walk_xy} m/sqrt(m), {self.walk_yaw} rad/sqrt(rad)")


def diagonal_covariance(values):
    covariance = [0.0] * 36
    for index, value in enumerate(values):
        covariance[index * 6 + index] = value
    return covariance


def quaternion_from_yaw(yaw):
    half_yaw = yaw * 0.5
    return (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class WheelStateOdometry(Node):
    def __init__(self):
        super().__init__("wheel_state_odometry")

        self.declare_parameter("front_left_joint", "front_left_wheel_joint")
        self.declare_parameter("front_right_joint", "front_right_wheel_joint")
        self.declare_parameter("back_left_joint", "back_left_wheel_joint")
        self.declare_parameter("back_right_joint", "back_right_wheel_joint")
        self.declare_parameter("wheel_base", 0.16)
        self.declare_parameter("wheel_separation", 0.169)
        self.declare_parameter("wheel_radius", 0.0325)
        self.declare_parameter("max_wheel_position_jump", 2.0 * math.pi)
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_footprint")
        self.declare_parameter("odom_drift", 0)
        self.declare_parameter("odom_drift_seed", 1)

        self.front_left_joint = self.get_parameter("front_left_joint").value
        self.front_right_joint = self.get_parameter("front_right_joint").value
        self.back_left_joint = self.get_parameter("back_left_joint").value
        self.back_right_joint = self.get_parameter("back_right_joint").value
        self.joint_names = (
            self.front_left_joint,
            self.front_right_joint,
            self.back_left_joint,
            self.back_right_joint,
        )

        self.wheel_base = float(self.get_parameter("wheel_base").value)
        self.wheel_separation = float(
            self.get_parameter("wheel_separation").value)
        self.wheel_radius = float(self.get_parameter("wheel_radius").value)
        self.max_wheel_position_jump = float(
            self.get_parameter("max_wheel_position_jump").value)
        self.odom_frame_id = self.get_parameter("odom_frame_id").value
        level = int(self.get_parameter("odom_drift").value)
        self.drift = OdometryDrift(level, int(self.get_parameter("odom_drift_seed").value)) \
            if level else None
        self.base_frame_id = self.get_parameter("base_frame_id").value

        self.x = 0.0
        self.y = 0.0
        self.heading = 0.0
        self.previous_positions = None
        self.previous_stamp = None

        self.pose_covariance = diagonal_covariance(POSE_COVARIANCE_DIAGONAL)
        self.twist_covariance = diagonal_covariance(TWIST_COVARIANCE_DIAGONAL)

        self.odom_publisher = self.create_publisher(Odometry, "/odom", 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 10)

        self.get_logger().info(
            "Publishing wheel-state odometry from /joint_states to /odom"
            + (f", with drift {self.drift.describe()}" if self.drift else ""))

    def joint_state_callback(self, msg):
        positions = self.extract_positions(msg)
        if positions is None:
            return

        stamp = msg.header.stamp
        stamp_seconds = stamp.sec + stamp.nanosec * 1e-9

        if self.previous_positions is None:
            self.previous_positions = positions
            self.previous_stamp = stamp_seconds
            self.publish_odometry(stamp, 0.0, 0.0, 0.0)
            return

        if stamp_seconds < self.previous_stamp:
            self.get_logger().warn(
                "Joint-state time moved backwards; resetting integrated odometry")
            self.x = 0.0
            self.y = 0.0
            self.heading = 0.0
            self.previous_positions = positions
            self.previous_stamp = stamp_seconds
            self.publish_odometry(stamp, 0.0, 0.0, 0.0)
            return

        dt = stamp_seconds - self.previous_stamp
        if dt < 0.0001:
            return

        delta = {
            name: positions[name] - self.previous_positions[name]
            for name in self.joint_names
        }
        discontinuous = [
            name for name, value in delta.items()
            if abs(value) > self.max_wheel_position_jump
        ]
        if discontinuous:
            self.get_logger().warn(
                "Rebasing wheel-state odometry after a joint-position "
                f"discontinuity in {discontinuous}")
            self.previous_positions = positions
            self.previous_stamp = stamp_seconds
            self.publish_odometry(stamp, 0.0, 0.0, 0.0)
            return

        linear_x_delta = self.wheel_radius * (
            delta[self.front_left_joint] +
            delta[self.front_right_joint] +
            delta[self.back_left_joint] +
            delta[self.back_right_joint]) * 0.25

        linear_y_delta = self.wheel_radius * (
            -delta[self.front_left_joint] +
            delta[self.front_right_joint] +
            delta[self.back_left_joint] -
            delta[self.back_right_joint]) * 0.25

        angular_length = 0.5 * (self.wheel_base + self.wheel_separation)
        angular_delta = self.wheel_radius * (
            -delta[self.front_left_joint] +
            delta[self.front_right_joint] -
            delta[self.back_left_joint] +
            delta[self.back_right_joint]) / (4.0 * angular_length)

        if self.drift is not None:
            linear_x_delta, linear_y_delta, angular_delta = self.drift.apply(
                linear_x_delta, linear_y_delta, angular_delta)

        midpoint_heading = self.heading + angular_delta * 0.5
        self.x += (
            linear_x_delta * math.cos(midpoint_heading) -
            linear_y_delta * math.sin(midpoint_heading))
        self.y += (
            linear_x_delta * math.sin(midpoint_heading) +
            linear_y_delta * math.cos(midpoint_heading))
        self.heading = normalize_angle(self.heading + angular_delta)

        self.previous_positions = positions
        self.previous_stamp = stamp_seconds

        self.publish_odometry(
            stamp,
            linear_x_delta / dt,
            linear_y_delta / dt,
            angular_delta / dt)

    def extract_positions(self, msg):
        if len(msg.position) < len(msg.name):
            self.get_logger().warn(
                "JointState message is missing position values",
                throttle_duration_sec=5.0)
            return None

        indexes = {name: index for index, name in enumerate(msg.name)}
        missing = [name for name in self.joint_names if name not in indexes]
        if missing:
            self.get_logger().warn(
                f"JointState message missing wheel joints: {missing}",
                throttle_duration_sec=5.0)
            return None

        positions = {
            name: msg.position[indexes[name]]
            for name in self.joint_names
        }
        if not all(math.isfinite(value) for value in positions.values()):
            return self.warn_nonfinite_positions()
        return positions

    def warn_nonfinite_positions(self):
        """Reject non-finite wheel positions without poisoning integration."""
        self.get_logger().warn(
            "JointState message contains non-finite wheel positions",
            throttle_duration_sec=5.0)
        return None

    def publish_odometry(self, stamp, linear_x, linear_y, angular_z):
        qx, qy, qz, qw = quaternion_from_yaw(self.heading)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.pose.covariance = self.pose_covariance
        odom.twist.twist.linear.x = linear_x
        odom.twist.twist.linear.y = linear_y
        odom.twist.twist.angular.z = angular_z
        odom.twist.covariance = self.twist_covariance
        self.odom_publisher.publish(odom)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame_id
        transform.child_frame_id = self.base_frame_id
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation.x = qx
        transform.transform.rotation.y = qy
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(transform)


def main():
    rclpy.init()
    node = WheelStateOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
