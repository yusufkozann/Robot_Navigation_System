#!/usr/bin/env python3
"""ROS 1 reactive obstacle-avoidance node for the 3-laser Stage mobile robot."""

from __future__ import annotations

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

from simstage_group2.navigation_core import NavigationConfig, ReactiveController


class ReactiveNavigationNode:
    """Subscribes to front/left/right Stage laser scans and publishes /cmd_vel."""

    def __init__(self) -> None:
        rospy.init_node("reactive_navigation", anonymous=False)

        cfg = NavigationConfig(
            front_threshold_m=float(rospy.get_param("~front_threshold_m", 0.90)),
            side_threshold_m=float(rospy.get_param("~side_threshold_m", 1.20)),
            forward_speed_mps=float(rospy.get_param("~forward_speed_mps", 0.80)),
            caution_speed_mps=float(rospy.get_param("~caution_speed_mps", 0.45)),
            turn_speed_radps=float(rospy.get_param("~turn_speed_radps", 0.65)),
            max_sensor_range_m=float(rospy.get_param("~max_sensor_range_m", 5.60)),
        )
        self.controller = ReactiveController(cfg)
        self.rate = rospy.Rate(float(rospy.get_param("~control_rate_hz", 10.0)))

        self.front_scan: LaserScan | None = None
        self.left_scan: LaserScan | None = None
        self.right_scan: LaserScan | None = None

        # Matches autobot.inc sensor ordering: 0=front, 1=left (+90 deg), 2=right (-90 deg)
        self.laser_front_sub = rospy.Subscriber("base_scan_0", LaserScan, self._front_cb, queue_size=1)
        self.laser_left_sub = rospy.Subscriber("base_scan_1", LaserScan, self._left_cb, queue_size=1)
        self.laser_right_sub = rospy.Subscriber("base_scan_2", LaserScan, self._right_cb, queue_size=1)
        self.cmd_vel_pub = rospy.Publisher("cmd_vel", Twist, queue_size=1)

    def _front_cb(self, msg: LaserScan) -> None:
        self.front_scan = msg

    def _left_cb(self, msg: LaserScan) -> None:
        self.left_scan = msg

    def _right_cb(self, msg: LaserScan) -> None:
        self.right_scan = msg

    def step(self) -> None:
        cmd = self.controller.compute_command(
            front_ranges=self.front_scan.ranges if self.front_scan else None,
            left_ranges=self.left_scan.ranges if self.left_scan else None,
            right_ranges=self.right_scan.ranges if self.right_scan else None,
        )
        twist = Twist()
        twist.linear.x = cmd.linear_x
        twist.angular.z = cmd.angular_z
        self.cmd_vel_pub.publish(twist)

    def run(self) -> None:
        while not rospy.is_shutdown():
            self.step()
            self.rate.sleep()


if __name__ == "__main__":
    try:
        ReactiveNavigationNode().run()
    except rospy.ROSInterruptException:
        pass
