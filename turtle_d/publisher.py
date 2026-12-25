#! /usr/bin/env python3


import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose
from geometry_msgs.msg import Twist

import math

topic_sub = '/turtle1/pose'  # For feedback type stuff
topic_pub = '/turtle1/cmd_vel'  # For Publishing the velocity as a Twist type message


# Im going to be drawing a D with diameter = 4


class publisher(Node):
    def __init__(self):
        super().__init__('publisher')
        self.sub = self.create_subscription(Pose, topic_sub, self.receive_callback, 10)
        self.pub = self.create_publisher(Twist, topic_pub, 10)

        self.initPose = Pose()
        self.current_pose = Pose()
        self.cmd_vel = Twist()
        self.state = 'REST'

        self.radius = 2
        self.linear_speed = 1.0
        self.kp_lin = 1.5
        self.kp_ang = 2.0

        self.count = 0

    def receive_callback(self, msg):
        if self.count == 0:
            self.initPose = msg
            self.state = 'TURNACW'
        self.current_pose = msg
        targetUp = self.initPose.theta + 1.5708
        if targetUp > 3.1416:
            targetUp -= 6.2832
        targetLat = targetUp - 1.5708
        if self.state == 'MOVEUP':
            error3 = self.initPose.y + 4 - self.current_pose.y
            if abs(error3) < 0.01:
                self.cmd_vel.linear.x = 0.0
                self.state = 'TURNCW'
            else:
                self.cmd_vel.linear.x = self.kp_lin * abs(error3)
        elif self.state == 'TURNACW':
            error2 = targetUp - self.current_pose.theta
            if abs(error2) < 0.002:
                self.state = 'MOVEUP'
                self.cmd_vel.angular.z = 0.0
            else:
                self.cmd_vel.angular.z = self.kp_ang * (error2)

        elif self.state == 'TURNCW':
            error = targetLat - self.current_pose.theta
            if abs(error) < 0.002:
                self.cmd_vel.angular.z = 0.0
                self.state = 'MOVECIRC'
            else:
                self.cmd_vel.angular.z = -self.kp_ang * abs(error)
        elif self.state == 'MOVECIRC':
            errx = self.initPose.x - self.current_pose.x
            erry = self.initPose.y - self.current_pose.y
            dist = math.hypot(errx, erry)
            if abs(errx) < 0.015 and abs(erry) < 0.015:
                self.cmd_vel.linear.x = 0.0
                self.cmd_vel.angular.z = 0.0
                self.state = 'REST'
            else:
                self.cmd_vel.linear.x = min(self.linear_speed, self.kp_lin * dist)
                self.cmd_vel.angular.z = -self.cmd_vel.linear.x / self.radius

        elif self.state == 'REST':
            self.cmd_vel.linear.x = 0.0
            self.cmd_vel.linear.y = 0.0
            self.cmd_vel.angular.z = 0.0
        self.pub.publish(self.cmd_vel)
        self.count += 1


def main(args=None):
    rclpy.init(args=args)

    sender = publisher()

    rclpy.spin(sender)

    sender.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()
