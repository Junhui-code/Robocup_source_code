#!/usr/bin/env python
import time
import rospy
import struct
import threading
import sys
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from robo_base.msg import OdometryLite
import csv

class RobotOdomTool:

    def __init__(self):
        # Pusblisher and Subcribers
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=5)
        self.sub = rospy.Subscriber("/odometry_lite", OdometryLite, self.odom_callback)

        self.vel_linear = 0.0
        self.vel_angular = 0.3
        self.file = open('/home/ariccspstk/odom_rec.csv', 'wb')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['X', 'Y', 'Theta', 'Linear_X', 'Angular_Z', 'vl', 'vr', 'enc_l','enc_r'])
        self.X = 0.0
        self.TH = 0.0

    def __del__(self):
        self.PublishTwistStop()
        self.file.close()

    def odom_callback(self, msg):
        #print msg.pose.pose
        self.X = msg.pose.position.x
        self.TH = msg.pose.position.z
        self.writer.writerow([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z, msg.twist.linear.x, msg.twist.angular.z, msg.twist.linear.y, msg.twist.linear.z, msg.twist.angular.x, msg.twist.angular.y])

    def PublishTwistMsg(self):
        cmd_vel=Twist()
        cmd_vel.linear.x = self.vel_linear
        cmd_vel.angular.z = self.vel_angular
        self.pub.publish(cmd_vel)

    def PublishTwistStop(self):
        cmd_vel=Twist()
        cmd_vel.linear.x = self.vel_linear = 0.0
        cmd_vel.angular.z = self.vel_angular = 0.0
        self.pub.publish(cmd_vel)

    def getX(self):
        return self.X

    def getTH(self):
        return self.TH

ROS_RATE = 50.0
TARGET_SECS = 10.0
TARGET_COUNT = TARGET_SECS * (1000.0 * (1.0 / ROS_RATE))

TARGET_DISTANCE_X = 1.5

if __name__ == '__main__':
    # Connect to the ROS network
    rospy.init_node('odom_tool', anonymous=True)
    odom_tool = RobotOdomTool()
    rate = rospy.Rate(ROS_RATE) # 50hz
    rospy.loginfo('Odometry Tool Started')
    counter = 0

    rospy.loginfo(odom_tool.getX())

    #while (not rospy.is_shutdown()) and counter < TARGET_COUNT:
    while (not rospy.is_shutdown()) and (odom_tool.getTH() < 1.571):
        #rospy.loginfo('in loop')
        odom_tool.PublishTwistMsg()
        #counter = counter + 1
        rate.sleep()

    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
    odom_tool.PublishTwistStop()
