#!/usr/bin/env python

import cv2
import os
import time
import sys
import json
import math
from datetime import date, datetime
import rospy
import random
from cv_bridge import CvBridge
import numpy as np
from sensor_msgs.msg import Image
from geometry_msgs.msg import Point
from std_msgs.msg import String
from aricc_vision_msgs.msg import RotateObject, RotateObjectArray

class Detector:
    def __init__(self):
        rospy.init_node('barrier_detection_node')

        self.image_topic = rospy.get_param('~image_topic', '/camera/color/image_raw')
        self.depth_image_topic = rospy.get_param('~depth_image_topic', '/camera/aligned_depth_to_color/image_raw')
        self.annotated_image_topic = rospy.get_param('~annotated_image_topic', 'annotated_image')
        self.published_empty_space_topic = rospy.get_param('~published_empty_space_topic', '/jetson_empty_space/output/YOLOv9SAM')
        self.subscribe_event_in = rospy.get_param('~published_empty_space_topic', '/re_empty_space_detection/event_in')
        self.logdir_path = rospy.get_param('~logdir_path', '/home/nvidia/catkin_ws/src')
        self.enable_log = rospy.get_param('~enable_log', False)
        self.edge_threshold = rospy.get_param('~edge_threshold', 1)
        self.min_cluster_size = rospy.get_param('~min_cluster_size', 50)  # Minimum cluster size to consider
        self.box_width = rospy.get_param('~box_width', 100)
        self.box_height = rospy.get_param('~box_height', 150)
        self.box_angle = rospy.get_param('~box_angle', 30)  # Angle in degrees

        self.cnt = 0
        self.init = True
        self.edge_points = []  # Initialize edge_points here
        self.frame_counter = 0  # Add a counter for frames
        self.bridge = CvBridge()
        self.depth_image = None
        self.last_valid_position = None
        self.trigger_es = 0

        self.image_sub = rospy.Subscriber(self.image_topic, Image, self.image_cb, queue_size=1)
        self.depth_image_sub = rospy.Subscriber(self.depth_image_topic, Image, self.depth_cb, queue_size=1)
        self.trigger_event_in_sub = rospy.Subscriber(self.subscribe_event_in, String, self.event_in_cb, queue_size=1)
        self.pub_viz_ = rospy.Publisher(self.annotated_image_topic, Image, queue_size=1)
        self.pub_empty_space = rospy.Publisher(self.published_empty_space_topic, RotateObjectArray, queue_size=1)

        rospy.loginfo("Launched node for depth alignment")
        rospy.spin()

    def event_in_cb(self, data):
        self.trigger_es += 1

    def image_cb(self, data):
        self.frame_counter += 1

        if self.frame_counter % 15 != 0 or self.trigger_es == 0:
            return

        rospy.loginfo("image_cb running")
        self.cv_img = self.imgmsg_to_cv2(data)
        input_img, top, bottom, left, right = self.preprocess(self.cv_img)
        annotated_img = input_img.copy()

        if self.depth_image is not None:
            self.annotate_table_edge(annotated_img, top, bottom, left, right)
            self.annotate_prohibited_areas(annotated_img, top + 150, bottom  + 75, left + 50 , right+ 50)
            self.draw_empty_box(annotated_img, top  + 150, bottom + 50, left + 50, right+ 50)

        image_msg = self.cv2_to_imgmsg(annotated_img)
        image_msg.header.frame_id = 'camera_color_frame'
        image_msg.header.stamp = rospy.Time.now()
        self.pub_viz_.publish(image_msg)
        self.trigger_es -= 1
        rospy.loginfo("Published annotated image")

    def depth_cb(self, msg):
        cv_depth_ptr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="16UC1")
        self.depth_image = cv_depth_ptr

        # Debugging information
        min_val = np.min(self.depth_image)
        max_val = np.max(self.depth_image)
        mean_val = np.mean(self.depth_image)
        #rospy.loginfo("Depth image stats - Min: %s, Max: %s, Mean: %s" % (min_val, max_val, mean_val))

    def imgmsg_to_cv2(self, img_msg):
        if img_msg.encoding != "rgb8":
            rospy.logerr("Please change to rgb8...")
        dtype = np.dtype("uint8")
        dtype = dtype.newbyteorder('>' if img_msg.is_bigendian else '<')
        image_opencv = np.ndarray(shape=(img_msg.height, img_msg.width, 3), dtype=dtype, buffer=img_msg.data)
        if img_msg.is_bigendian == (sys.byteorder == 'little'):
            image_opencv = image_opencv.byteswap().newbyteorder()
        return image_opencv

    def preprocess(self, image):
        target_size = 640
        height, width, _ = image.shape
        delta_width = target_size - width
        delta_height = target_size - height
        top = delta_height // 2
        bottom = delta_height - top
        left = delta_width // 2
        right = delta_width - left
        padded_image = cv2.copyMakeBorder(image, top, bottom, left, right, cv2.BORDER_CONSTANT, value=0)
        return padded_image, top, bottom, left, right

    def cv2_to_imgmsg(self, cv_image):
        img_msg = Image()
        img_msg.height = cv_image.shape[0]
        img_msg.width = cv_image.shape[1]
        img_msg.encoding = "rgb8"
        img_msg.is_bigendian = 0
        img_msg.data = cv_image.tostring()
        img_msg.step = len(img_msg.data) // img_msg.height
        return img_msg

    def annotate_table_edge(self, img, top, bottom, left, right):
        height, width = img.shape[:2]

        if self.depth_image is None:
            rospy.logwarn("Depth image is not available for edge detection")
            return

        depth_image_8u = cv2.normalize(self.depth_image, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
        self.edge_points = []

        for y in range(1, self.depth_image.shape[0]):
            for x in range(1, self.depth_image.shape[1]):
                if y < self.depth_image.shape[0] - 1 and x < self.depth_image.shape[1] - 1:
                    depth_diff = abs(int(self.depth_image[y, x]) - int(self.depth_image[y + 1, x + 1]))
                    if depth_diff > self.edge_threshold:  # Use edge threshold from parameter
                        self.edge_points.append((x, y))

        mask = np.zeros_like(depth_image_8u, dtype=np.uint8)
        for point in self.edge_points:
            x, y = point
            if 0 <= y < mask.shape[0] and 0 <= x < mask.shape[1]:  # Ensure indices are within bounds
                mask[y, x] = 255

        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)

        new_clusters = []
        for i in range(1, num_labels):
            x_min = stats[i, cv2.CC_STAT_LEFT]
            y_min = stats[i, cv2.CC_STAT_TOP]
            width = stats[i, cv2.CC_STAT_WIDTH]
            height = stats[i, cv2.CC_STAT_HEIGHT]
            if width * height >= self.min_cluster_size:  # Filter out smaller clusters
                top_left = (x_min + left, y_min + top)
                bottom_right = (x_min + width + left, y_min + height + top)
                cv2.rectangle(img, top_left, bottom_right, (0, 255, 0), 2)
                new_clusters.append((top_left, bottom_right))

        self.clusters = new_clusters
        self.edge_mask = mask

    def annotate_prohibited_areas(self, img, top, bottom, left, right):
        height, width = img.shape[:2]

        # Draw prohibited areas
        prohibited_thickness = 2
        cv2.line(img, (0, top), (width, top), (0, 0, 255), prohibited_thickness)  # Top
        cv2.line(img, (0, height - bottom), (width, height - bottom), (0, 0, 255), prohibited_thickness)  # Bottom
        cv2.line(img, (left, 0), (left, height), (0, 0, 255), prohibited_thickness)  # Left
        cv2.line(img, (width - right, 0), (width - right, height), (0, 0, 255), prohibited_thickness)  # Right

        # Create a mask for the prohibited areas
        self.prohibited_mask = np.zeros_like(img[:, :, 0], dtype=np.uint8)
        cv2.line(self.prohibited_mask, (0, top), (width, top), 255, prohibited_thickness)
        cv2.line(self.prohibited_mask, (0, height - bottom), (width, height - bottom), 255, prohibited_thickness)
        cv2.line(self.prohibited_mask, (left, 0), (left, height), 255, prohibited_thickness)
        cv2.line(self.prohibited_mask, (width - right, 0), (width - right, height), 255, prohibited_thickness)

    def draw_empty_box(self, img, top, bottom, left, right):
        height, width = img.shape[:2]
        center_x = width / 2
        center_y = height / 2
        box_angle_rad = math.radians(self.box_angle)

        # Calculate box dimensions
        box_width_half = int(self.box_width / 2)
        box_height_half = int(self.box_height / 2)

        # Rotate the box around the center
        cos_rad = math.cos(box_angle_rad)
        sin_rad = math.sin(box_angle_rad)

        # Calculate box corners after rotation
        corner1_x = int(center_x - box_width_half * cos_rad + box_height_half * sin_rad)
        corner1_y = int(center_y - box_width_half * sin_rad - box_height_half * cos_rad)
        corner2_x = int(center_x + box_width_half * cos_rad + box_height_half * sin_rad)
        corner2_y = int(center_y + box_width_half * sin_rad - box_height_half * cos_rad)
        corner3_x = int(center_x + box_width_half * cos_rad - box_height_half * sin_rad)
        corner3_y = int(center_y + box_width_half * sin_rad + box_height_half * cos_rad)
        corner4_x = int(center_x - box_width_half * cos_rad - box_height_half * sin_rad)
        corner4_y = int(center_y - box_width_half * sin_rad + box_height_half * cos_rad)

        # Draw rotated box on image
        cv2.line(img, (corner1_x, corner1_y), (corner2_x, corner2_y), (255, 0, 0), 2)
        cv2.line(img, (corner2_x, corner2_y), (corner3_x, corner3_y), (255, 0, 0), 2)
        cv2.line(img, (corner3_x, corner3_y), (corner4_x, corner4_y), (255, 0, 0), 2)
        cv2.line(img, (corner4_x, corner4_y), (corner1_x, corner1_y), (255, 0, 0), 2)

        # Publish the empty space
        empty_space_msg = RotateObjectArray()
        empty_space_msg.header.stamp = rospy.Time.now()
        empty_space_msg.header.frame_id = 'camera_color_frame'

        empty_space_object = RotateObject()
        empty_space_object.type = "empty_space"  # Correct assignment of type
        empty_space_object.x = center_x
        empty_space_object.y = center_y
        empty_space_object.width = self.box_width
        empty_space_object.height = self.box_height
        empty_space_object.angle = self.box_angle

        empty_space_msg.objects.append(empty_space_object)
        self.pub_empty_space.publish(empty_space_msg)

        rospy.loginfo("Published empty space object")


if __name__ == '__main__':
    try:
        Detector()
    except rospy.ROSInterruptException:
        pass
