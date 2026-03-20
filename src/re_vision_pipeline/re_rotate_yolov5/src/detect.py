#!/usr/bin/env python3
import os
import sys
import time
from pathlib import Path

import cv2
import torch
import torch.backends.cudnn as cudnn
from torch.cuda import is_available
import random
import numpy as np

from models.experimental import attempt_load
from utils.datasets import LoadStreams, LoadImages
from utils.general import (check_img_size, check_requirements, check_imshow
                        , strip_optimizer, set_logging, increment_path,
			              rotate_non_max_suppression, rotate_scale_coords)       # removed: non_max_suppression, save_one_box, apply_classifier, xyxy2xywh, scale_coords
from utils.plots import colors, rotate_plot_one_box                              # removed: plot_one_box, polygon_plot_one_box
from utils.torch_utils import select_device                                      # removed: load_classifier
from torch.autograd import Variable

# ROS imports
import rospy
import std_msgs.msg
from sensor_msgs.msg import Image
from aricc_vision_msgs.msg import RotateObject, RotateObjectArray

# TODO: 1. check line 159 values and make necessary changes if needed
#       2. edit corresponding message files
#       3. find out how to install cuda toolkit 11.2


class Detector:
    def __init__(self):
        rospy.init_node('rotate_yolov5_object_detection_node')
        # Load weights parameter
        self.weights_path = rospy.get_param('~weights_path')
        rospy.loginfo("Found weights, loading %s", self.weights_path)

        # Raise error if it cannot find weights
        if not os.path.isfile(self.weights_path):
            raise IOError(('{:s} not found.').format(self.weights_path))

        # Load image parameter and confidence threshold
        self.image_topic = rospy.get_param(
            '~image_topic', '/camera/color/image_raw')

        log_str = "Subscribing to image topic: %s" % self.image_topic
        rospy.loginfo(log_str)

        self.conf_thres = 0.45

        # Load other parameters
        self.device_name = 'cpu' # 0 (gpu) or cpu
        self.device = select_device(self.device_name)
        self.network_img_size = rospy.get_param('~img_size', 640)
        self.publish_image = rospy.get_param('~publish_image')
        self.iou_thres = 0.45
        self.augment = False
        self.h = 0
        self.w = 0
        self.max_det = 10

        self.classes = None
        self.agnostic_nms = False
        self.hide_conf = False
        self.hide_labels = False

        # Second-stage classifier
        self.classify = False
        assert not self.classify, "rotate does not support second-stage classifier"

        # Initialize
        self.half = self.device.type != 'cpu'  # half precision only supported on CUDA

        # Load model
        self.model = attempt_load(
            self.weights_path, map_location = self.device)  # load FP32 model
        self.stride = int(self.model.stride.max())      # model stride
        self.network_img_size = check_img_size(self.network_img_size, s = self.stride)  # check img_size

        if torch.cuda.is_available():
            rospy.loginfo("CUDA is available, use GPU")
            self.model.cuda()
        else:
            rospy.loginfo("CUDA is not available, use CPU")
        self.model.eval()

        if self.half:
            rospy.loginfo("CUDA is available, use GPU")
            self.model.half()  # to FP16
        else:
            rospy.loginfo("CUDA is not available, use CPU")

        # Get names and colors
        self.names = self.model.module.names if hasattr(
            self.model, 'module') else self.model.names
        self.colors = [[random.randint(0, 255)
                        for _ in range(3)] for _ in self.names]

        # Run inference
        if self.device.type != 'cpu':
            self.model(torch.zeros(1, 3, self.network_img_size, self.network_img_size).to(
                self.device).type_as(next(self.model.parameters())))  # run once

        # Load publisher topic
        self.published_image_topic = rospy.get_param('~detections_image_topic')
        self.published_splackie_topic = rospy.get_param('~splackie_topic')

        # Define subscribers
        self.image_sub = rospy.Subscriber(
            self.image_topic, Image, self.image_cb, queue_size=1, buff_size=2**24)

        # Define publishers
        self.pub_viz_ = rospy.Publisher(
            self.published_image_topic, Image, queue_size=1)
        self.pub_output_ = rospy.Publisher(
            self.published_splackie_topic, RotateObjectArray, queue_size=1)
        rospy.loginfo("Launched node for object detection")

        # Spin
        rospy.spin()

    # Callback function for image_sub
    def image_cb(self, data):
        # Convert the image to OpenCV
        self.cv_img = self.imgmsg_to_cv2(data) # (480, 640, 3)
        input_img = self.preprocess(self.cv_img) # torch.Size([1, 3, 416, 416]) im0 equivalent

        if torch.cuda.is_available():
            input_img = Variable(input_img.type(torch.cuda.HalfTensor))

        # Inference
        with torch.no_grad():
            detections = self.model(input_img, augment = False)[0]                  # torch.size([1, 17745, 20])
            detections = rotate_non_max_suppression(detections, self.conf_thres,    # list of x y w h re im conf class
                                             self.iou_thres,
                                             classes = self.classes,
                                             agnostic = self.agnostic_nms,
                                             max_det = self.max_det)
        detection_msg_results = RotateObjectArray()
        detection_msg = RotateObject()
        # iterate through detections andp publish
        for i, detection in enumerate(detections):
            for x, y, w, h, re ,im, conf, obj_class in detection:
                detection_msg.center.x = round(int(x))
                detection_msg.center.y = round(int(y))
                detection_msg.real = float(re)
                detection_msg.imaginary = float(im)
                detection_msg.probability = float(conf)
                detection_msg.name = self.names[int(obj_class)]
                # Append in overall detection message
                detection_msg_results.items.append(detection_msg)
            # Draw rotated bounding boxes
            if len(detection):
                detection[:, :4] = rotate_scale_coords(input_img.shape[2:], detection[:, :4], self.cv_img.shape).round()
                for *xywh, real, imagin, conf, cls in reversed(detection):
                    c = int(cls)  # integer class
                    label = None if self.hide_labels else (self.names[c] if self.hide_conf else f'{self.names[c]} {conf:.2f}')
                    rotate_plot_one_box(torch.tensor([*xywh, real, imagin]).cpu().view(-1, 6).numpy(),      # Drawing of rotated boxes using sin(θ) and cos(θ)
                            self.cv_img, label=label, color=colors(c, True), line_thickness=2)

                    image_msg = self.cv2_to_imgmsg(self.cv_img)
                    image_msg.header.frame_id = 'Front_D435_color_frame'
                    image_msg.header.stamp = rospy.Time.now()
                    self.pub_viz_.publish(image_msg)

            # Publish result output for NUC
            detection_msg_results.header.stamp = rospy.Time.now()
            detection_msg_results.header.frame_id = 'Front_D435_color_frame'
            self.pub_output_.publish(detection_msg_results)
            return True

    def imgmsg_to_cv2(self, img_msg):
        if img_msg.encoding != "rgb8":
            rospy.logerr("Please change to rgb8...")
        dtype = np.dtype("uint8") # Hardcode to 8 bits...
        dtype = dtype.newbyteorder('>' if img_msg.is_bigendian else '<')
        image_opencv = np.ndarray(shape=(img_msg.height, img_msg.width, 3),
                        dtype=dtype, buffer=img_msg.data)
        # If the byt order is different between the message and the system.
        if img_msg.is_bigendian == (sys.byteorder == 'little'):
            image_opencv = image_opencv.byteswap().newbyteorder()
        return image_opencv

    def preprocess(self, img): # replaces LoadStreams
        # Extract image and shape
        img = np.copy(img)
        img = img.astype(float)
        height, width, channels = img.shape
        if (height != self.h) or (width != self.w):
            self.h = height
            self.w = width
            # Determine image to be used
            self.padded_image = np.zeros(
                (max(self.h, self.w), max(self.h, self.w), channels)).astype(float)

        # Add padding
        if (self.w > self.h):
            self.padded_image[(self.w-self.h)//2: self.h +
                              (self.w-self.h)//2, :, :] = img
        else:
            self.padded_image[:, (self.h-self.w)//2: self.w +
                              (self.h-self.w)//2, :] = img
        # Resize and normalize
        input_img = np.resize(self.padded_image,
            (self.network_img_size, self.network_img_size, 3))/255.

        # Channels-first
        input_img = np.transpose(input_img, (2, 0, 1))

        # As pytorch tensor
        input_img = torch.from_numpy(input_img).float()
        input_img = input_img[None]

        return input_img

    def cv2_to_imgmsg(self, cv_image):
        img_msg = Image()
        img_msg.height = cv_image.shape[0]
        img_msg.width = cv_image.shape[1]
        img_msg.encoding = "rgb8"
        img_msg.is_bigendian = 0
        img_msg.data = cv_image.tobytes()
        img_msg.step = len(img_msg.data)//img_msg.height
        return img_msg

if __name__ == '__main__':
    try:
        Detector()
        time.sleep(1)
    except rospy.ROSInterruptException:
        rospy.logerr('Could not start object detection node.')
