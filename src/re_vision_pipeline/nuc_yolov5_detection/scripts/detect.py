#!/usr/bin/env python3
import os
import time
import sys

os.environ['KMP_DUPLICATE_LIB_OK'] = 'True'

# Python imports
import numpy as np
import cv2

# ROS imports
import rospy
import scipy.io as sio
import std_msgs.msg
from sensor_msgs.msg import Image
from aricc_vision_msgs.msg import DlObject, DlObjectArray

# Deep Learning imports
import torch
from torch.cuda import is_available
import yaml
from geometry_msgs.msg import Point32, Polygon
from numpy import random
from skimage.transform import resize
from std_msgs.msg import UInt8
from torch.autograd import Variable
from nuc_yolov5_detection.msg import BoundingBox, BoundingBoxes

from models.experimental import attempt_load
from utils.datasets import LoadImages, LoadStreams
from utils.general import (apply_classifier, check_img_size,
                           check_requirements, increment_path,
                           non_max_suppression, scale_coords, set_logging,
                           strip_optimizer)
from utils.plots import plot_one_box
from utils.torch_utils import load_classifier, select_device, time_sync

class Detector:
    def __init__(self):
        rospy.init_node('yolov5_object_detection_node')
        # Load weights parameter
        self.weights_path = rospy.get_param('~weights_path')
        rospy.loginfo("Found weights, loading %s", self.weights_path)

        # Raise error if it cannot find the model
        if not os.path.isfile(self.weights_path):
            raise IOError(('{:s} not found.').format(self.weights_path))

        # Load image parameter and confidence threshold
        self.image_topic = rospy.get_param(
            '~image_topic', '/camera/color/image_raw')

        log_str = "Subscribing to image topic: %s" % self.image_topic
        rospy.loginfo(log_str)

        self.conf_thres = rospy.get_param('~confidence', 0.5)

        # Load other parameters
        self.device_name = 'cpu' # 0 (gpu) or cpu
        self.device = select_device(self.device_name)
        #self.gpu_id = rospy.get_param('~gpu_id', 0)
        self.network_img_size = rospy.get_param('~img_size', 416)
        self.publish_image = rospy.get_param('~publish_image')
        self.iou_thres = 0.45
        self.augment = False

        self.classes = None
        self.agnostic_nms = False

        self.w = 0
        self.h = 0

        # Second-stage classifier
        self.classify = False

        # Initialize
        self.half = self.device.type != 'cpu'  # half precision only supported on CUDA

        # Load model
        self.model = attempt_load(
            self.weights_path, map_location = self.device)  # load FP32 model
        self.stride = int(self.model.stride.max())      # model stride
        self.network_img_size = check_img_size(
            self.network_img_size, s = self.stride)  # check img_size

        if torch.cuda.is_available():
            rospy.loginfo("CUDA is available, use GPU")
            self.model.cuda()
        else:
            rospy.loginfo("CUDA is not available, use CPU")
        self.model.eval()

        if self.half:
            self.model.half()  # to FP16

        if self.classify:
            self.modelc = load_classifier(name='resnet50', n=2)  # initialize
            self.modelc.load_state_dict(torch.load(
                'weights/resnet50.pt', map_location = self.device)['model']).to(self.device).eval()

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
        self.detected_objects_topic = rospy.get_param('~detected_objects_topic')
        self.published_image_topic = rospy.get_param('~detections_image_topic')
        self.published_splackie_topic = rospy.get_param('~splackie_topic')

        # Define subscribers
        self.image_sub = rospy.Subscriber(
            self.image_topic, Image, self.image_cb, queue_size=1, buff_size=2**24)

        # Define publishers
        self.pub_ = rospy.Publisher(
            self.detected_objects_topic, BoundingBoxes, queue_size=1) # not used
        self.pub_viz_ = rospy.Publisher(
            self.published_image_topic, Image, queue_size=1)
        self.pub_output_ = rospy.Publisher(
            self.published_splackie_topic, DlObjectArray, queue_size=1)
        rospy.loginfo("Launched node for object detection")

        # Spin
        rospy.spin()

    def image_cb(self, data):
        # Convert the image to OpenCV
        self.cv_img = self.imgmsg_to_cv2(data)

        # Initialize detection results
        detection_results = BoundingBoxes()
        detection_results.header = data.header
        detection_results.image_header = data.header
        input_img = self.preprocess(self.cv_img)

        if torch.cuda.is_available():
            input_img = Variable(input_img.type(torch.cuda.FloatTensor))
        else:
            input_img = Variable(input_img.type(torch.FloatTensor))

        # Get detections from network
        with torch.no_grad():
            detections = self.model(input_img)[0]
            detections = non_max_suppression(detections, self.conf_thres,
                                             self.iou_thres,
                                             classes = self.classes,
                                             agnostic = self.agnostic_nms)
        # Parse detections
        if detections[0] is not None:
            for detection in detections[0]:
                # Get xmin, ymin, xmax, ymax, confidence and class
                xmin, ymin, xmax, ymax, conf, det_class = detection
                pad_x = max(self.h - self.w, 0) * \
                    (self.network_img_size/max(self.h, self.w))
                pad_y = max(self.w - self.h, 0) * \
                    (self.network_img_size/max(self.h, self.w))
                unpad_h = self.network_img_size-pad_y
                unpad_w = self.network_img_size-pad_x
                xmin_unpad = ((xmin-pad_x//2)/unpad_w)*self.w
                xmax_unpad = ((xmax-xmin)/unpad_w)*self.w + xmin_unpad
                ymin_unpad = ((ymin-pad_y//2)/unpad_h)*self.h
                ymax_unpad = ((ymax-ymin)/unpad_h)*self.h + ymin_unpad

                # Populate darknet message
                detection_msg = BoundingBox()
                detection_msg.xmin = int(xmin_unpad)
                detection_msg.xmax = int(xmax_unpad)
                detection_msg.ymin = int(ymin_unpad)
                detection_msg.ymax = int(ymax_unpad)
                detection_msg.center.x = (int(xmax_unpad)+int(xmin_unpad))/2
                detection_msg.center.y = (int(ymax_unpad)+int(ymin_unpad))/2
                detection_msg.probability = float(conf)
                detection_msg.Class = self.names[int(det_class)]

                # Append in overall detection message
                detection_results.bounding_boxes.append(detection_msg)

        # Publish detection results
        self.pub_.publish(detection_results)

        # Visualize detection results
        if (self.publish_image):
            self.visualize_and_publish(detection_results, self.cv_img)
        return True

    def preprocess(self, img):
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
        input_img = resize(self.padded_image,
            (self.network_img_size, self.network_img_size, 3))/255.

        # Channels-first
        input_img = np.transpose(input_img, (2, 0, 1))
        # As pytorch tensor
        input_img = torch.from_numpy(input_img).float()
        input_img = input_img[None]
        return input_img

    def visualize_and_publish(self, output, imgIn):
        # Copy image and visualize
        imgOut = imgIn.copy()
        font = cv2.FONT_HERSHEY_SIMPLEX
        fontScale = 0.8
        thickness = 2

        # Initialize detection results
        object_msg_results = DlObjectArray()

        for index in range(len(output.bounding_boxes)):
            label = output.bounding_boxes[index].Class
            x_p1 = output.bounding_boxes[index].xmin
            y_p1 = output.bounding_boxes[index].ymin
            x_p3 = output.bounding_boxes[index].xmax
            y_p3 = output.bounding_boxes[index].ymax
            center_x = output.bounding_boxes[index].center.x
            center_y = output.bounding_boxes[index].center.y
            confidence = output.bounding_boxes[index].probability

            # Set class color
            color = self.colors[self.names.index(label)]

            # Create rectangle
            cv2.rectangle(imgOut, (int(x_p1), int(y_p1)), (int(x_p3), int(
                y_p3)), (color[0], color[1], color[2]), thickness)
            cv2.circle(imgOut, (int(center_x), int(center_y)), 1,
                (color[0], color[1], color[2]), thickness)
            text = ('{:s}: {:.3f}').format(label, confidence)
            cv2.putText(imgOut, text, (int(x_p1), int(y_p1+20)), font,
                        fontScale, (255, 255, 255), thickness, cv2.LINE_AA)
            #print(f"Object: {label}, Center: {round(center_x)}, {round(center_y)}")

            # Populate center coordinates and class of detected objects
            object_msg = DlObject()
            object_msg.center.x = float(center_x)
            object_msg.center.y = float(center_y)
            object_msg.name = label

            # Append in overall detection message
            object_msg_results.items.append(object_msg)

        # Publish visualization image
        image_msg = self.cv2_to_imgmsg(imgOut)
        image_msg.header.frame_id = 'Front_D435_color_frame'
        image_msg.header.stamp = rospy.Time.now()
        self.pub_viz_.publish(image_msg)

        # Publish result output for NUC
        object_msg_results.header.stamp = rospy.Time.now()
        object_msg_results.header.frame_id = 'Front_D435_color_frame'
        self.pub_output_.publish(object_msg_results)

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
