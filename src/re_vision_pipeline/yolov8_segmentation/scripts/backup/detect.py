#!/home/splackie/anaconda3/envs/yolov8/bin/python3

import cv2
import random

import time
import os
import time
import sys

os.environ['KMP_DUPLICATE_LIB_OK'] = 'True'

import rospy
from cv_bridge import CvBridge
import numpy as np
import torch
from skimage.transform import resize

# Deep Learning imports
from ultralytics import YOLO
from ultralytics.engine.results import Results
from ultralytics.engine.results import Boxes
from ultralytics.utils import ops
from ultralytics.engine.results import Masks
from ultralytics.engine.results import Keypoints

from sensor_msgs.msg import Image
from aricc_vision_msgs.msg import DlObject, DlObjectArray
from yolov8_detection.msg import BoundingBox, BoundingBoxes
from std_srvs.srv import SetBool
from 2dbarrier.msg import x_cord, y_cord

class Detector:
    def __init__(self):
        rospy.init_node('yolov8_segmentation_node')
        self.model = rospy.get_param("~model", "yolov8n.pt")
        # Load weights parameter
        self.weights_path = rospy.get_param('~weights_path',"/home/splackie/catkin_ws/src/scout_planning/re_vision_pipeline/yolov8_segmentation/weights/yolov8_seg/train14/weights/best.pt")
        rospy.loginfo("Found weights, loading %s", self.weights_path)

        # Raise error if it cannot find the model
        if not os.path.isfile(self.weights_path):
            raise IOError(('{:s} not found.').format(self.weights_path))

        # Load image parameter and confidence threshold
        self.image_topic = rospy.get_param(
            '~image_topic', "/Front_D435/color/image_raw")

        log_str = "Subscribing to image topic: %s" % self.image_topic
        rospy.loginfo(log_str)

        self.conf_thres = rospy.get_param('~confidence', 0.5)

        # Load other parameters
        self.device_name = 'cpu' # 0 (gpu) or cpu
        self.device = self.device_name
        self.network_img_size = rospy.get_param('~img_size', 640)
        self.publish_image = rospy.get_param('~publish_image', "true")
        self.iou_thres = 0.5
        self.augment = False

        #self.classes = ["Allenkey", "Axis", "Bearing", "Drill", "Housing", "Motor", "Screwdriver", "Spacer", "Wrench"]
        self.agnostic_nms = False

        self.w = 0
        self.h = 0
        self._class_to_color = {}

        self.buffer_name = ""
        self.buffer_conf = 0

        # Load model
        self.yolo = YOLO(self.weights_path)
        # self.yolo.fuse()

        # Load publisher topic
        self.detected_objects_topic = rospy.get_param('~detected_objects_topic', "nuc_yolov8n/image/dl_cot")
        self.published_image_topic = rospy.get_param('~detections_image_topic', "nuc_yolov8n/image")
        self.published_splackie_topic = rospy.get_param('~splackie_topic', "/nuc_yolov8n/output/dl")

        # Define publishers
        self.pub_ = rospy.Publisher(
            self.detected_objects_topic, BoundingBoxes, queue_size=1)
        self.pub_viz_ = rospy.Publisher(
            self.published_image_topic, Image, queue_size=1)
        self.pub_output_ = rospy.Publisher(
            self.published_splackie_topic, DlObjectArray, queue_size=1)
        rospy.loginfo("Launched node for object detection")

        # Define subscribers
        self.image_sub = rospy.Subscriber(self.image_topic, Image, self.image_cb, queue_size=1, buff_size=2**24)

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

        pad_x = max(self.h - self.w, 0) * (self.network_img_size / max(self.h, self.w))
        pad_y = max(self.w - self.h, 0) * (self.network_img_size / max(self.h, self.w))
        unpad_h = self.network_img_size - pad_y
        unpad_w = self.network_img_size - pad_x

        results = self.yolo.predict(source=input_img, save=False, save_txt=False)
        result = results[0]
        segmentation = []
        if results[0].masks is not None:
            for segmentation_ in results[0].masks.xy:
                # contours
                # Apply the formula to unpad the xy coordinates
                segmentation_[:, 0] = ((segmentation_[:, 0] - pad_x // 2) / unpad_w) * self.w
                segmentation_[:, 1] = ((segmentation_[:, 1] - pad_y // 2) / unpad_h) * self.h
                segment = np.array(segmentation_, dtype=np.int32)
                segmentation.append(segment)

            bboxes = np.array(result.boxes.xyxy.cpu(), dtype="int")
            # Get class ids
            classes = np.array(result.boxes.cls.cpu(), dtype="int")
            # Get scores
            scores = np.array(result.boxes.conf.cpu(), dtype="float").round(2)

            for bbox, class_id, seg, score in zip(bboxes, classes, segmentation, scores):
                detection = BoundingBox()
                print("bbox: ", bbox, "class_id: ", class_id, "seg: ", seg, "score: ", score)
                (x1, y1, x2, y2) = bbox
                xmin_unpad = ((x1-pad_x//2)/unpad_w)*self.w
                xmax_unpad = ((x2-x1)/unpad_w)*self.w + xmin_unpad
                ymin_unpad = ((y1-pad_y//2)/unpad_h)*self.h
                ymax_unpad = ((y2-y1)/unpad_h)*self.h + ymin_unpad

                detection.xmin = int(xmin_unpad)
                detection.xmax = int(xmax_unpad)
                detection.ymin = int(ymin_unpad)
                detection.ymax = int(ymax_unpad)
                detection.center.x = (int(xmax_unpad)+int(xmin_unpad))/2
                detection.center.y = (int(ymax_unpad)+int(ymin_unpad))/2
                detection.probability = float(score)
                detection.Class = self.yolo.names[int(class_id)]

                # # Apply the formula to unpad the xy coordinates
                # unpadded_x_coordinates = ((seg[:, 0] - pad_x // 2) / unpad_w) * self.w
                # unpadded_y_coordinates = ((seg[:, 1] - pad_y // 2) / unpad_h) * self.h

                # Create a new array with the unpadded x and y coordinates
                # unpadded_seg = np.column_stack((unpadded_x_coordinates, unpadded_y_coordinates))

                # unpadded_seg_int32 = segmentation.astype(np.int32)
                unpadded_seg_int32 = np.array(seg, dtype="int32")
                cv2.polylines(self.cv_img, [unpadded_seg_int32], True, (255, 0 ,0), 2)

                detection_results.bounding_boxes.append(detection)

            # Publish detection results
            self.pub_.publish(detection_results)

            # Visualize detection results
            self.visualize_and_publish(detection_results, self.cv_img)
        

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
        # # Resize and normalize
        input_img = resize(self.padded_image,
            (self.network_img_size, self.network_img_size, 3))
        
        # Channels-first
        # input_img = np.transpose(input_img, (2, 0, 1))

        # As pytorch tensor
        # input_img = torch.from_numpy(input_img).float()
        # input_img = input_img[None]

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
            if label not in self._class_to_color:
                r = random.randint(0, 255)
                g = random.randint(0, 255)
                b = random.randint(0, 255)
                self._class_to_color[label] = (r, g, b)
            color = self._class_to_color[label]

            # Create rectangle
            # cv2.rectangle(imgOut, (int(x_p1), int(y_p1)), (int(x_p3), int(
            #     y_p3)), (color[0], color[1], color[2]), thickness)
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
        # print(image_msg)
        self.pub_viz_.publish(image_msg)

        # Publish result output for NUC
        object_msg_results.header.stamp = rospy.Time.now()
        object_msg_results.header.frame_id = 'Front_D435_color_frame'
        # print(object_msg_results)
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


