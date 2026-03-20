#!/home/ariccspstk/anaconda3/envs/yolov8/bin/python3

import time
import rospy
from aricc_vision_msgs.msg import Barrier  # Import your custom message
import numpy as np
from geometry_msgs.msg import Point32
from sensor_msgs.msg import PointCloud
from std_msgs.msg import Header


class upload:
    def __init__(self):
        rospy.init_node('seg_cloud_uploader_node')
        self.frame_ = rospy.get_param("~frame", "front_barrier_link")

        #Define publishers
        self.pub = rospy.Publisher('/re_front_barrier_detection/PublishPointCloud/output', PointCloud, queue_size=1)

        # Define subscribers
        self.cord = rospy.Subscriber('/nuc_yolov8n/output/segmentation', Barrier, self.coord_cb, queue_size=1, buff_size=2**24)
        rospy.spin()

    def coord_cb(self, data):

        x_coord = data.x_cord
        y_coord = data.y_cord
        msg_point_cloud = PointCloud()


        # coord = [Point32() for _ in range(len(x_coord))]
        # i = 0
        # for x, y in zip(x_coord, y_coord):
        #     coord[i].x = x
        #     coord[i].y = y
        #     coord[i].z = 0
        #     i+=1
        # coord = [Point32(x=x, y=y, z=0) for x, y in zip(x_coord, y_coord)]
        for x, y, in zip (x_coord, y_coord):
            point = Point32()
            point.x = x
            point.y = y
            point.z = 0
            msg_point_cloud.points.append(point)

        msg_point_cloud.header.frame_id = self.frame_
        msg_point_cloud.header.stamp = rospy.Time.now()

        print ("The msg_point_cloud is ", msg_point_cloud)

        self.pub.publish(msg_point_cloud)

        # coord_ = list((zip(x_coord,y_coord)))
        # coord = np.array(coord_, dtype="int32")
        # print("the coord is ", coord)

if __name__ == '__main__':
    try:
        upload()
        time.sleep(1)
    except rospy.ROSInterruptException:
        rospy.logerr('Could not start object segmentation uploader node.')
