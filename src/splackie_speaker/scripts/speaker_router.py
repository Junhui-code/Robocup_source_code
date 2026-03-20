#!/usr/bin/env python
# -*- coding: utf-8 -*-
import rospy
from std_msgs.msg import String, Bool
from aricc_vision_msgs.msg import ObjectArray

def norm_objlist(s):
    # normalize comma/space/semicolon-list to sorted, unique, lowercase
    if not s:
        return tuple()
    tmp = s.replace(';', ',').replace(' ', ',')
    parts = [p.strip().lower() for p in tmp.split(',') if p.strip()]
    return tuple(sorted(set(parts)))

class Router(object):
    def __init__(self):
        # OUT topics (what speaker_node subscribes to)
        self.pub_detecting = rospy.Publisher('/vision/detecting', String, queue_size=1, latch=True)
        self.pub_empty     = rospy.Publisher('/vision/empty_space', Bool,   queue_size=1, latch=True)
        self.pub_pick      = rospy.Publisher('/arm/pick/start',     String, queue_size=1, latch=True)
        self.pub_place     = rospy.Publisher('/arm/place/start',    String, queue_size=1, latch=True)
        self.pub_end_str   = rospy.Publisher('/task/end',           String, queue_size=1, latch=True)
        self.pub_end_bool  = rospy.Publisher('/task/end_bool',      Bool,   queue_size=1, latch=True)

        # IN params (your real topics)
        self.vision_obj_topic  = rospy.get_param('~vision_detecting_topic',
            '/re_dl_detection/YOLOv8RotateObjectDetection/dl_output')
        self.empty_src_topic   = rospy.get_param('~empty_space_source',
            '/re_dl_detection/YOLOv8RotateEmptySpaceDetection/dl_output')

        self.pick_src_topic    = rospy.get_param('~pick_start_topic',  '/pick_object/state')
        self.place_src_topic   = rospy.get_param('~place_start_topic', '/place_object/state')

        self.end_str_topic     = rospy.get_param('~task_end_str_topic',  '/task/end')
        self.end_bool_topic    = rospy.get_param('~task_end_bool_topic', '/task/end_bool')

        # Change tracking
        self.last_detecting_set = tuple()
        self.last_empty         = None
        self.last_pick          = None
        self.last_place         = None
        self.last_end_str       = None
        self.last_end_bool      = None

        # Subscribers
        rospy.Subscriber(self.vision_obj_topic, ObjectArray, self.cb_detecting)
        rospy.Subscriber(self.empty_src_topic,  ObjectArray, self.cb_empty_obj)

        rospy.Subscriber(self.pick_src_topic,   String,      self.cb_pick)
        rospy.Subscriber(self.place_src_topic,  String,      self.cb_place)

        rospy.Subscriber(self.end_str_topic,    String,      self.cb_end_str)
        rospy.Subscriber(self.end_bool_topic,   Bool,        self.cb_end_bool)

        rospy.loginfo('speaker_router: listening to vision=%s empty=%s pick=%s place=%s end(str)=%s end(bool)=%s',
                      self.vision_obj_topic, self.empty_src_topic, self.pick_src_topic, self.place_src_topic,
                      self.end_str_topic, self.end_bool_topic)

    # -------- Vision: objects -> /vision/detecting (String once per change)
    def cb_detecting(self, msg):
        try:
            names = [getattr(o, 'name', '') for o in getattr(msg, 'objects', [])]
            names = [n for n in names if n]
        except Exception:
            names = []
        sset = norm_objlist(','.join(names))
        if sset != self.last_detecting_set:
            self.last_detecting_set = sset
            if sset:
                self.pub_detecting.publish(String(data=','.join(sset)))

    # -------- Empty space: objectarray -> Bool (edge only)
    def cb_empty_obj(self, msg):
        # Your pipeline: treat "any object present" as empty space event
        try:
            present = len(getattr(msg, 'objects', [])) > 0
        except Exception:
            present = False
        if present != self.last_empty:
            self.last_empty = present
            self.pub_empty.publish(Bool(data=present))

    # -------- Arm: only on change
    def cb_pick(self, msg):
        v = (msg.data or '').strip()
        if v and v != self.last_pick:
            self.last_pick = v
            self.pub_pick.publish(String(data=v))

    def cb_place(self, msg):
        v = (msg.data or '').strip()
        if v and v != self.last_place:
            self.last_place = v
            self.pub_place.publish(String(data=v))

    # -------- Task end: pass through but de-dupe
    def cb_end_str(self, msg):
        v = (msg.data or '').strip()
        if v != self.last_end_str:
            self.last_end_str = v
            self.pub_end_str.publish(String(data=v))

    def cb_end_bool(self, msg):
        v = bool(msg.data)
        if v != self.last_end_bool:
            self.last_end_bool = v
            self.pub_end_bool.publish(Bool(data=v))

def main():
    rospy.init_node('speaker_router')
    Router()
    rospy.spin()

if __name__ == '__main__':
    main()
