#!/usr/bin/env python
# -*- coding: utf-8 -*-
import os
import time
import threading
import subprocess
import collections

import rospy
from std_msgs.msg import String, Bool
from splackie_speaker.msg import SpeakerState

# CATEGORY_DETECT = 'detect'
# CATEGORY_EMPTY  = 'empty'
# CATEGORY_PICK   = 'pick'
# CATEGORY_PLACE  = 'place'
# CATEGORY_NAV    = 'nav'
# CATEGORY_END    = 'end'

class SpeakerNode(object):
    def __init__(self):
        self.audio_dir = rospy.get_param('~audio_dir', os.path.expanduser('~/voice_prompts'))
        self.player    = rospy.get_param('~player', 'mpg123')  # or 'paplay' for WAV
        self.queue_max    = rospy.get_param('queue_max', '20')

        # Cooldowns (seconds) by category
        # self.cooldown  = {
        #     CATEGORY_DETECT: rospy.get_param('~cooldown_detect', 3.0),
        #     CATEGORY_EMPTY : rospy.get_param('~cooldown_empty',  3.0),
        #     CATEGORY_PICK  : rospy.get_param('~cooldown_pick',   2.0),
        #     CATEGORY_PLACE : rospy.get_param('~cooldown_place',  2.0),
        #     CATEGORY_NAV   : rospy.get_param('~cooldown_nav',    2.0),
        #     CATEGORY_END   : rospy.get_param('~cooldown_end',    2.0),
        # }

        # Topics (these are the simple topics the router publishes)
        # self.sub_detect = rospy.Subscriber(rospy.get_param('~vision_detecting_topic', '/vision/detecting'),
        #                                    String, self.cb_detecting, queue_size=10)
        # self.sub_empty  = rospy.Subscriber(rospy.get_param('~empty_space_topic', '/vision/empty_space'),
        #                                    Bool,   self.cb_empty,     queue_size=10)
        # self.sub_pick   = rospy.Subscriber(rospy.get_param('~pick_start_topic', '/arm/pick/start'),
        #                                    String, self.cb_pick,      queue_size=10)
        # self.sub_place  = rospy.Subscriber(rospy.get_param('~place_start_topic', '/arm/place/start'),
        #                                    String, self.cb_place,     queue_size=10)
        # self.sub_end_s  = rospy.Subscriber(rospy.get_param('~task_end_str_topic', '/task/end'),
        #                                    String, self.cb_end_str,   queue_size=10)
        # self.sub_end_b  = rospy.Subscriber(rospy.get_param('~task_end_bool_topic', '/task/end_bool'),
        #                                    Bool,   self.cb_end_bool,  queue_size=10)
        # self.sub_nav    = rospy.Subscriber(rospy.get_param('~nav_status_str_topic', '/nav/status_str'),
        #                                    String, self.cb_nav,       queue_size=10)

        self.sub_state = rospy.Subscriber('speaker/state', SpeakerState, self.cb_state, queue_size=10)

        # Coalescing queue: {category: latest_payload}; a worker drains it respecting cooldowns
        self._pending = []
        self._last_play = collections.defaultdict(lambda: 0.0)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._worker = threading.Thread(target=self._run)
        self._worker.daemon = True
        self._worker.start()

        rospy.loginfo('speaker_player ready. audio_dir=%s player=%s', self.audio_dir, self.player)

        # New part
        self._last_audio = []
        self.action_messages = {
            'picking': 'Picking: ',
            'placing': 'Placing: ',
            'detecting': 'Detecting: ',
            'taskended': 'Task ended',
            'detecting_empty_space': 'Detecting empty space',
            'moving_to': 'Moving to: ',
        }
        self.location_names = [
            'ws01',
            'ws02',
            'ws03',
            'ws04',
            'ws05',
            'ws06',
            'ws07',
            'ws08',
            'ws09',
            'ws10',
            'ws11',
            'ws12',
            'ws13',
            'sh01',
            'pp01',
            'rt01',
            'exit',
        ]


    # ------------ Callbacks (just schedule) ------------
    # def cb_detecting(self, msg):
    #     # msg.data like "m20,f20_20g"
    #     items = [p for p in (msg.data or '').replace(';', ',').replace(' ', ',').split(',') if p]
    #     parts = [self._audio_path('objects', '%s.mp3' % p.lower()) for p in items]
    #     if parts:
    #         self._schedule(CATEGORY_DETECT, [self._audio_path('stems', 'detecting.mp3')] + parts)

    # def cb_empty(self, msg):
    #     if bool(msg.data):
    #         self._schedule(CATEGORY_EMPTY, [self._audio_path('stems', 'detecting_empty_space.mp3')])

    # def cb_pick(self, msg):
    #     category_list = ["picking", "placing", "detecting"]
    #     obj = (msg.data or '').strip().lower()
    #     if obj in category_list:
    #         self._schedule(CATEGORY_PICK, self._audio_path('stems', 'picking.mp3'))
    #     else:
    #         self._schedule(self._audio_path('objects', '%s.mp3' % obj))

    # def cb_place(self, msg):
    #     obj = (msg.data or '').strip().lower()
    #     if obj:
    #         self._schedule(CATEGORY_PLACE, [self._audio_path('stems', 'placing.mp3'),
    #                                         self._audio_path('objects', '%s.mp3' % obj)])

    # def cb_end_str(self, msg):
    #     v = (msg.data or '').strip().lower()
    #     if v:
    #         self._schedule(CATEGORY_END, [self._audio_path('stems', 'task_end.mp3')])

    # def cb_end_bool(self, msg):
    #     if bool(msg.data):
    #         self._schedule(CATEGORY_END, [self._audio_path('stems', 'task_end.mp3')])

    # def cb_nav(self, msg):
    #     v = (msg.data or '').strip().lower()
    #     if v in ('going to rtt', 'going to ppt', 'going to shelf'):
    #         fname = v.replace(' ', '_') + '.mp3'  # going_to_rtt.mp3 etc.
    #         self._schedule(CATEGORY_NAV, [self._audio_path('nav', fname)])

    def cb_state(self, msg):
        # message comes in
        #   string action
        #   string[] objects
        action = (msg.action or '').strip().lower()
        objects = [o.strip().lower() for o in msg.objects] if msg.objects else []

        # log information about the message it received
        act = self.action_messages.get(action)
        if act:
            rospy.loginfo(act)

        for x in objects:
            rospy.loginfo(x)

        
        clips = []
        # check for empty action or clips
        if action:
            clips.append(self._audio_path('stems', '%s.mp3' % action))
        if objects:
            if objects[0] in self.location_names:
                clips += [self._audio_path('nav', '%s.mp3' % obj) for obj in objects]
            else:  
                clips += [self._audio_path('objects', '%s.mp3' % obj) for obj in objects]

        if clips:
            self._schedule(clips)
        else:
            rospy.logwarn("No valid audio to play! Check for any typos!")



    # ------------ Scheduler & worker ------------
    def _audio_path(self, sub, name):
        return os.path.join(self.audio_dir, sub, name)

    def _schedule(self, clip_list):
        with self._lock:
            if len(self._pending) > self.queue_max:
                rospy.logwarn("Audio queue overloaded, deleting old audios")
                self._pending = self._pending[-10:]

            # Coalesce: only keep the latest for a category
            rospy.loginfo("Scheduled audio: ")
            for clip in clip_list:
                rospy.loginfo(" - %s", clip)
            self._pending.append(clip_list) # Can have 2 audio for picking and placing

    def _run(self):
        # Round-robin categories; respect cooldowns
        #order = [CATEGORY_END, CATEGORY_PICK, CATEGORY_PLACE, CATEGORY_NAV, CATEGORY_DETECT, CATEGORY_EMPTY]
        while not self._stop.is_set() and not rospy.is_shutdown(): # while the program is alive
            fired = False
            with self._lock: # locks thread (automatically unlocks)
                if not self._pending:
                    time.sleep(0.05)
                    continue

                # Skips if it is trying to play the same audio
                if self._pending[0] == self._last_audio: 
                    rospy.loginfo("Skipping audio")
                    self._pending.pop(0)
                    continue

                self._last_audio = self._pending[0] 
                clips = self._pending.pop(0)
                fired = True
                self._play_seq(clips)
                
            if not fired:
                time.sleep(0.05)

    def _play_seq(self, clips):
        for path in clips:
            if not os.path.isfile(path):
                rospy.logwarn('Audio missing: %s', path)
                continue
            self._play(path)

    def _play(self, path):
        if self.player == 'mpg123':
            cmd = ['mpg123', '-q', path]   # -q: quiet, blocks until finished
        elif self.player == 'paplay':
            cmd = ['paplay', path]
        else:
            cmd = [self.player, path]
        try:
            subprocess.call(cmd)
        except Exception as e:
            rospy.logwarn('playback failed: %s [%s]', e, cmd)

    def shutdown(self):
        self._stop.set()
        try:
            self._worker.join(1.0)
        except Exception:
            pass

def main():
    rospy.init_node('splackie_player')
    n = SpeakerNode()
    rospy.on_shutdown(n.shutdown)
    rospy.spin()

if __name__ == '__main__':
    main()