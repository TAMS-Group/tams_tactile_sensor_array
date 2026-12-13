#!/usr/bin/env python3
"""Subscribes to the driver and marker topics and checks the decoded data.

Every TactileSensorArrayData message must equal one of the frames written by
fake_sensor_board.py for that sensor id (bit-exact 10-bit decoding), carry the
configured frame_id and size, and robotiq/tactile_data (visualize_markers.py)
must contain three 36-cube markers.  Prints a [check] summary line per sensor
and exits 0 on success.
"""
import os
import sys

import rospy
from visualization_msgs.msg import MarkerArray

from tams_tactile_sensor_array.msg import TactileSensorArrayData
import tactile_protocol as tp

FRAMES = {1: 's_model_finger_middle_link_3', 2: 's_model_finger_1_link_3',
          3: 's_model_finger_2_link_3'}


def main():
    rospy.init_node('demo_checker')
    n_frames = int(os.environ.get('DEMO_FRAMES', '200'))
    expected = {sid: {tuple(tp.taxel_values(sid, k)) for k in range(n_frames)} for sid in FRAMES}
    stats = {sid: {'msgs': 0, 'exact': 0, 'distinct': set(), 'meta_ok': 0} for sid in FRAMES}
    markers = {'msgs': 0, 'ok': 0}

    def on_data(msg, sid):
        s = stats[sid]
        s['msgs'] += 1
        data = tuple(msg.data)
        if data in expected[sid]:
            s['exact'] += 1
            s['distinct'].add(data)
        if (msg.sensor_id == sid and msg.header.frame_id == FRAMES[sid]
                and msg.sensor_data_width == tp.WIDTH and msg.sensor_data_height == tp.HEIGHT):
            s['meta_ok'] += 1

    def on_markers(msg):
        markers['msgs'] += 1
        if len(msg.markers) == 3 and all(len(m.colors) == 36 for m in msg.markers):
            markers['ok'] += 1

    for sid in FRAMES:
        rospy.Subscriber('/tactile_sensor_data/%d' % sid, TactileSensorArrayData, on_data, sid, queue_size=1000)
    rospy.Subscriber('/robotiq/tactile_data', MarkerArray, on_markers, queue_size=1000)

    deadline = rospy.Time.now() + rospy.Duration(float(os.environ.get('DEMO_TIMEOUT', '120')))
    while not rospy.is_shutdown() and not rospy.get_param('/fake_board/done', False):
        if rospy.Time.now() > deadline:
            print('[check] timeout waiting for the fake board')
            break
        rospy.sleep(0.2)
    rospy.sleep(1.5)

    ok = True
    for sid, s in stats.items():
        print('[check] sensor %d: %d msgs, %d bit-exact, %d distinct frames, %d with correct header/size'
              % (sid, s['msgs'], s['exact'], len(s['distinct']), s['meta_ok']))
        ok &= s['msgs'] >= 0.9 * n_frames and s['exact'] == s['msgs'] == s['meta_ok']
    print('[check] markers: %d MarkerArray msgs, %d with 3 x 36 cubes' % (markers['msgs'], markers['ok']))
    ok &= markers['msgs'] > 0 and markers['ok'] == markers['msgs']
    print('[check] driver ROS pipeline: %s' % ('PASS' if ok else 'FAIL'))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
