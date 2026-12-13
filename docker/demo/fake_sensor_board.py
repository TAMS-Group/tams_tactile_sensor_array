#!/usr/bin/env python3
"""Emulates the tactile sensor main controller on a pseudo-terminal.

Creates a pty, links it as $DEMO_OUT/ttyTACTILE, waits until the driver node
advertises its topics (the serial port is open by then), writes one sync byte
and then DEMO_FRAMES rounds of frames for sensors 1..3 (plus one frame of an
unconfigured sensor id, which the driver must skip), and publishes a matching
synthetic force on /wireless_ft/wrench_3 (as the F/T sensor in the paper's
calibration experiment).  Sets /fake_board/done when finished.
"""
import os
import tty

import rospy
from geometry_msgs.msg import WrenchStamped

import tactile_protocol as tp


def main():
    rospy.init_node('fake_sensor_board')
    out_dir = os.environ['DEMO_OUT']
    frames = int(os.environ.get('DEMO_FRAMES', '200'))
    rate_hz = float(os.environ.get('DEMO_RATE', '50'))

    master, slave = os.openpty()
    tty.setraw(slave)
    link = os.path.join(out_dir, 'ttyTACTILE')
    if os.path.lexists(link):
        os.remove(link)
    os.symlink(os.ttyname(slave), link)
    rospy.loginfo('[board] pty %s -> %s', link, os.ttyname(slave))

    wrench_pub = rospy.Publisher('/wireless_ft/wrench_3', WrenchStamped, queue_size=10)
    rospy.set_param('/fake_board/done', False)

    topic = '/tactile_sensor_data/1'
    while not rospy.is_shutdown():
        if any(name == topic for name, _ in rospy.get_published_topics()):
            break
        rospy.sleep(0.2)
    rospy.sleep(1.0)  # let rosbag/checker subscribe

    os.write(master, b'\x00')  # sync byte consumed by wait_until_end()
    # A frame from a sensor id that is not configured; payload without 0x00
    # bytes so that the driver re-synchronises on the terminator.
    os.write(master, bytes([7]) + b'\xff' * 45 + b'\x00')

    rate = rospy.Rate(rate_hz)
    for k in range(frames):
        if rospy.is_shutdown():
            break
        msg = WrenchStamped()
        msg.header.stamp = rospy.Time.now()
        msg.wrench.force.z = -tp.force_at(k)
        wrench_pub.publish(msg)
        for sensor_id in (1, 2, 3):
            os.write(master, tp.pack_frame(sensor_id, tp.taxel_values(sensor_id, k)))
        rate.sleep()
    rospy.loginfo('[board] wrote %d frames per sensor', frames)
    rospy.set_param('/fake_board/done', True)
    # Keep the pty open until shutdown: closing it makes the driver's
    # serial.read() raise SerialException (device disconnected).
    rospy.spin()
    os.close(master)
    os.close(slave)


if __name__ == '__main__':
    main()
