#!/usr/bin/env python3
"""Checks the ROS-free reader (tactile_sensor_array_standalone.py) on a pty."""
import importlib.util
import os
import sys
import threading
import time
import tty

import tactile_protocol as tp


def load_standalone(path):
    spec = importlib.util.spec_from_file_location('tactile_standalone', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    module = load_standalone(sys.argv[1])
    n = 20
    master, slave = os.openpty()
    tty.setraw(slave)
    config = {
        'use_bluetooth': False, 'serial_port': os.ttyname(slave), 'serial_baud': 115200,
        'sensors': [{'id': 1, 'width': 6, 'height': 6, 'value_size': 10, 'frame': 'f1'},
                    {'id': 2, 'width': 6, 'height': 6, 'value_size': 10, 'frame': 'f2'}],
    }

    def writer():
        # pyserial flushes the input buffer when it opens the port: give the
        # reader time to open it before streaming.
        time.sleep(1.0)
        os.write(master, b'\x00')
        for k in range(n):
            for sid in (1, 2):
                os.write(master, tp.pack_frame(sid, tp.taxel_values(sid, k)))

    thread = threading.Thread(target=writer, daemon=True)
    thread.start()
    reader = module.SensorReader(config)
    good = 0
    for k in range(n):
        for sid in (1, 2):
            got_id, data = reader.receive_one()
            good += int(got_id == sid and data == tp.taxel_values(sid, k))
    thread.join()
    ok = good == 2 * n
    print('[check] standalone reader: %d/%d frames bit-exact: %s' % (good, 2 * n, 'PASS' if ok else 'FAIL'))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
