"""Synthetic frames in the wire format read by tams_tactile_sensor_array.

The driver (src/tams_tactile_sensor_array/tactile_sensor_array.py) expects, per
measurement: one byte with the sensor id, width*height taxel values packed as
10-bit unsigned integers (MSB first, read with bitstring 'uint:10'), padded to
ceil(1.25 * width * height) bytes, and a terminating 0x00 byte.  Before the
first frame it discards bytes up to and including a 0x00 byte.

Values follow the convention of the evaluation scripts: an unloaded taxel
reads high (~1023) and the reading drops with pressure (load = 1024 - value).
"""
import math

WIDTH = 6
HEIGHT = 6
HOTSPOT = {1: 14, 2: 21, 3: 8}  # taxel index pressed hardest per sensor id


def request_size(width=WIDTH, height=HEIGHT):
    """Bytes after the id byte, exactly as computed by the driver."""
    return int(math.ceil(5 / 4 * width * height) + 1)


def force_at(frame_index):
    """Synthetic normal force in newtons (0.5 .. 9.5 N)."""
    return 5.0 + 4.5 * math.sin(frame_index * 2.0 * math.pi / 50.0)


def taxel_values(sensor_id, frame_index, width=WIDTH, height=HEIGHT):
    """Raw 10-bit readings: a Gaussian pressure blob centred on the hotspot."""
    force = force_at(frame_index)
    centre = HOTSPOT.get(sensor_id, 0)
    cx, cy = centre % width, centre // width
    values = []
    for idx in range(width * height):
        x, y = idx % width, idx // width
        load = force * 90.0 * math.exp(-((x - cx) ** 2 + (y - cy) ** 2) / 2.0)
        values.append(max(0, min(1023, int(round(1023 - load)))))
    return values


def pack_frame(sensor_id, values, width=WIDTH, height=HEIGHT):
    """id byte + 10-bit MSB-first payload + 0x00 terminator."""
    nbytes = request_size(width, height) - 1
    bits = 0
    for v in values:
        bits = (bits << 10) | (v & 0x3FF)
    bits <<= nbytes * 8 - 10 * len(values)
    return bytes([sensor_id]) + bits.to_bytes(nbytes, 'big') + b'\x00'
