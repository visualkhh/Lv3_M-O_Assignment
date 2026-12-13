#!/usr/bin/env python3
"""One raw frame from the Pi Camera v2 (IMX219) through V4L2 on the robot's Pi, without libcamera.

The ROS libcamera (ros-lyrical-libcamera 0.8) runs the Pi 4 IPA isolated (its signature does not verify) and that
path crashes ("A list of V4L2 controls requires a ControlInfoMap"); Ubuntu's libcamera has no vc4 IPA. The sensor
itself works through the unicam V4L2 node, so this sets the 1640x1232 2x2-binned full-sensor mode (the field of view
camera_ros would use with sensor_mode 1640:1232), sets exposure / gain with a few auto-exposure steps and saves the
Bayer frame (16-bit little endian, 10-bit values) plus a small JSON. Debayer on the PC (tools/camera_check_grab.py
--pi-raw does it).

  python3 pi_raw_capture.py /tmp/pi_raw      # on the Pi -> /tmp/pi_raw.bggr16, /tmp/pi_raw.json
"""
import fcntl
import json
import mmap
import os
import struct
import sys
import time

import numpy as np


def ioc(direction, nr, size):
    return (direction << 30) | (size << 16) | (ord('V') << 8) | nr


G_FMT, S_FMT = ioc(3, 4, 208), ioc(3, 5, 208)
REQBUFS, QUERYBUF, QBUF, DQBUF = ioc(3, 8, 20), ioc(3, 9, 88), ioc(3, 15, 88), ioc(3, 17, 88)
STREAMON, STREAMOFF = ioc(1, 18, 4), ioc(1, 19, 4)
S_CTRL, G_CTRL = ioc(3, 28, 8), ioc(3, 27, 8)
CID_EXPOSURE, CID_ANALOGUE_GAIN = 0x00980911, 0x009e0903
CAPTURE, MMAP = 1, 1


def fourcc(s):
    return struct.unpack('<I', s.encode())[0]


def find(name):
    for d in sorted(os.listdir('/sys/class/video4linux')):
        if open(f'/sys/class/video4linux/{d}/name').read().strip().startswith(name):
            return '/dev/' + d
    raise SystemExit(f'no {name} device')


def ctrl(fd, cid, value=None):
    buf = bytearray(struct.pack('<Ii', cid, 0 if value is None else value))
    fcntl.ioctl(fd, S_CTRL if value is not None else G_CTRL, buf)
    return struct.unpack('<Ii', buf)[1]


def grab(video, sensor, exposure, gain, frames=4):
    ctrl(sensor, CID_EXPOSURE, exposure); ctrl(sensor, CID_ANALOGUE_GAIN, gain)
    req = bytearray(struct.pack('<IIIIB3x', 3, CAPTURE, MMAP, 0, 0))
    fcntl.ioctl(video, REQBUFS, req)
    maps = []
    for i in range(3):
        b = bytearray(88); struct.pack_into('<II', b, 0, i, CAPTURE); struct.pack_into('<I', b, 60, MMAP)
        fcntl.ioctl(video, QUERYBUF, b)
        offset, length = struct.unpack_from('<I', b, 64)[0], struct.unpack_from('<I', b, 72)[0]
        maps.append(mmap.mmap(video, length, mmap.MAP_SHARED, mmap.PROT_READ, offset=offset))
        fcntl.ioctl(video, QBUF, b)
    fcntl.ioctl(video, STREAMON, struct.pack('<i', CAPTURE))
    data = None
    for _ in range(frames):                                 # first frames still carry the old exposure
        b = bytearray(88); struct.pack_into('<I', b, 4, CAPTURE); struct.pack_into('<I', b, 60, MMAP)
        fcntl.ioctl(video, DQBUF, b)
        i, used = struct.unpack_from('<I', b, 0)[0], struct.unpack_from('<I', b, 8)[0]
        data = bytes(maps[i][:used])
        fcntl.ioctl(video, QBUF, b)
    fcntl.ioctl(video, STREAMOFF, struct.pack('<i', CAPTURE))
    for m in maps:
        m.close()
    fcntl.ioctl(video, REQBUFS, bytearray(struct.pack('<IIIIB3x', 0, CAPTURE, MMAP, 0, 0)))
    return data


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/pi_raw'
    video = os.open(find('unicam-image'), os.O_RDWR)
    sensor = os.open('/dev/' + next(d for d in sorted(os.listdir('/sys/class/video4linux'))
                                   if open(f'/sys/class/video4linux/{d}/name').read().startswith('imx219')), os.O_RDWR)
    f = bytearray(208); struct.pack_into('<I', f, 0, CAPTURE)
    struct.pack_into('<III', f, 8, 1640, 1232, fourcc('BG10'))   # unpacked 16-bit BGGR
    fcntl.ioctl(video, S_FMT, f)
    w, h, pix, field, bpl, size = struct.unpack_from('<IIIIII', f, 8)
    print('format', w, h, struct.pack('<I', pix).decode(), 'bytesperline', bpl, 'size', size, flush=True)
    if pix != fourcc('BG10'):
        print('WARNING: driver chose', struct.pack('<I', pix).decode())
    exposure, gain = 1000, 100
    for step in range(6):                                   # aim the mean at ~ 25 % of full scale
        raw = np.frombuffer(grab(video, sensor, exposure, gain), '<u2')[:bpl//2*h].reshape(h, bpl//2)[:, :w]
        mean = float(raw.mean())
        print(f'exposure {exposure} gain {gain} mean {mean:.0f}', flush=True)
        if 180 < mean < 340:
            break
        scale = 256/max(mean - 64, 4)                       # 64 = imx219 black level (10-bit)
        want = exposure*gain*scale
        exposure = int(min(max(want/gain, 20), 1700))
        gain = int(min(max(want/exposure, 0), 232))
    raw.astype('<u2').tofile(out + '.bggr16')
    json.dump(dict(width=w, height=h, pattern='BGGR', black=64, exposure=exposure, gain=gain,
                   time=time.time()), open(out + '.json', 'w'))
    print('saved', out + '.bggr16')


if __name__ == '__main__':
    main()
