#!/usr/bin/env python3
"""ROS 2 driver for the Pi Camera v2 (IMX219) on the robot's Raspberry Pi 4, straight from V4L2 (no libcamera).

Why: camera_ros needs libcamera; the ROS build (ros-lyrical-libcamera 0.8) runs the Pi 4 (vc4) IPA isolated because
its signature does not verify, and that path crashes ("A list of V4L2 controls requires a ControlInfoMap"); Ubuntu's
libcamera 0.7 ships no vc4 IPA. The unicam V4L2 node itself works, so this node does the small ISP job in numpy /
OpenCV: 1640x1232 2x2-binned full-sensor mode (same field of view as camera_ros sensor_mode 1640:1232) -> every other
Bayer quad, top 8 of 10 bits -> linear resize to the output size -> black level, grey-world white balance, colour matrix and gamma from the
libcamera imx219 tuning file -> JPEG. Exposure and analogue gain follow the image brightness (simple AE).

Topics (node name pi_camera):
  /pi_camera/image_raw/compressed  sensor_msgs/CompressedImage (JPEG)
  /pi_camera/image_raw             sensor_msgs/Image rgb8, only while someone subscribes (360 KB a frame at 400x300)
  /pi_camera/camera_info           nominal Pi Camera v2 intrinsics for the output size (fx 331.0 at 400x300)

  source /opt/ros/lyrical/setup.bash   # + ROS_DOMAIN_ID 51 and the Fast DDS peer file on the Pi
  python3 pi_camera_node.py [--width 400 --height 300 --fps 30 --jpeg-quality 80]
"""
import argparse
import fcntl
import glob
import json
import mmap
import os
import struct
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

SENSOR_W, SENSOR_H = 1640, 1232       # 2x2 binned full sensor (3280x2464)
FOCAL_BINNED = 3.04e-3/2.24e-6        # 3.04 mm lens, 1.12 um pixels x2 binning = 1357.1 px
PIXEL_RATE, LINE_LENGTH = 182.4e6, 3448   # imx219 kernel driver (rows take LINE_LENGTH / PIXEL_RATE)
BLACK, WHITE = 16, 255                # top 8 of the 10 bits (black level 64 >> 2)
TUNING = '/opt/ros/lyrical/share/libcamera/ipa/rpi/vc4/imx219.json'


def ioc(direction, nr, size):
    return (direction << 30) | (size << 16) | (ord('V') << 8) | nr


S_FMT = ioc(3, 5, 208)
REQBUFS, QUERYBUF, QBUF, DQBUF = ioc(3, 8, 20), ioc(3, 9, 88), ioc(3, 15, 88), ioc(3, 17, 88)
STREAMON, STREAMOFF = ioc(1, 18, 4), ioc(1, 19, 4)
S_CTRL, G_CTRL = ioc(3, 28, 8), ioc(3, 27, 8)
CID_EXPOSURE, CID_ANALOGUE_GAIN, CID_VBLANK = 0x00980911, 0x009e0903, 0x009e0901
CID_HFLIP, CID_VFLIP = 0x00980914, 0x00980915
SUBDEV_G_FMT, SUBDEV_S_FMT = ioc(3, 4, 88), ioc(3, 5, 88)
MBUS_SBGGR10 = 0x3007                 # MEDIA_BUS_FMT_SBGGR10_1X10: what the imx219 sends with both flips on
CAPTURE, MMAP, NBUF = 1, 1, 4


def device(prefix):
    for path in sorted(glob.glob('/sys/class/video4linux/*')):
        if open(path + '/name').read().startswith(prefix):
            return '/dev/' + os.path.basename(path)
    raise SystemExit(f'no V4L2 device named {prefix}*: is the camera connected (dtoverlay=imx219)?')


def ctrl(fd, cid, value=None):
    buf = bytearray(struct.pack('<Ii', cid, 0 if value is None else int(value)))
    fcntl.ioctl(fd, S_CTRL if value is not None else G_CTRL, buf)
    return struct.unpack('<Ii', buf)[1]


def tuning(ct):
    """(3x3 colour matrix nearest to colour temperature ct, gamma LUT 4096 -> uint8) from the libcamera tuning file."""
    try:
        algs = {list(a)[0]: a[list(a)[0]] for a in json.load(open(TUNING))['algorithms']}
        ccm = min(algs['rpi.ccm']['ccms'], key=lambda c: abs(c['ct'] - ct))['ccm']
        g = algs['rpi.contrast']['gamma_curve']
        xs, ys = np.array(g[0::2], float), np.array(g[1::2], float)
    except (OSError, KeyError, ValueError):
        ccm, xs, ys = np.eye(3).ravel(), np.linspace(0, 65535, 64), 65535*np.linspace(0, 1, 64)**(1/2.2)
    lut = np.interp(np.arange(4096)*16., xs, ys)/65535*255
    return np.array(ccm, np.float32).reshape(3, 3), np.clip(lut + .5, 0, 255).astype(np.uint8)


class Capture:
    def __init__(self, fps):
        self.video = os.open(device('unicam-image'), os.O_RDWR)
        self.sensor = os.open(device('imx219'), os.O_RDWR)
        # After a reboot the sensor is back at its default (3280x2464, no flips -> RGGB) and unicam refuses STREAMON
        # with EINVAL (2026-12-09): the frames this node was tuned with (camera checks, URDF mount) came with both
        # flips on (BGGR, the 180 deg mount as libcamera sets it) in the 1640x1232 binned mode, so set that here.
        ctrl(self.sensor, CID_HFLIP, 1)
        ctrl(self.sensor, CID_VFLIP, 1)
        sf = bytearray(88)
        struct.pack_into('<IIIIII', sf, 0, 1, 0, SENSOR_W, SENSOR_H, MBUS_SBGGR10, 1)   # ACTIVE, pad 0, field NONE
        fcntl.ioctl(self.sensor, SUBDEV_S_FMT, sf)
        sw, sh, code = struct.unpack_from('<III', sf, 8)
        if (sw, sh, code) != (SENSOR_W, SENSOR_H, MBUS_SBGGR10):
            raise SystemExit(f'imx219 refused {SENSOR_W}x{SENSOR_H} SBGGR10 (got {sw}x{sh} {code:#x})')
        f = bytearray(208); struct.pack_into('<I', f, 0, CAPTURE)
        # pBAA: CSI-2 packed 10-bit BGGR, 4 pixels in 5 bytes (bytes 0-3 = the top 8 bits, byte 4 = the low bits)
        struct.pack_into('<III', f, 8, SENSOR_W, SENSOR_H, struct.unpack('<I', b'pBAA')[0])
        fcntl.ioctl(self.video, S_FMT, f)
        w, h, pix, _, self.bpl = struct.unpack_from('<IIIII', f, 8)
        if (w, h, pix) != (SENSOR_W, SENSOR_H, struct.unpack('<I', b'pBAA')[0]):
            raise SystemExit(f'unicam refused 1640x1232 pBAA (got {w}x{h} {struct.pack("<I", pix)})')
        lines = round(PIXEL_RATE/(LINE_LENGTH*fps))
        ctrl(self.sensor, CID_VBLANK, max(lines - SENSOR_H, 32))
        self.max_exposure = SENSOR_H + ctrl(self.sensor, CID_VBLANK) - 4
        fcntl.ioctl(self.video, REQBUFS, bytearray(struct.pack('<IIIIB3x', NBUF, CAPTURE, MMAP, 0, 0)))
        self.maps = []
        for i in range(NBUF):
            b = self._buf(i)
            fcntl.ioctl(self.video, QUERYBUF, b)
            offset, length = struct.unpack_from('<I', b, 64)[0], struct.unpack_from('<I', b, 72)[0]
            self.maps.append(mmap.mmap(self.video, length, mmap.MAP_SHARED, mmap.PROT_READ, offset=offset))
            fcntl.ioctl(self.video, QBUF, b)
        fcntl.ioctl(self.video, STREAMON, struct.pack('<i', CAPTURE))

    @staticmethod
    def _buf(index=0):
        b = bytearray(88)
        struct.pack_into('<II', b, 0, index, CAPTURE); struct.pack_into('<I', b, 60, MMAP)
        return b

    def read(self, process):
        """Dequeue one frame, run process(raw uint16 HxW view) while the buffer is held, requeue it."""
        b = self._buf()
        fcntl.ioctl(self.video, DQBUF, b)
        i = struct.unpack_from('<I', b, 0)[0]
        try:
            raw = np.frombuffer(self.maps[i], np.uint8, count=self.bpl*SENSOR_H).reshape(SENSOR_H, self.bpl)
            return process(raw[:, :SENSOR_W*5//4])
        finally:
            fcntl.ioctl(self.video, QBUF, b)

    def set_exposure(self, lines, gain_code):
        ctrl(self.sensor, CID_EXPOSURE, int(np.clip(lines, 4, self.max_exposure)))
        ctrl(self.sensor, CID_ANALOGUE_GAIN, int(np.clip(gain_code, 0, 232)))

    def close(self):
        try:
            fcntl.ioctl(self.video, STREAMOFF, struct.pack('<i', CAPTURE))
        finally:
            os.close(self.video); os.close(self.sensor)


class PiCamera(Node):
    def __init__(self, args):
        super().__init__('pi_camera')
        self.args = args
        self.size = (args.width, args.height)
        self.ccm, self.lut = tuning(args.colour_temperature)
        self.wb = np.array([1.6, 1., 1.6], np.float32)     # R, G, B gains (grey world, smoothed)
        self.exposure, self.gain_code = 1000., 100.
        self.cam = Capture(args.fps)
        self.cam.set_exposure(self.exposure, self.gain_code)
        self.pub_jpeg = self.create_publisher(CompressedImage, 'pi_camera/image_raw/compressed', qos_profile_sensor_data)
        self.pub_raw = self.create_publisher(Image, 'pi_camera/image_raw', qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, 'pi_camera/camera_info', qos_profile_sensor_data)
        w, h = self.size
        fx, fy = FOCAL_BINNED*w/SENSOR_W, FOCAL_BINNED*h/SENSOR_H
        self.info = CameraInfo(width=w, height=h, distortion_model='plumb_bob', d=[0.]*5,
                               k=[fx, 0., w/2, 0., fy, h/2, 0., 0., 1.], r=[1., 0., 0., 0., 1., 0., 0., 0., 1.],
                               p=[fx, 0., w/2, 0., 0., fy, h/2, 0., 0., 0., 1., 0.])
        self.frames, self.t_log, self.busy = 0, time.time(), 0.
        self.get_logger().info(f'Pi camera {w}x{h} @ {args.fps} fps (fx {fx:.1f}), max exposure {self.cam.max_exposure} lines')

    def develop(self, raw):
        """Packed Bayer BGGR 1640x1232 -> RGB uint8 (h, w, 3) at the output size, linear, top 8 bits, black included.

        The DMA buffer is uncached: copy only the even Bayer quad rows (rows 4k, 4k+1: a quarter of the 2.5 MB) and
        keep every other quad column (bytes 5k, 5k+1 = pixels 4k, 4k+1). 410x308 quads span the whole sensor, so the
        field of view is unchanged; one linear resize brings them to the output size."""
        w, h = self.size
        even = np.array(raw[0::4]).reshape(SENSOR_H//4, SENSOR_W//4, 5)       # B G1 . . | lows
        odd = np.array(raw[1::4]).reshape(SENSOR_H//4, SENSOR_W//4, 5)        # G2 R . . | lows
        img = np.empty((SENSOR_H//4, SENSOR_W//4, 3), np.uint8)
        img[..., 0] = odd[..., 1]
        img[..., 1] = cv2.addWeighted(even[..., 1], .5, odd[..., 0], .5, 0)
        img[..., 2] = even[..., 0]
        return cv2.resize(img, (w, h), interpolation=cv2.INTER_LINEAR)

    def step(self):
        t0 = time.time()
        img = self.cam.read(self.develop)
        stamp = self.get_clock().now().to_msg()
        scale = 1./(WHITE - BLACK)
        small = img[::4, ::4].astype(np.float32)
        r, g, b = small[..., 0], small[..., 1], small[..., 2]
        # auto exposure on the green mean (linear), aim args.ae_target; exposure first, then analogue gain
        mean = float((g.mean() - BLACK)*scale)
        if self.frames % 2 == 0:
            total = self.exposure*256/(256 - self.gain_code)
            want = total*np.clip(self.args.ae_target/max(mean, 1e-4), .5, 2.)**.6
            self.exposure = min(want, self.cam.max_exposure)
            gain = max(want/self.exposure, 1.)
            self.gain_code = min(256 - 256/gain, 232)
            self.cam.set_exposure(self.exposure, self.gain_code)
        # grey-pixel white balance (every 4th pixel, `small`): mid-bright, unclipped and near-grey under the current gains, so
        # coloured lamps, tape and items do not pull it
        rs, gs, bs = r - BLACK, g - BLACK, b - BLACK
        top = np.maximum(np.maximum(rs, gs), bs)
        wr, wb_ = rs*self.wb[0], bs*self.wb[2]
        ok = ((top < .9*(WHITE - BLACK)) & (gs > .02*(WHITE - BLACK))
              & (np.abs(wr - gs) < .25*gs) & (np.abs(wb_ - gs) < .25*gs))
        if ok.sum() > 100:
            mr, mg, mb = rs[ok].mean(), gs[ok].mean(), bs[ok].mean()
            target = np.array([mg/max(mr, 1e-3), 1., mg/max(mb, 1e-3)], np.float32)
            self.wb += .1*(np.clip(target, .5, 4.) - self.wb)
        # black level, white balance, colour matrix and scale to the 12-bit gamma LUT index in one 3x4 transform
        m = (4095*scale*self.ccm*self.wb[None, :]).astype(np.float32)
        m34 = np.concatenate([m, -(m @ np.full(3, BLACK, np.float32))[:, None]], 1)
        lin = cv2.transform(img.astype(np.float32), m34)
        q = np.clip(lin, 0, 4095).astype(np.uint16)
        q[img.max(2) > BLACK + .95*(WHITE - BLACK)] = 4095  # blown highlights white, not tinted by the gains
        out = self.lut[q]                                    # gamma -> uint8 RGB
        ok, jpg = cv2.imencode('.jpg', out[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, self.args.jpeg_quality])
        msg = CompressedImage(format='rgb8; jpeg compressed bgr8', data=jpg.tobytes())
        msg.header.stamp, msg.header.frame_id = stamp, self.args.frame_id
        self.pub_jpeg.publish(msg)
        if self.pub_raw.get_subscription_count():
            img = Image(height=out.shape[0], width=out.shape[1], encoding='rgb8', step=out.shape[1]*3, data=out.tobytes())
            img.header = msg.header
            self.pub_raw.publish(img)
        self.info.header = msg.header
        self.pub_info.publish(self.info)
        self.frames += 1
        self.busy += time.time() - t0
        if time.time() - self.t_log > 10:
            dt = time.time() - self.t_log
            self.get_logger().info(f'{self.frames/dt:.1f} fps, {1000*self.busy/max(self.frames, 1):.1f} ms/frame incl. waiting, '
                                   f'exposure {self.exposure:.0f} lines gain {256/(256 - self.gain_code):.2f}x, '
                                   f'mean {mean:.3f}, wb {np.round(self.wb, 2).tolist()}, jpeg {len(jpg)//1024} KB')
            self.frames, self.busy, self.t_log = 0, 0., time.time()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--width', type=int, default=400)
    p.add_argument('--height', type=int, default=300)
    p.add_argument('--fps', type=float, default=30.)
    p.add_argument('--jpeg-quality', type=int, default=80)
    p.add_argument('--ae-target', type=float, default=.16, help='mean linear green to aim at (0-1)')
    p.add_argument('--colour-temperature', type=float, default=4650., help='picks the tuning colour matrix')
    p.add_argument('--frame-id', default='pi_camera_optical_frame')
    args, ros_args = p.parse_known_args()
    rclpy.init(args=ros_args)
    node = PiCamera(args)
    try:
        while rclpy.ok():
            node.step()
            rclpy.spin_once(node, timeout_sec=0.)
    except KeyboardInterrupt:
        pass
    finally:
        node.cam.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
