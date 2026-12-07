#!/usr/bin/env python
"""Synthetic ground-truth check for correlation_flow_node (replication helper, not upstream).

Publishes mono8 images on /camera/image_raw built from script/panda3.jpg (a 3x3 mirrored
mosaic at native resolution; optional 'upscale' = 3x enlarged, smooth low-texture scene) with
header stamps at 30 Hz, waits (lock-step) for each /correlation_flow_node/vision_speed/speed_twist
reply, and compares against the known motion.

mode=trans : a 320x240 window slides over the image with integer pixel velocities (dx, dy) per
             frame. The node reports v = -(pixel shift / dt) / focal  (normalised by depth = 1 m),
             i.e. expected vx = dx*fps/focal_x, vy = dy*fps/focal_y for a camera moving by +dx
             (scene content moving by -dx). Output is low-pass filtered by the node
             (v_k = w*v_raw + (1-w)*v_{k-1}, w = lowpass_weight), so we report RMSE against the raw
             truth on steady-state frames and against the identically low-pass-filtered truth.
mode=rs    : rotation / zoom about the image centre; with rs_switch=true the node reports
             wz [rad/s] (not filtered) and vz = (scale-1)/dt (low-pass filtered; run with
             lowpass_weight=1.0 via docker/correlation_flow_rs.launch to get raw per-frame values).
"""
from __future__ import print_function
import math
import sys
import threading
import time

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Image

FPS = 30.0
W, H = 320, 240
FX, FY = 531.20, 531.78


class Runner(object):
    def __init__(self):
        self.lock = threading.Condition()
        self.last = {}
        rospy.Subscriber('/correlation_flow_node/vision_speed/speed_twist', TwistStamped, self.cb, queue_size=100)
        self.pub = rospy.Publisher('/camera/image_raw', Image, queue_size=1)
        self.bridge = CvBridge()

    def cb(self, msg):
        with self.lock:
            self.last[msg.header.stamp.to_nsec()] = msg
            self.lock.notify_all()

    def send(self, img, i, wait=True):
        msg = self.bridge.cv2_to_imgmsg(img, 'mono8')
        msg.header.stamp = rospy.Time.from_sec(1000.0 + i / FPS)
        key = msg.header.stamp.to_nsec()
        t0 = time.time()
        self.pub.publish(msg)
        if not wait:
            return None, None
        with self.lock:
            while key not in self.last and time.time() - t0 < 3.0 and not rospy.is_shutdown():
                self.lock.wait(0.05)
            return self.last.get(key), time.time() - t0


def big_image(path, upscale=False):
    """3x3 mosaic of the native-resolution image (mirrored tiles, seamless), 1167x1167 px.
    upscale=True instead enlarges the image 3x (smooth, low texture: a harder case)."""
    img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
    if upscale:
        return cv2.resize(img, (img.shape[1] * 3, img.shape[0] * 3), interpolation=cv2.INTER_CUBIC)
    h, w = img.shape
    return cv2.copyMakeBorder(img, h, h, w, w, cv2.BORDER_REFLECT)


def add_noise(img, rng, sigma=2.0):
    return np.clip(img.astype(np.float32) + rng.normal(0, sigma, img.shape), 0, 255).astype(np.uint8)


def wait_for_node(r):
    t0 = time.time()
    while r.pub.get_num_connections() == 0 and time.time() - t0 < 30:
        time.sleep(0.1)
    if r.pub.get_num_connections() == 0:
        print('[synthetic] ERROR: correlation_flow_node did not subscribe')
        sys.exit(2)
    time.sleep(0.5)


def lowpass(seq, w):
    out, v = [], np.zeros(len(seq[0]))
    for s in seq:
        v = w * np.asarray(s) + (1 - w) * v
        out.append(v.copy())
    return np.array(out)


def run_trans(r, big, w, rng):
    # segments of (dx, dy) pixels per frame, 45 frames each
    segs = [(4, 0), (0, -3), (-5, 2), (2, 5), (-3, -4), (0, 0)]
    n_seg = 45
    x, y = (big.shape[1] - W) // 2, (big.shape[0] - H) // 2
    frames, truth = [], []
    frames.append(big[y:y + H, x:x + W])
    for dx, dy in segs:
        for _ in range(n_seg):
            x += dx
            y += dy
            assert 0 <= x <= big.shape[1] - W and 0 <= y <= big.shape[0] - H, (x, y)
            frames.append(big[y:y + H, x:x + W])
            truth.append((dx * FPS / FX, dy * FPS / FY))
    wait_for_node(r)
    est, lat, miss = [], [], 0
    for i, f in enumerate(frames):
        m, dtw = r.send(add_noise(f, rng), i, wait=(i > 0))
        if i == 0:
            time.sleep(0.5)
            continue
        if m is None:
            miss += 1
            est.append((np.nan, np.nan))
        else:
            est.append((m.twist.linear.x, m.twist.linear.y))
            lat.append(dtw)
    est, truth = np.array(est), np.array(truth)
    truth_lp = lowpass(truth, w)
    ok = ~np.isnan(est[:, 0])
    steady = np.zeros(len(truth), bool)
    for s in range(len(segs)):
        steady[s * n_seg + 30:(s + 1) * n_seg] = True
    steady &= ok
    rmse_lp = math.sqrt(np.nanmean((est[ok] - truth_lp[ok]) ** 2))
    rmse_ss = math.sqrt(np.mean((est[steady] - truth[steady]) ** 2))
    rmse_all = math.sqrt(np.mean((est[ok] - truth[ok]) ** 2))
    vmax = np.abs(truth).max()
    print('[synthetic] translation: %d frames, %d missing replies; |v_true| up to %.3f m/s (per 1 m depth)'
          % (len(est), miss, vmax))
    for s, (dx, dy) in enumerate(segs):
        sl = slice(s * n_seg + 30, (s + 1) * n_seg)
        print('[synthetic]   seg %d shift (%+d,%+d) px/frame: true (vx,vy)=(%+.3f,%+.3f)  est steady mean=(%+.3f,%+.3f)'
              % (s, dx, dy, truth[sl][0, 0], truth[sl][0, 1], np.nanmean(est[sl, 0]), np.nanmean(est[sl, 1])))
    print('[synthetic] translation RMSE vs low-pass(truth): %.4f m/s; steady-state RMSE vs truth: %.4f m/s; '
          'all frames vs raw truth: %.4f m/s' % (rmse_lp, rmse_ss, rmse_all))
    return dict(miss=miss, rmse_lp=rmse_lp, rmse_ss=rmse_ss, vmax=vmax)


def run_rs(r, big, w, rng):
    """Rotation / zoom about the image centre. Use with lowpass_weight=1.0 (raw per-frame vz)."""
    M = W / math.log(H / 2.0)          # log-polar magnitude scale used by the node
    rot_step = 2 * 360.0 / H           # 2 log-polar rows = 3 degrees per frame
    zoom = math.exp(2.0 / M)           # 2 log-polar columns per frame (x1.030)
    segs = [('rot+', rot_step, 1.0, 20), ('rot-', -rot_step, 1.0, 20), ('zoom-in', 0.0, zoom, 15),
            ('zoom-out', 0.0, 1.0 / zoom, 15), ('zoom-in', 0.0, zoom, 15), ('zoom-out', 0.0, 1.0 / zoom, 15),
            ('still', 0.0, 1.0, 10)]
    cx, cy = big.shape[1] / 2.0, big.shape[0] / 2.0
    ang, sc = 0.0, 0.8
    frames, truth, seg_of = [], [], []

    def render(a, s):
        A = cv2.getRotationMatrix2D((cx, cy), a, s)
        img = cv2.warpAffine(big, A, (big.shape[1], big.shape[0]), flags=cv2.INTER_LINEAR)
        y0, x0 = int(cy) - H // 2, int(cx) - W // 2
        return img[y0:y0 + H, x0:x0 + W]

    frames.append(render(ang, sc))
    for k, (name, da, ds, n) in enumerate(segs):
        for _ in range(n):
            ang += da
            sc *= ds
            frames.append(render(ang, sc))
            truth.append((math.radians(da) * FPS, (ds - 1.0) * FPS))
            seg_of.append(k)
    wait_for_node(r)
    est, miss = [], 0
    for i, f in enumerate(frames):
        m, _ = r.send(add_noise(f, rng), i, wait=(i > 0))
        if i == 0:
            time.sleep(0.5)
            continue
        if m is None:
            miss += 1
            est.append((np.nan, np.nan))
        else:
            est.append((m.twist.angular.z, m.twist.linear.z))
    est, truth, seg_of = np.array(est), np.array(truth), np.array(seg_of)
    print('[synthetic] rotation/scale (raw per-frame output, lowpass_weight=%.2f): %d frames, %d missing replies'
          % (w, len(est), miss))
    sgn = np.sign(np.nansum(est[:, 0] * truth[:, 0]))
    print('[synthetic] wz sign convention: estimate = %s truth (CCW image rotation as rendered by OpenCV); '
          'compared with that sign below' % ('+' if sgn > 0 else '-'))
    res = []
    for k, (name, da, ds, n) in enumerate(segs):
        sl = seg_of == k
        t = truth[sl][0] * np.array([sgn, 1.0])
        e = est[sl]
        hit = [np.mean(np.abs(e[:, j] - t[j]) <= 0.25 * max(abs(t[j]), 0.2)) for j in range(2)]
        print('[synthetic]   seg %d %-8s: true(sign-adj.) wz=%+.3f rad/s vz=%+.3f 1/s | est mean wz=%+.3f vz=%+.3f | '
              'frames within 25%%: wz %3.0f%% vz %3.0f%%' % (k, name, t[0], t[1], np.nanmean(e[:, 0]),
                                                           np.nanmean(e[:, 1]), 100 * hit[0], 100 * hit[1]))
        res.append((name, t, np.nanmean(e, axis=0)))
    return dict(miss=miss, segs=res, wz_sign=sgn)


if __name__ == '__main__':
    mode = sys.argv[1]
    img_path = sys.argv[2]
    w = float(sys.argv[3]) if len(sys.argv) > 3 else 0.1
    upscale = len(sys.argv) > 4 and sys.argv[4] == 'upscale'
    rospy.init_node('synthetic_flow_test', anonymous=True, disable_signals=True)
    r = Runner()
    rng = np.random.RandomState(0)
    big = big_image(img_path, upscale)
    print('[synthetic] scene: %s, %dx%d px' % ('panda3.jpg upscaled 3x' if upscale else '3x3 mirrored mosaic of panda3.jpg', big.shape[1], big.shape[0]))
    if mode == 'trans':
        res = run_trans(r, big, w, rng)
        # pass: steady-state error below 10 % of the max speed and no dropped frames
        ok = res['miss'] == 0 and res['rmse_ss'] < 0.1 * res['vmax']
        print('[synthetic] TRANS_CHECK: %s' % ('PASS' if ok else 'FAIL'))
    else:
        res = run_rs(r, big, w, rng)
        ok = res['miss'] == 0
        for name, t, e in res['segs']:
            for k in range(2):
                if not abs(e[k] - t[k]) <= 0.25 * max(abs(t[k]), 0.2):
                    ok = False
        print('[synthetic] RS_CHECK (segment means within 25%%): %s' % ('PASS' if ok else 'FAIL'))
    sys.exit(0 if ok else 1)
