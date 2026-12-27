"""Save the chase camera's images (topic /chase_cam) as JPEG frames until stopped.

The camera renders on the Gazebo server at a fixed simulated rate, so frames are evenly spaced in
simulated time however fast the machine is. Each file is named by its simulated time in ms.
Uses the system Python with Gazebo's bindings (python3-gz-transport13, python3-gz-msgs10) and OpenCV.
Run: python3 sitl/record_frames.py <out_dir>
"""
import argparse
import os
import signal
import threading

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

ap = argparse.ArgumentParser()
ap.add_argument('out')
ap.add_argument('--topic', default='/chase_cam')
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)

count, lock = [0], threading.Lock()


def on_image(msg):
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
    ms = msg.header.stamp.sec * 1000 + msg.header.stamp.nsec // 1_000_000
    cv2.imwrite(os.path.join(a.out, f'{ms:09d}.jpg'), cv2.cvtColor(img, cv2.COLOR_RGB2BGR),
                [cv2.IMWRITE_JPEG_QUALITY, 92])
    with lock:
        count[0] += 1


node = Node()
if not node.subscribe(Image, a.topic, on_image):
    raise SystemExit(f'cannot subscribe to {a.topic}')
stop = threading.Event()
signal.signal(signal.SIGTERM, lambda *_: stop.set())
signal.signal(signal.SIGINT, lambda *_: stop.set())
stop.wait()
print(f'{count[0]} frames', flush=True)
