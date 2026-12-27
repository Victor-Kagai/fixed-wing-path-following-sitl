"""Turn the recorded chase-camera frames into a WebM video (for web pages) and a GIF (for the README).

Frame names are simulated times in ms, so the playback speed printed on the video is computed from
them, not assumed. The GIF skips frames to fit the whole flight into --gif-seconds.
Run: python3 sitl/make_video.py <frames_dir> <out_stem> [--fps 30]
"""
import argparse
import glob
import os
import math

import cv2
from PIL import Image

ap = argparse.ArgumentParser()
ap.add_argument('frames')
ap.add_argument('out')
ap.add_argument('--fps', type=float, default=30)
ap.add_argument('--width', type=int, default=640, help='video width (OpenCV cannot set a bitrate, so size is set here)')
ap.add_argument('--step', type=int, default=4, help='keep every Nth frame')
ap.add_argument('--gif-width', type=int, default=400)
ap.add_argument('--gif-fps', type=float, default=8)
ap.add_argument('--gif-seconds', type=float, default=20, help='GIF length')
a = ap.parse_args()

files = sorted(glob.glob(os.path.join(a.frames, '*.jpg')))
if len(files) < 2:
    raise SystemExit('no frames recorded')
stamp = lambda f: int(os.path.basename(f)[:-4]) / 1000
span = stamp(files[-1]) - stamp(files[0])
factor = a.fps * span / (len(files) - 1) * a.step
label = 'Vector-field path following  |  ArduPilot SITL + Gazebo Zephyr'

first = cv2.imread(files[0])
w = a.width - a.width % 2
h = round(w * first.shape[0] / first.shape[1] / 2) * 2
vid = cv2.VideoWriter(a.out + '.webm', cv2.VideoWriter_fourcc(*'VP80'), a.fps, (w, h))
files = files[::a.step]
gif, step = [], max(1, math.ceil(len(files) / (a.gif_seconds * a.gif_fps)))
gif_factor = factor * step / a.fps * a.gif_fps
for i, f in enumerate(files):
    img = cv2.resize(cv2.imread(f), (w, h), interpolation=cv2.INTER_AREA)
    cv2.rectangle(img, (0, h - 26), (w, h), (30, 30, 30), -1)
    cv2.putText(img, label, (10, h - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    vid.write(img)
    if i % step == 0:
        rgb = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        gif.append(rgb.resize((a.gif_width, round(a.gif_width * h / w)), Image.LANCZOS)
                   .convert('P', palette=Image.ADAPTIVE, colors=48))
vid.release()
gif[0].save(a.out + '.gif', save_all=True, append_images=gif[1:], duration=round(1000 / a.gif_fps),
            loop=0, optimize=True)
print(f'{len(files)} frames, {span:.0f} s of flight -> {a.out}.webm ({factor:.1f}x), '
      f'{a.out}.gif ({len(gif)} frames, {gif_factor:.1f}x, {os.path.getsize(a.out + ".gif") / 1e6:.1f} MB)')
