"""Add the planned path to the running Gazebo world as a thin blue line (system Python with Gazebo bindings).

The line is a static, visual-only model, so it shows in the GUI and in the chase-camera images alike.
Gazebo's world frame is East-North-Up with the origin where the Zephyr starts, which is also
ArduPilot's home, so path point (north, east) at altitude h is placed at (east, north, h).
Run: python3 sitl/draw_path.py config/gazebo_zephyr.yaml
"""
import math
import sys
from pathlib import Path

import yaml
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.transport13 import Node

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from guidance.paths import fillet_path, sample_path, turn_radius   # noqa: E402

cfg = yaml.safe_load(open(sys.argv[1]))
pts = [(float(e), float(n)) for n, e in sample_path(fillet_path(cfg['mission']['waypoints'], turn_radius(cfg)), 40)]
pts.append(pts[0])
h = cfg['mission']['altitude']

visuals = []
for i, ((x0, y0), (x1, y1)) in enumerate(zip(pts, pts[1:])):
    length = math.hypot(x1 - x0, y1 - y0)
    if length < 0.05:
        continue
    yaw = math.atan2(y1 - y0, x1 - x0)
    # a cylinder lies along its z axis; pitch it 90 degrees to lie along x, then turn it to the segment
    visuals.append(f'''<visual name="s{i}"><pose>{(x0 + x1) / 2:.3f} {(y0 + y1) / 2:.3f} {h} 0 1.5708 {yaw:.5f}</pose>
      <geometry><cylinder><radius>0.12</radius><length>{length + 0.1:.3f}</length></cylinder></geometry>
      <material><ambient>0.1 0.45 1 1</ambient><diffuse>0.1 0.45 1 1</diffuse><emissive>0.05 0.3 0.8 1</emissive></material>
      <cast_shadows>false</cast_shadows></visual>''')

req = EntityFactory()
req.sdf = f'''<sdf version="1.9"><model name="planned_path"><static>true</static>
  <link name="line">{''.join(visuals)}</link></model></sdf>'''
ok, rep = Node().request('/world/zephyr_runway/create', req, EntityFactory, Boolean, 5000)
print('path drawn' if ok and rep.data else 'could not draw the path')
