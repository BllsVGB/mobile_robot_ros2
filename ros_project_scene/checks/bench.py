"""Planar kinematic bench. Only the test sensor generator reads the world."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from ros_project_scene.policy import command, wheels

world = ET.parse(Path(__file__).resolve().parents[1] / 'worlds/simple.world')
walls = []
for model in world.findall('.//model'):
    if model.get('name').startswith('fences'):
        for link in model.findall('link'):
            x, y, _, _, _, yaw = map(float, link.findtext('pose').split())
            length = float(link.findtext('collision/geometry/box/size').split()[0])
            dx, dy = length * math.cos(yaw), length * math.sin(yaw)
            walls.append((x-dx/2, y-dy/2, dx, dy))

angles = np.linspace(-1.396263, 1.396263, 640)
x, y, yaw = 1., 1., 0.
crossings = []
assert np.allclose(wheels(.5, 0), [5, 5])
assert command(angles, np.zeros(640), 0, 0) == (0, 0)
for tick in range(6000):
    ux, uy = np.cos(angles+yaw), np.sin(angles+yaw)
    ranges = np.full(640, 10.)
    for wx, wy, dx, dy in walls:
        rx = wx-x-.275*math.cos(yaw)
        ry = wy-y-.275*math.sin(yaw)
        det = ux*dy-uy*dx
        with np.errstate(divide='ignore', invalid='ignore'):
            dist = (rx*dy-ry*dx)/det
            frac = (rx*uy-ry*ux)/det
        ranges = np.minimum(ranges, np.where((dist>0)&(frac>=0)&(frac<=1), dist, 10.))
    v, w = command(angles, ranges, 0., 0.)
    previous = x
    x += .1*v*math.cos(yaw)
    y += .1*v*math.sin(yaw)
    yaw += .1*w
    if previous < 0 <= x and abs(y)<2:
        crossings.append(tick/10)
        if len(crossings)==2:
            print('Planar lidar-only reference lap (s):', crossings[1]-crossings[0])
            break
else:
    raise RuntimeError(f'No full timed lap: {x}, {y}, {yaw}, {crossings}')
