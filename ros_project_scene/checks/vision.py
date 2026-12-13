"""Check the sign of the visual correction using artificial BGR images."""
import numpy as np
from ros_project_scene.policy import camera_heading

frame = np.zeros((480, 640, 3), dtype=np.uint8)
assert camera_heading(frame) == (0., 0.)
frame[:, :320, 2] = 170
hint, confidence = camera_heading(frame)
assert hint < 0 and confidence > .5
frame = np.ascontiguousarray(frame[:, ::-1])
assert camera_heading(frame)[0] > 0
print('Camera: left, right and uniform images OK')
