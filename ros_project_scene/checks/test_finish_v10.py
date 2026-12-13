import unittest
import numpy as np
from ros_project_scene.policy import FinishDetector

class FinishTests(unittest.TestCase):
    def test_crossing(self):
        f=FinishDetector(); blank=np.zeros((480,640,3),np.uint8); green=blank.copy(); green[0:40,100:540]=(0,100,0)
        for i in range(20): f.observe(green,i*.1)
        self.assertFalse(f.armed)
        for i in range(15): f.observe(blank,2+i*.1)
        for i in range(3): f.observe(green,5+i*.1)
        self.assertEqual(f.limit(10),.65)
        for i in range(3): f.observe(blank,11+i*.1)
        self.assertTrue(f.passing)
        self.assertGreater(f.limit(20),0)
        f.advance(f.target-f.travel-.1)
        self.assertGreater(f.limit(21),0)
        f.advance(.2)
        self.assertEqual(f.limit(22),0)
        self.assertTrue(f.finished)
    def test_loss_low(self):
        f=FinishDetector(); blank=np.zeros((480,640,3),np.uint8); green=blank.copy(); green[100:160,100:540]=(0,100,0)
        for i in range(15): f.observe(blank,i*.1)
        for i in range(3): f.observe(green,2+i*.1)
        for i in range(3): f.observe(blank,3+i*.1)
        self.assertFalse(f.passing)
        self.assertIsNone(f.brake_since)
