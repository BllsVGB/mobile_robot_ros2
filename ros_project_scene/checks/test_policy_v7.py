import unittest
import numpy as np
from ros_project_scene.policy import Steering, StuckMonitor, wheels, scan_valid, wall_fit
from unittest.mock import patch

class PolicyTests(unittest.TestCase):
    def setUp(self):
        self.a = np.linspace(-1.396263, 1.396263, 640)
        self.r = np.full(640, 10.)
    def test_free(self):
        v,w = Steering().command(self.a,self.r,0,0)
        self.assertGreater(v,0)
        self.assertAlmostEqual(w,0)
    def test_invalid(self):
        for r in (self.r*0, self.r*np.nan, self.r*np.inf, self.r*.001):
            self.assertFalse(scan_valid(self.a,r))
            self.assertEqual(Steering().command(self.a,r,0,0),(0.,0.))
    def test_wheels(self):
        np.testing.assert_allclose(wheels(.5,0),[5,5])
        np.testing.assert_allclose(wheels(0,1),[-3.25,3.25])
    def test_wall(self):
        x=np.linspace(0,3,100)
        np.testing.assert_allclose(wall_fit(np.column_stack((x,x*0-1))),[0,1],atol=1e-10)
    def test_unsafe_turn(self):
        s=Steering(); s.turning=True
        with patch('ros_project_scene.policy.clearance',return_value=0.):
            self.assertEqual(s.command(self.a,np.ones(640),0,0),(0.,0.))
    def test_unsafe_forward(self):
        with patch('ros_project_scene.policy.clearance',return_value=0.):
            self.assertEqual(Steering().command(self.a,self.r,0,0),(0.,0.))
    def test_stuck_rotation(self):
        m=StuckMonitor(); r=np.ones(640)
        m.update(0,self.a,r,0,.24)
        self.assertEqual(m.update(5.1,self.a,r,0,.24),(0.,0.,'STUCK_STOP'))
        self.assertEqual(m.update(6,self.a,self.r,1,0),(0.,0.,'STUCK_STOP'))
    def test_stuck_forward(self):
        m=StuckMonitor(); r=np.ones(640)
        m.update(0,self.a,r,.3,0)
        self.assertEqual(m.update(5.1,self.a,r,.3,0),(0.,0.,'STUCK_STOP'))
    def test_invalid_monitor(self):
        m=StuckMonitor()
        self.assertEqual(m.update(0,self.a,self.r*0,.3,0),(0.,0.,'WAIT_SCAN'))
    def test_open_space_not_stuck(self):
        m=StuckMonitor()
        m.update(0,self.a,self.r,0,.5)
        self.assertEqual(m.update(3,self.a,self.r,0,.5),(0,.5,None))

if __name__ == '__main__': unittest.main()
