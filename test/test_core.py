import math
import unittest
import numpy as np
from warehouse_localization.core import (DT, EKF, Simulator, from_wheels, to_wheels,
                                         replay, step, wrap)

class TestCore(unittest.TestCase):
    def test_equal_wheels_translate(self):
        v,w=from_wheels(2,2)
        self.assertAlmostEqual(v,0.15)
        self.assertAlmostEqual(w,0)

    def test_opposite_wheels_rotate(self):
        v,w=from_wheels(-2,2)
        self.assertEqual(v,0)
        self.assertGreater(w,0)

    def test_wheel_conversion_round_trip(self):
        for v,w in [(0.5,0),(.25,1),(-.3,-.5),(0,0)]:
            np.testing.assert_allclose(from_wheels(*to_wheels(v,w)),[v,w],atol=1e-12)

    def test_motion_respects_heading(self):
        np.testing.assert_allclose(step((0,0,math.pi/2),2,0,0.25),[0,.5,math.pi/2],atol=1e-10)

    def test_angle_wrap(self):
        self.assertAlmostEqual(wrap(2*math.pi-0.1),-0.1)

    def test_four_aisles_return_to_origin(self):
        a,_=replay()
        np.testing.assert_allclose(a[-1,1:4],[0,0,0],atol=1e-10)

    def test_repeatable_sensor_samples(self):
        a,b=Simulator(),Simulator()
        for _ in range(16):
            sa,sb=a.advance(),b.advance()
            self.assertEqual((sa.t,sa.v,sa.w,sa.gyro,sa.heading),(sb.t,sb.v,sb.w,sb.gyro,sb.heading))

    def test_straight_route(self):
        f=EKF()
        for _ in range(100):
            f.update(.5,0,0,0)
        np.testing.assert_allclose(f.x,[2.5,0,0],atol=1e-12)

    def test_heading_innovation_wraps(self):
        f=EKF()
        f.x[2]=math.pi-.015
        f.update(0,0,0,-math.pi+.01)
        self.assertEqual(f.accepted,1)
        self.assertLess(abs(wrap(f.x[2]-math.pi)),.02)

    def test_bad_heading_is_rejected(self):
        f=EKF()
        f.update(0,0,0,2.0)
        self.assertEqual(f.rejected,1)
        self.assertEqual(f.x[2],0)

    def test_covariance_stays_positive_definite(self):
        sim,f=Simulator(profile='compass_outliers'),EKF()
        for _ in range(350):
            s=sim.advance()
            f.update(s.v,s.w,s.gyro,s.heading)
        np.testing.assert_allclose(f.p,f.p.T,atol=1e-12)
        self.assertGreater(np.linalg.eigvalsh(f.p).min(),0)

    def test_invalid_input(self):
        f=EKF()
        for params in [(0,0,0,None,0),(float('nan'),0,0,None,DT),(0,0,0,float('nan'),DT)]:
            with self.assertRaises(ValueError):
                f.update(*params)

    def test_parametric_sensor_profiles(self):
        for p in ('biased','compass_dropout','compass_outliers'):
            for seed in (7,17,29):
                a,m=replay(seed,p)
                self.assertEqual(a.shape,(800,12))
                self.assertLess(m['fused_rmse_m'],m['wheel_rmse_m'])
                self.assertLess(m['fused_rmse_m'],.35)
        self.assertGreater(replay(profile='compass_outliers')[1]['heading_rejected'],8)

if __name__=='__main__':
    unittest.main()
