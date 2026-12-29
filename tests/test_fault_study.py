"""Physics, estimation and regression checks for research benchmark."""
import unittest
import numpy as np
from research.fault_tolerance import (
    A, M, G, DT, MAX_THRUST, SCENARIOS, PositionKF, HealthObserver, rotation,
    allocate, allocation_diagnostics, COLUMNS, run, metrics, recovery_time,
)


class TestFaultStudy(unittest.TestCase):
    def test_rotation_is_proper(self):
        R = rotation(np.array([.2,-.3,.4]))
        np.testing.assert_allclose(R.T@R,np.eye(3),atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(R),1.)

    def test_hover_wrench(self):
        rotor = allocate(np.array([M*G,0,0,0]),np.ones(4))
        np.testing.assert_allclose(rotor,M*G/4)
        np.testing.assert_allclose(A@rotor,[M*G,0,0,0],atol=1e-12)

    def test_fault_aware_allocation(self):
        eta=np.array([.8,1,1,1])
        w=np.array([M*G,.02,-.02,.01])
        u=allocate(w,eta)
        self.assertTrue(np.all((u>=0)&(u<=MAX_THRUST)))
        np.testing.assert_allclose(A@(eta*u),w,atol=1e-12)

    def test_allocation_diagnostics(self):
        eta = np.ones(4)
        for raw, expected in [
            ([3., 3., 3., 3.], (False, False)),
            ([-1., 3., 3., 3.], (True, False)),
            ([9., 3., 3., 3.], (False, True)),
            ([-1., 9., 3., 3.], (True, True)),
        ]:
            raw = np.array(raw)
            w = A @ raw
            u = allocate(w, eta)
            lower, upper, residual = allocation_diagnostics(w, eta, u)
            self.assertEqual((lower, upper), expected)
            np.testing.assert_allclose(residual, A @ (raw-u), atol=1e-12)

    def test_balanced_hover_boundary(self):
        w = np.array([M*G, 0., 0., 0.])
        boundary = M*G/(4*MAX_THRUST)
        for effectiveness in [boundary+.01, boundary, boundary-.01]:
            eta = np.array([effectiveness, 1., 1., 1.])
            u = allocate(w, eta)
            _, upper, residual = allocation_diagnostics(w, eta, u)
            self.assertEqual(bool(upper), effectiveness <= boundary)
            if effectiveness >= boundary:
                np.testing.assert_allclose(residual, 0., atol=1e-12)
            else:
                self.assertGreater(residual[0], 0.)

    def test_KF_bias_observation(self):
        kf=PositionKF(np.zeros(3),True)
        bias=np.array([.45,-.35,.55])
        for _ in range(300):
            kf.predict(np.zeros(3))
            kf.update(bias,.12**2,True)
            kf.update(np.zeros(3),.07**2,False)
        np.testing.assert_allclose(kf.x[:,2],bias,atol=.03)
        self.assertGreaterEqual(np.min(np.linalg.eigvalsh(kf.P)),0)

    def test_health_observer_not_oracle(self):
        h=HealthObserver()
        motor=np.full(4,4.)
        for _ in range(250):
            h.update(motor,np.array([3.2,4,4,4]))
        np.testing.assert_allclose(h.eta,[.8,1,1,1],atol=.005)

    def test_recovery_definition(self):
        t=np.arange(0,5,.1)
        err=np.zeros(len(t));err[10:20]=1
        self.assertAlmostEqual(recovery_time(t,err,start=1,threshold=.3,dwell=.5),1.)
        err[10:]=1
        self.assertTrue(np.isnan(recovery_time(t,err,start=1,threshold=.3,dwell=.5)))

    def test_combined_regression(self):
        s=SCENARIOS[-1]
        b,a=run(s,False,seed=0),run(s,True,seed=0)
        bm,am=metrics(b,s),metrics(a,s)
        for d in [b,a]:
            self.assertTrue(np.isfinite(d).all())
            self.assertEqual(d.shape[1], len(COLUMNS))
            self.assertFalse(d[:, COLUMNS.index("ground_crossing")].any())
            self.assertFalse(d[:, COLUMNS.index("euler_clamp_region")].any())
            self.assertGreater(d[:,6].min(),0)
            self.assertLess(np.max(d[:,14]),np.pi/3)
        self.assertLess(am["est_rmse_m"],bm["est_rmse_m"])
        self.assertLess(am["track_rmse_m"],bm["track_rmse_m"])
        self.assertTrue(np.isfinite(am["recovery_s"]))
        self.assertTrue(np.isnan(bm["recovery_s"]))

    def test_nominal_tracking(self):
        data=run(SCENARIOS[0],True,seed=0)
        self.assertLess(metrics(data,SCENARIOS[0])["track_rmse_m"],.03)


if __name__=="__main__":
    unittest.main()
