"""AERIS research study: 6-DOF quadrotor, bias-aware KF, and fault-aware allocation.

World z is up; body z points up; R = Rz(yaw) Ry(pitch) Rx(roll).
The actuator health observer assumes a noisy independent per-rotor thrust proxy.
This is a simulation benchmark, not validated flight software.
"""
from dataclasses import dataclass
import numpy as np

G = 9.81
M = 1.4
I = np.diag([.025, .025, .045])
I_INV = np.diag(1 / np.diag(I))
ARM = .23 / np.sqrt(2)
YAW_COEFF = .018
MAX_THRUST = 8.
MOTOR_TAU = .06
# X configuration; body +x forward, +y left, +z up; torque = r cross F.
ROTOR_X = np.array([ARM, -ARM, -ARM, ARM])
ROTOR_Y = np.array([ARM, ARM, -ARM, -ARM])
A = np.vstack([np.ones(4), ROTOR_Y, -ROTOR_X,
               YAW_COEFF*np.array([1., -1., 1., -1.])])
A_INV = np.linalg.inv(A)
DT = .02
FAULT_TIME = 10.
DURATION = 30.
TOL = .30
DWELL = 1.


def rotation(q):
    """Body-to-world ZYX rotation; q = [roll, pitch, yaw] in radians."""
    r, p, y = q
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def euler_rates(q, omega):
    r, p, _ = q
    cr, sr, cp = np.cos(r), np.sin(r), np.cos(p)
    cp = np.copysign(max(abs(cp), .05), cp)
    return np.array([[1, sr*np.sin(p)/cp, cr*np.sin(p)/cp],
                     [0, cr, -sr], [0, sr/cp, cr/cp]]) @ omega


def reference(t):
    """Smooth horizontal circular path; altitude oscillates gently."""
    w = .35
    p = np.array([1.5*np.sin(w*t), 1.5*(1-np.cos(w*t)), 2.+.25*np.sin(.5*t)])
    v = np.array([1.5*w*np.cos(w*t), 1.5*w*np.sin(w*t), .125*np.cos(.5*t)])
    a = np.array([-1.5*w*w*np.sin(w*t), 1.5*w*w*np.cos(w*t), -.0625*np.sin(.5*t)])
    return p, v, a


@dataclass(frozen=True)
class Scenario:
    name: str
    sensor_noise: bool = False
    measurement_bias: bool = False
    degradation: bool = False
    rotor_effectiveness: float = .80


SCENARIOS = (Scenario("nominal"), Scenario("noise", True),
             Scenario("bias", True, True), Scenario("actuator", True, False, True),
             Scenario("combined", True, True, True))


class PositionKF:
    """Per-axis linear KF, state [position, velocity, GNSS bias].
    GNSS updates observe position+bias; independent vision updates anchor position.
    The baseline fixes bias to zero. Both use the same sensors.
    """
    def __init__(self, position, aware, dt=DT):
        self.aware = aware
        self.dt = dt
        self.x = np.zeros((3, 3))
        self.x[:, 0] = position
        self.P = np.tile(np.diag([.1, .15, .15 if aware else 0.]), (3,1,1))
        self.F = np.array([[1,dt,0],[0,1,0],[0,0,1]])
        self.B = np.array([.5*dt*dt,dt,0.])
        self.Q = .35**2*np.outer(self.B,self.B)+np.diag([1e-7,1e-5,2e-4 if aware else 0.])

    def predict(self, acceleration):
        self.x = self.x @ self.F.T + acceleration[:,None]*self.B
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, measurement, variance, gnss):
        H = np.array([1.,0.,float(gnss and self.aware)])
        for i in range(3):
            P = self.P[i]
            K = (P@H)/(H@P@H+variance)
            self.x[i] += K*(measurement[i]-H@self.x[i])
            # Joseph covariance update (numerically stable and PSD preserving).
            J = np.eye(3)-np.outer(K,H)
            self.P[i] = J@P@J.T + variance*np.outer(K,K)


class HealthObserver:
    """Estimate thrust effectiveness from an explicitly simulated thrust proxy.
    No true effectiveness supplied to controller; proxy is noisy thrust in N.
    Health estimates deliberately low-pass filtered to avoid aggressive inversion.
    """
    def __init__(self):
        self.eta = np.ones(4)

    def update(self, motor, measured_thrust):
        valid = motor > .7
        ratio = np.clip(measured_thrust/np.maximum(motor,.7), .35, 1.15)
        self.eta[valid] += DT/(.65+DT)*(ratio[valid]-self.eta[valid])
        self.eta = np.clip(self.eta, .4, 1.05)


def allocate(wrench, estimated_eta):
    """Invert estimated effectiveness then enforce rotor thrust bounds.
    Clipping is deliberately simple, not an optimal constrained allocator.
    """
    return np.clip((A_INV@wrench)/estimated_eta, 0., MAX_THRUST)


def allocation_diagnostics(wrench, estimated_eta, commanded):
    """Command bounds and predicted wrench error (not measured plant wrench)."""
    lower = np.any(commanded <= 1e-9)
    upper = np.any(commanded >= MAX_THRUST - 1e-9)
    residual = wrench - A @ (estimated_eta * commanded)
    return lower, upper, residual


def recovery_time(t, err, start=FAULT_TIME, threshold=TOL, dwell=DWELL):
    """First instant after the largest post-fault excursion within tolerance for the full dwell duration.
    Return NaN if never recovered; includes zero if already within tolerance.
    """
    n = int(np.ceil(dwell/(t[1]-t[0])))+1
    first = np.searchsorted(t,start)
    if np.max(err[first:]) <= threshold:
        return 0.0
    first += int(np.argmax(err[first:]))
    for k in range(first,len(t)-n+1):
        if np.all(err[k:k+n] <= threshold):
            return float(t[k]-start)
    return float("nan")


def run(scenario, aware=False, seed=0):
    rng = np.random.default_rng(seed)
    t = np.arange(0,DURATION+DT/2,DT)
    p,v,_ = reference(0)
    q = np.zeros(3)
    omega = np.zeros(3)
    motor = np.full(4,M*G/4)
    kf = PositionKF(p, aware)
    health = HealthObserver()
    rows = []
    noise = float(scenario.sensor_noise)
    for k,time in enumerate(t):
        desired, vref, aref = reference(time)
        eta = np.ones(4)
        if scenario.degradation and time >= FAULT_TIME:
            eta[0] = scenario.rotor_effectiveness
        thrust = eta*motor
        wrench = A@thrust
        R = rotation(q)
        acceleration = R@np.array([0.,0.,wrench[0]/M])-np.array([0.,0.,G])-.12*v/M
        # Noise draws always identical for paired baseline/aware runs.
        gps_bias = np.array([.45,-.35,.55]) if scenario.measurement_bias and time >= FAULT_TIME else np.zeros(3)
        gps = p+gps_bias+noise*rng.normal(0,.12,3)
        vision = p+noise*rng.normal(0,.07,3)
        q_meas = q+noise*rng.normal(0,.003,3)
        gyro = omega+noise*rng.normal(0,.012,3)
        acc_meas = acceleration+noise*rng.normal(0,.18,3)
        proxy = thrust+noise*rng.normal(0,.09,4)
        # World-frame accelerometer is a simplified preprocessed IMU assumption.
        if k:
            kf.predict(previous_acc)
        if k%5==0: kf.update(gps,.12**2,True)
        if k%10==0: kf.update(vision,.07**2,False)
        health.update(motor,proxy)
        p_hat,v_hat = kf.x[:,0],kf.x[:,1]
        a_cmd = aref+2.6*(desired-p_hat)+2.4*(vref-v_hat)
        a_cmd[:2] = np.clip(a_cmd[:2],-3.,3.)
        a_cmd[2] = np.clip(a_cmd[2],-3.,4.)
        force = M*(a_cmd+np.array([0.,0.,G]))
        # Desired body-z vector with zero yaw; exact roll/pitch decomposition.
        b3 = force/np.linalg.norm(force)
        q_ref = np.array([-np.arcsin(np.clip(b3[1],-.8,.8)),np.arctan2(b3[0],b3[2]),0.])
        torque = np.array([.70,.70,.40])*(q_ref-q_meas)-np.array([.15,.15,.11])*gyro
        requested = np.r_[np.linalg.norm(force), torque]
        allocation_eta = health.eta if aware else np.ones(4)
        commanded = allocate(requested, allocation_eta)
        lower, upper, residual = allocation_diagnostics(requested, allocation_eta, commanded)
        rows.append(np.r_[time,desired,p,p_hat,np.linalg.norm(p-desired),np.linalg.norm(p-p_hat),
                          eta[0],health.eta[0],np.max(np.abs(q)),np.any(commanded>=MAX_THRUST-1e-9),
                          kf.x[:,2],commanded,lower,upper,residual,requested-wrench,
                          p[2]<=0,abs(np.cos(q[1]))<.05])
        # Semi-implicit integration; first-order motor dynamics; diagonal inertia.
        angular_acc = I_INV@(wrench[1:]-np.cross(omega,I@omega))
        omega += DT*angular_acc
        q += DT*euler_rates(q,omega)
        v += DT*acceleration
        p += DT*v
        motor += (1-np.exp(-DT/MOTOR_TAU))*(commanded-motor)
        previous_acc = acc_meas
    return np.asarray(rows)


COLUMNS = ["time_s","ref_x","ref_y","ref_z","x","y","z","hat_x","hat_y","hat_z",
           "track_error_m","est_error_m","eta_true","eta_hat","max_attitude_rad","saturated",
           "bias_hat_x","bias_hat_y","bias_hat_z","cmd1","cmd2","cmd3","cmd4",
           "lower_bound","upper_bound","allocation_error_T","allocation_error_roll",
           "allocation_error_pitch","allocation_error_yaw","plant_error_T","plant_error_roll",
           "plant_error_pitch","plant_error_yaw","ground_crossing","euler_clamp_region"]


def metrics(data, scenario):
    t = data[:,0]
    post = t>=FAULT_TIME
    rms = lambda x: float(np.sqrt(np.mean(x*x)))
    return dict(est_rmse_m=rms(data[post,11]),track_rmse_m=rms(data[post,10]),
                peak_error_m=float(np.max(data[post,10])),
                recovery_s=recovery_time(t,data[:,10]) if (scenario.degradation or scenario.measurement_bias) else float("nan"),
                saturation_pct=float(np.mean(data[post,15])*100),
                max_attitude_deg=float(np.degrees(np.max(data[post,14]))))
