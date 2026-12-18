"""Planar differential-drive simulation and a three-state EKF (SI, radians)."""
from dataclasses import dataclass
from math import atan2, cos, sin, pi, hypot
import numpy as np

DT = 0.05
TRACK = 0.38
RADIUS = 0.075
WHEEL_STD = 0.11  # rad/s; individual encoder measurements
GYRO_STD = 0.028  # rad/s
HEADING_STD = 0.065  # rad, simulated independent compass-aided orientation
V_VAR = RADIUS**2 * WHEEL_STD**2 / 2
W_VAR = 2 * (RADIUS * WHEEL_STD / TRACK)**2
GYRO_VAR = GYRO_STD**2
HEADING_VAR = HEADING_STD**2
GATE = 9.0  # one-dimensional normalized innovation squared

def wrap(a):
    return atan2(sin(a), cos(a))

def step(pose, v, w, dt):
    x, y, yaw = pose
    mid = yaw + w * dt / 2
    return np.array([x + v*dt*cos(mid), y + v*dt*sin(mid), wrap(yaw + w*dt)])

def from_wheels(left, right):
    return RADIUS*(right+left)/2, RADIUS*(right-left)/TRACK

def to_wheels(v,w):
    return (v-w*TRACK/2)/RADIUS, (v+w*TRACK/2)/RADIUS

def command(t):
    """40 s: four 4 m aisles with a 90 degree turn at each corner."""
    phase = t % 10.0
    return (0.5, 0.0) if phase < 8.0 else (0.0, pi/4)

@dataclass(frozen=True)
class Sample:
    t: float
    truth: np.ndarray
    wheel: np.ndarray
    v: float
    w: float
    gyro: float
    heading: float | None

class Simulator:
    def __init__(self, seed=7, profile='biased'):
        if profile not in ('biased','clean','compass_dropout','compass_outliers'):
            raise ValueError('unknown profile')
        self.rng = np.random.default_rng(seed)
        self.profile = profile
        self.k = 0
        self.true = np.zeros(3)
        self.wheel = np.zeros(3)

    def advance(self, command_pair=None):
        v,w = command(self.k*DT) if command_pair is None else command_pair
        self.k += 1
        t = self.k*DT
        self.true = step(self.true,v,w,DT)
        l,r = to_wheels(v,w)
        scale = 0.028 if self.profile != 'clean' else 0.0
        wl = l*(1-scale) + self.rng.normal(0,WHEEL_STD)
        wr = r*(1+scale) + self.rng.normal(0,WHEEL_STD)
        v_m,w_m = from_wheels(wl,wr)
        self.wheel = step(self.wheel,v_m,w_m,DT)
        gyro = w + self.rng.normal(0,GYRO_STD)
        heading = wrap(self.true[2] + self.rng.normal(0,HEADING_STD)) if self.k%4==0 else None
        if heading is not None:
            if self.profile == 'compass_dropout' and 10<t<=22:
                heading = None
            if self.profile == 'compass_outliers' and 10<t<=12:
                heading = wrap(heading + 1.7)
        return Sample(t,self.true.copy(),self.wheel.copy(),v_m,w_m,gyro,heading)

class EKF:
    def __init__(self):
        self.x = np.zeros(3)
        self.p = np.diag([0.001,0.001,0.01])
        self.accepted = self.rejected = 0

    def update(self, v, w, gyro, heading, dt=DT):
        if not all(np.isfinite(z) for z in (v,w,gyro,dt)) or not 0 < dt <= 0.5:
            raise ValueError('invalid sample or integration interval')
        if heading is not None and not np.isfinite(heading):
            raise ValueError('invalid heading')
        # A covariance-weighted rate estimate; the encoder rate variance is
        # intentionally inflated for possible slip. Heading below is an independent
        # synthetic compass-aided observation, not an integral of this same gyro.
        wv = W_VAR + 0.065**2
        rate_var = 1/(1/wv + 1/GYRO_VAR)
        wz = rate_var*(w/wv + gyro/GYRO_VAR)
        m = self.x[2]+wz*dt/2
        a = np.array([[1,0,-v*dt*sin(m)],[0,1,v*dt*cos(m)],[0,0,1]])
        b = np.array([[dt*cos(m),-v*dt*dt*sin(m)/2],
                      [dt*sin(m),v*dt*dt*cos(m)/2],[0,dt]])
        self.x = step(self.x,v,wz,dt)
        q = b@np.diag([V_VAR+0.014**2,rate_var])@b.T + np.diag([2e-5,2e-5,2e-5])*dt
        self.p = a@self.p@a.T + q
        if heading is not None:
            innovation = wrap(heading-self.x[2])
            s = self.p[2,2]+HEADING_VAR
            if innovation**2 / s <= GATE:
                k = self.p[:,2]/s
                self.x += k*innovation
                self.x[2] = wrap(self.x[2])
                h=np.array([[0.,0.,1.]])
                j=np.eye(3)-k[:,None]@h
                self.p=j@self.p@j.T + HEADING_VAR*np.outer(k,k)
                self.accepted+=1
            else:
                self.rejected+=1
        self.p=(self.p+self.p.T)/2
        return self.x.copy()

def replay(seed=7, profile='biased', steps=800):
    simulator, fusion = Simulator(seed,profile),EKF()
    rows = []
    for _ in range(steps):
        s = simulator.advance()
        x=fusion.update(s.v,s.w,s.gyro,s.heading)
        rows.append((s.t,*s.truth,*s.wheel,*x,
                     hypot(*(s.truth[:2]-s.wheel[:2])),
                     hypot(*(s.truth[:2]-x[:2]))))
    arr=np.asarray(rows)
    return arr, {'wheel_rmse_m':float(np.sqrt(np.mean(arr[:,-2]**2))),
                 'fused_rmse_m':float(np.sqrt(np.mean(arr[:,-1]**2))),
                 'wheel_final_error_m':float(arr[-1,-2]),
                 'fused_final_error_m':float(arr[-1,-1]),
                 'heading_accepted':fusion.accepted,'heading_rejected':fusion.rejected}
