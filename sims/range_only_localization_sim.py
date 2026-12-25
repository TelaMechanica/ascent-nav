#!/usr/bin/env python3
"""
Range-only localization: can an RF link-range measurement + a dead-reckoning velocity
collapse the 1-D range ring to a 2-D position WITHOUT vision?

Setup:
  * RF range noise ~6 m (sigma, best case) to ~11 m (pooled), update ~150 ms. These figures
    come from a recorded comparison of a digital-FPV-link reported range against ArduPilot's
    GPS distance-to-home (agreement during GPS availability; see README.md "RF range").
  * The dead-reckoning velocity is the WEAK LINK during GPS loss: a receiver that forwards
    only GPS-derived own-ship telemetry (position/groundspeed/heading) freezes that velocity
    when GPS is lost. So we test how localization degrades as the velocity estimate degrades.

EKF: state p=[px,py]; control = velocity estimate u; predict p+=u*dt (+process noise);
range update z=||p-beacon||+noise, H = unit radial. Beacon (ground station) at origin.

Honesty: a single ranging beacon makes 2-D position observable ONLY with trajectory diversity
(bearing change) AND a usable velocity baseline. Radial flight or a dead velocity feed -> ring
does not collapse. This sim quantifies both.

Monte-Carlo simulation; numpy only. Not hardware-validated.
"""
import numpy as np
RNG = np.random.default_rng(20261224)

DT = 0.15                      # s, ~150 ms range cadence
T  = 90.0                      # s
N  = int(T/DT)

def trajectory(kind):
    """Return array of true positions [N,2] and true velocities [N,2], beacon at origin."""
    p = np.zeros((N,2)); v = np.zeros((N,2))
    if kind == 'radial':                      # straight away from beacon -> bearing constant
        p0 = np.array([80.,0.]); vel = np.array([12.,0.])
        for k in range(N): p[k]=p0+vel*DT*k; v[k]=vel
    elif kind == 'tangential':                # crossing pass -> bearing sweeps
        p0 = np.array([300.,-140.]); vel = np.array([0.,12.])
        for k in range(N): p[k]=p0+vel*DT*k; v[k]=vel
    elif kind == 'arc':                       # offset arc -> range AND bearing vary (good diversity)
        c=np.array([250.,0.]); r=130.; w=2*np.pi/70.
        for k in range(N):
            a=w*DT*k; p[k]=c+r*np.array([np.cos(a+np.pi),np.sin(a+np.pi)])
            v[k]=r*w*np.array([-np.sin(a+np.pi),np.cos(a+np.pi)])
    elif kind == 'zigzag':                    # forward + periodic lateral -> realistic FPV diversity
        p0=np.array([120.,-60.]); k=0; pos=p0.copy()
        for k in range(N):
            vel=np.array([11., 9.*np.sign(np.sin(2*np.pi*DT*k/14.))])
            pos=pos+vel*DT; p[k]=pos; v[k]=vel
    return p, v

def dr_velocity(vtrue, kind):
    """Velocity estimate fed to the filter, modeling GPS-loss degradation."""
    u = vtrue.copy()
    if kind == 'perfect':
        return u
    if kind == 'coast':
        # FC inertial velocity coasts and drifts after GPS loss: random-walk bias grows with time
        bias = np.zeros(2); out = np.zeros_like(u)
        for k in range(len(u)):
            bias += RNG.normal(0, 0.06, 2)          # ~ m/s per sqrt-step random walk
            out[k] = u[k] + bias + RNG.normal(0,0.1,2)
        return out
    if kind == 'heading_speed':
        # attitude (heading) good, but speed only assumed (airspeed/last-GPS) with 15% error + wander
        out = np.zeros_like(u)
        spd_err = RNG.normal(1.0, 0.15)             # fixed proportional speed bias
        for k in range(len(u)):
            sp = np.linalg.norm(u[k]); hd = u[k]/max(sp,1e-6)
            out[k] = hd*sp*spd_err + RNG.normal(0,0.3,2)
        return out
    if kind == 'frozen':
        # GPS-derived velocity FROZEN at loss instant (what a GPS-only telemetry forward gives)
        return np.tile(u[0], (len(u),1))

def run_once(ptrue, vtrue, dr_kind, sig_r, use_range):
    u = dr_velocity(vtrue, dr_kind)
    # init: wrong by ~60 m, large covariance (ambiguous ring)
    est = ptrue[0] + RNG.normal(0, 45, 2)
    P = np.diag([80.**2, 80.**2])
    q_vel = {'perfect':0.15,'coast':0.5,'heading_speed':0.8,'frozen':1.2}[dr_kind]  # process std m/s
    errs=[]
    for k in range(N):
        est = est + u[k]*DT
        P = P + (q_vel*DT)**2*np.eye(2) + 0.01*np.eye(2)
        if use_range:
            d = np.linalg.norm(est)                      # beacon at origin
            if d>1e-3:
                H = (est/d).reshape(1,2)
                z = np.linalg.norm(ptrue[k]) - 1.0 + RNG.normal(0,sig_r)  # -1 m bias removed
                z = max(z, 4.0)                            # close-range floor (not hit here)
                S = H@P@H.T + sig_r**2
                K = (P@H.T)/S
                est = est + (K.flatten()*(z - d))
                P = (np.eye(2)-K@H)@P
        errs.append(np.linalg.norm(est-ptrue[k]))
    return np.mean(errs[-int(0.1*N):])                    # final-10% mean error

def mc(kind, dr_kind, sig_r, use_range, runs=40):
    out=[]
    for _ in range(runs):
        pt, vt = trajectory(kind)
        out.append(run_once(pt, vt, dr_kind, sig_r, use_range))
    return np.median(out)

print("Range-only localization: final position error (median of 40 MC runs), metres")
print("beacon at origin; range cadence 150 ms; init error ~45 m, init ring sigma 80 m\n")
trajs=['radial','tangential','arc','zigzag']
drs=['perfect','coast','heading_speed','frozen']
for sig_r in (6.0, 11.0):
    print(f"=== RF range sigma = {sig_r:.0f} m ===")
    print(f"{'trajectory':<12}{'DR-only':>9} | " + " ".join(f"{d:>12}" for d in drs))
    print(f"{'':12}{'(no range)':>9} | " + " ".join(f"{'range+'+d[:7]:>12}" for d in drs))
    for kind in trajs:
        dro = mc(kind,'coast',sig_r,use_range=False)       # DR-only drift baseline (coast)
        row = [mc(kind,d,sig_r,use_range=True) for d in drs]
        print(f"{kind:<12}{dro:>9.1f} | " + " ".join(f"{r:>12.1f}" for r in row))
    print()
print("Reading: a value near the init error (~45 m) or the DR-only column = ring did NOT collapse.")
print("A small value (<~15 m) = range+DR resolved 2-D position (ring collapsed).")
