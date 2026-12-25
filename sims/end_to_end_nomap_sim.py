#!/usr/bin/env python3
"""
END-TO-END "no-map" GPS-loss position fix (ArduCopter + MAVLink):
  FPV-frame visual odometry -> ground-speed VECTOR (altitude-dependent error)
  -> dead-reckoning input to an RF-range EKF (single ground-station beacon)
  -> 2-D position, WITHOUT any map match.

Chains the two prior sims self-consistently:
  * VO speed error vs altitude from fpv_vo_groundspeed_sim.py (same constants):
      systematic% ~ sqrt(height8%^2 + derot(h)^2 + dt_bias2%^2)   [per flight]
      random%     ~ sqrt(flow(h)^2 + dt_jit3%^2)                  [per step]
    where derot and flow scale with altitude because per-frame displacement ~ 1/h.
  * heading of the VO velocity from MAVLink ATTITUDE yaw (+flow-direction noise).
  * RF range: sigma 6 m, 150 ms cadence, -1 m bias removed (from the recorded range comparison).
Radial flight included as the negative control (near-unobservable regardless).

Monte-Carlo simulation; numpy only. Not hardware-validated. See README.md.
"""
import numpy as np
RNG = np.random.default_rng(20261224)

# --- camera / VO constants (identical to fpv_vo_groundspeed_sim.py) ---
W=1280; HFOV=90.0; f=(W/2)/np.tan(np.radians(HFOV)/2); FPS=30.0; dt_f=1.0/FPS
sigma_px=0.35; Nf=80; sigma_px_eff=sigma_px/np.sqrt(Nf)
derot_bias_px=0.10; h_err_frac=0.08; dt_bias_frac=0.02; dt_jit_frac=0.03
VNOM=12.0

def vo_speed_sigmas(h):
    """Return (systematic_frac, random_frac) of the VO ground-speed estimate at altitude h."""
    disp_px = VNOM*dt_f*f/h
    derot_frac = derot_bias_px/disp_px
    flow_frac  = sigma_px_eff/disp_px
    sys = np.sqrt(h_err_frac**2 + derot_frac**2 + dt_bias_frac**2)
    rnd = np.sqrt(flow_frac**2 + dt_jit_frac**2)
    return sys, rnd

# --- trajectories (same as range_only_localization_sim.py) ---
DT=0.15; T=90.0; N=int(T/DT)
def trajectory(kind):
    p=np.zeros((N,2)); v=np.zeros((N,2))
    if kind=='radial':
        p0=np.array([80.,0.]); vel=np.array([12.,0.])
        for k in range(N): p[k]=p0+vel*DT*k; v[k]=vel
    elif kind=='tangential':
        p0=np.array([300.,-140.]); vel=np.array([0.,12.])
        for k in range(N): p[k]=p0+vel*DT*k; v[k]=vel
    elif kind=='arc':
        c=np.array([250.,0.]); r=130.; w=2*np.pi/70.
        for k in range(N):
            a=w*DT*k; p[k]=c+r*np.array([np.cos(a+np.pi),np.sin(a+np.pi)])
            v[k]=r*w*np.array([-np.sin(a+np.pi),np.cos(a+np.pi)])
    elif kind=='zigzag':
        pos=np.array([120.,-60.])
        for k in range(N):
            vel=np.array([11.,9.*np.sign(np.sin(2*np.pi*DT*k/14.))]); pos=pos+vel*DT; p[k]=pos; v[k]=vel
    return p,v

SIG_R=6.0
def run_once(kind, h):
    pt,vt = trajectory(kind)
    sys_s, rnd_s = vo_speed_sigmas(h)
    s_sys = RNG.normal(0, sys_s)                 # per-flight speed scale error
    hd_sys = np.radians(RNG.normal(0, 1.5))      # per-flight ATTITUDE yaw bias (deg)
    est = pt[0] + RNG.normal(0,45,2); P=np.diag([80.**2,80.**2])
    q = 0.4 + 2.5*sys_s                          # process noise grows with VO speed error
    errs=[]
    for k in range(N):
        # VO velocity: scale true velocity by (1+speed err), rotate by heading err
        scale = 1 + s_sys + RNG.normal(0, rnd_s)
        hd = hd_sys + np.radians(RNG.normal(0,1.5))
        c,s=np.cos(hd),np.sin(hd); Rm=np.array([[c,-s],[s,c]])
        u = Rm @ (vt[k]*scale)
        est = est + u*DT; P = P + (q*DT)**2*np.eye(2) + 0.01*np.eye(2)
        d=np.linalg.norm(est)
        if d>1e-3:
            Hm=(est/d).reshape(1,2)
            z=max(np.linalg.norm(pt[k])-1.0+RNG.normal(0,SIG_R),4.0)
            S=Hm@P@Hm.T+SIG_R**2; K=(P@Hm.T)/S
            est=est+K.flatten()*(z-d); P=(np.eye(2)-K@Hm)@P
        errs.append(np.linalg.norm(est-pt[k]))
    return np.mean(errs[-int(0.1*N):])

def mc(kind,h,runs=50): return np.median([run_once(kind,h) for _ in range(runs)])

print("END-TO-END no-map GPS-loss fix: FPV-VO speed -> RF-range EKF")
print("median final position error (m), 50 MC runs, RF sigma 6 m, beacon at origin\n")
alts=[50,100,200,400,800]; trajs=['arc','zigzag','tangential','radial']
print(f"{'alt AGL':<9}{'VO speed err%':>14} | "+" ".join(f"{t:>11}" for t in trajs))
for h in alts:
    sy,rn=vo_speed_sigmas(h); tot=np.sqrt(sy**2+rn**2)*100
    row=[mc(t,h) for t in trajs]
    print(f"{h:<9}{tot:>13.0f}% | "+" ".join(f"{r:>11.1f}" for r in row))
print("\narc/zigzag/tangential = diverse trajectories (observable); radial = negative control.")
print("Compare: bare RF ring ~6-11 m radial (no bearing); visual IPM map-fix ~3 m when it locks.")
