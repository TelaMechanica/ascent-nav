#!/usr/bin/env python3
"""
FPV-frame visual odometry for ground speed.

Computes GROUND SPEED from the decoded FPV camera frames themselves (frame-to-frame
visual odometry) rather than from an onboard optical-flow sensor (which is altitude-
limited and needs its own rangefinder). The FPV camera resolves ground texture at any
altitude; speed-from-flow is map-independent and compute-cheap (sparse frame-to-frame
flow, not a map match). Warp two consecutive frames to a common nadir (inverse
perspective mapping using the known attitude/FOV), measure pixel displacement, convert
to metres via the ground sample distance.

Measurement model (per frame pair):
  inter-frame ground displacement in px:  disp_px = v * dt * f / h   (f = focal px, h = height AGL)
  speed estimate: v_est = disp_meas_px * GSD_est / dt_est,  GSD_est = h_est / f
Error terms:
  * flow pixel noise sigma_px (texture + H.264/H.265 compression on the decoded stream),
    averaged over Nf tracked features + RANSAC -> effective sigma_px_eff; RANDOM
  * de-rotation residual: gyro-rate bias leaks rotational flow; removed with MAVLink ATTITUDE rates
  * SCALE error: h_est from barometric height-above-takeoff (no rangefinder) -> height % error; SYSTEMATIC
  * dt error: frame-timestamp jitter/latency on the decoded stream; part random, part systematic

Key altitude effect: disp_px = v*dt*f/h shrinks with altitude -> at high h the fixed pixel
noise dominates. Multi-frame integration (accumulate over K frames) recovers measurable
displacement at the cost of latency.

Monte-Carlo simulation; numpy only. Not hardware-validated. See README.md.
"""
import numpy as np
RNG = np.random.default_rng(20261224)

# camera / stream
W, H = 1280, 720
HFOV = 90.0
f = (W/2)/np.tan(np.radians(HFOV)/2)     # focal length in px (=640 for 90 deg)
FPS = 30.0
dt = 1.0/FPS

# error parameters (defaults; realistic for a decoded FPV stream over textured ground)
sigma_px = 0.35          # per-feature flow std (px) incl. compression artifacts
Nf = 80                  # tracked features surviving RANSAC over textured ground
sigma_px_eff = sigma_px/np.sqrt(Nf)       # aggregate displacement noise (px), RANDOM
derot_bias_px = 0.10     # residual rotational-flow bias after ATTITUDE de-rotation (px), SYSTEMATIC-ish
h_err_frac = 0.08        # baro height-above-takeoff error (fraction), SYSTEMATIC per flight
dt_bias_frac = 0.02      # systematic decode-timestamp latency error (fraction)
dt_jit_frac = 0.03       # per-frame dt jitter (fraction), RANDOM

def speed_error_pct(v, h, Kframes, mc=3000):
    """Return (median |err|%, displacement_px_per_frame) for K-frame-integrated VO speed."""
    disp1 = v*dt*f/h                      # true per-frame displacement, px
    errs=[]
    for _ in range(mc):
        # per-flight systematic draws
        h_est = h*(1+RNG.normal(0, h_err_frac))
        dt_bias = RNG.normal(0, dt_bias_frac)
        derot = RNG.normal(0, derot_bias_px)
        # integrate displacement over K frames (accumulate), flow noise adds in quadrature
        disp_true_K = disp1*Kframes
        disp_meas_K = disp_true_K + derot*Kframes + RNG.normal(0, sigma_px_eff*np.sqrt(Kframes))
        dt_eff = dt*Kframes*(1+dt_bias+RNG.normal(0, dt_jit_frac/np.sqrt(Kframes)))
        gsd_est = h_est/f
        v_est = disp_meas_K*gsd_est/dt_eff
        errs.append(abs(v_est-v)/v*100)
    return np.median(errs), disp1

print(f"FPV-VO ground-speed accuracy  (f={f:.0f}px, {W}x{H}, {FPS:.0f}fps, v=10 m/s)")
print(f"flow sigma {sigma_px}px/{Nf}feat -> {sigma_px_eff:.3f}px; baro height err {h_err_frac*100:.0f}%; "
      f"dt bias {dt_bias_frac*100:.0f}% jit {dt_jit_frac*100:.0f}%\n")
v = 10.0
print(f"{'alt AGL (m)':<12}{'disp px/frm':>12}{'err% K=1':>11}{'err% K=5':>11}{'err% K=10':>11}")
for h in (25, 50, 100, 200, 400, 800, 1500):
    d = v*dt*f/h
    e1,_ = speed_error_pct(v,h,1); e5,_ = speed_error_pct(v,h,5); e10,_ = speed_error_pct(v,h,10)
    print(f"{h:<12}{d:>12.2f}{e1:>11.1f}{e5:>11.1f}{e10:>11.1f}")

print("\n=== what dominates? (v=10, h=100 m, K=5) decompose ===")
# toggle each error source off
def iso(h_e, derot, flow, dtb):
    global h_err_frac, derot_bias_px, sigma_px_eff, dt_bias_frac
    sv=(h_err_frac,derot_bias_px,sigma_px_eff,dt_bias_frac)
    h_err_frac, derot_bias_px, sigma_px_eff, dt_bias_frac = h_e, derot, flow, dtb
    e,_=speed_error_pct(10,100,5); h_err_frac,derot_bias_px,sigma_px_eff,dt_bias_frac=sv; return e
base=iso(0.08,0.10,sigma_px/np.sqrt(Nf),0.02)
print(f"all on:                 {base:.1f}%")
print(f"height err only:        {iso(0.08,0,0,0):.1f}%")
print(f"flow pixel noise only:  {iso(0,0,sigma_px/np.sqrt(Nf),0):.1f}%")
print(f"de-rotation bias only:  {iso(0,0.10,0,0):.1f}%")
print(f"dt bias only:           {iso(0,0,0,0.02):.1f}%")

print("\n=== scale source: baro height (8%) vs RF range-rate recovered scale ===")
# RF range-rate gives metric radial speed; combined with flow DIRECTION recovers scale with
# accuracy ~ range-rate noise / (cos angle between velocity and line-of-sight).
# range noise ~6 m at 150 ms cadence -> range-rate noise ~ 6*sqrt(2)/0.15 ~ 57 m/s single-pair,
# but smoothed over ~2 s (13 samples) -> ~16 m/s... poor unless radial. Illustrate regimes:
for ang_deg, label in [(20,'near-radial (good)'),(60,'oblique'),(85,'near-tangential (degenerate)')]:
    cosang=np.cos(np.radians(ang_deg))
    rr_noise_smoothed = 6*np.sqrt(2)/0.15/np.sqrt(13)   # m/s after ~2s smoothing
    scale_err = rr_noise_smoothed/max(abs(10*cosang),1e-3)*100 if cosang>0.1 else float('inf')
    print(f"  flight {label:<26} scale err ~{scale_err:>6.0f}% of speed" if np.isfinite(scale_err)
          else f"  flight {label:<26} scale UNRECOVERABLE (velocity ~perpendicular to LOS)")
print("  => range-rate scale only helps on near-radial legs; baro height is the robust scale source.")
