# GPS-loss position fusion — design sketch

**Status:** design, not evidence. This specifies *how* the three GPS-independent sources
characterized in the sims combine into a single position estimate with an honest uncertainty.
It makes no feasibility claim beyond what the simulations establish; it is a target
architecture to build and validate, not a result.

## Why fusion (the three sources are complementary)

| Source | Rate | Constrains | Accuracy (modeled) | Weakness |
|---|---|---|---|---|
| **IMU dead-reckoning** | high, continuous | full 2-D + heading, *incrementally* | — | drift grows **unbounded** with time |
| **RF link-range** | continuous while linked | **radial distance** to ground station (a ring) | ~6 m 1-σ, ~9 m 95% | 1-D (no bearing); floor ~4 m; range-dependent |
| **Visual fix / VO** | opportunistic | ground **speed** always; full 2-D + heading *when a map lock survives the gate* | ~6–15% speed; ~3 m point *when it locks* | real-appearance lock rate unproven; needs attitude ≈≤2° |

No single source is a GPS replacement: IMU drifts, RF gives a ring not a point, vision is
intermittent. Together they cover each other's gaps.

## Telemetry inputs — ArduPilot / MAVLink

The "IMU" the ground side can use is whatever the flight controller forwards, not raw inertial
integration on the receiver:

- **`ATTITUDE` (msg 30)** — roll/pitch/yaw + rates from the FC EKF, continuous and
  **GPS-independent**. Needed both for the inverse-perspective warp and for dead-reckoning heading.
- **`GLOBAL_POSITION_INT` (33)** — lat/lon/alt + velocity + heading, but **GPS-derived**, so it
  drifts/freezes on GPS loss. Used only to re-anchor when GPS is healthy.
- **`LOCAL_POSITION_NED` (32)** / **`VFR_HUD` (74)** — the EKF velocity (coasts inertially after
  GPS loss) and airspeed/height. These give the dead-reckoning velocity and the barometric height
  that scales the visual odometry.

The FC's EKF does the real inertial integration; the receiver consumes its fused attitude/velocity
outputs. A GPS-only telemetry path is insufficient for GPS-loss dead-reckoning — its velocity
freezes at the moment of loss.

## Architecture — an EKF producing an estimate + covariance

**State** `x = [p_x, p_y, v_x, v_y, ψ (heading), b_gyro, b_accel]` in a local tangent frame
anchored at the last GPS fix (or an operator-seeded datum).

**Predict (every IMU/attitude sample):** strapdown dead-reckoning; covariance `P` grows with IMU
noise + bias instability. This is the continuous backbone; everything else is a correction.

**Update A — RF range (while linked):** nonlinear range measurement `h(x) = ||p − p_station||`.
- Subtract the small near bias; make the variance **range-dependent** (tighter at long range,
  dominated by the ~4 m floor below ~5 m) rather than constant; **reject** samples inside the
  close-range floor as uninformative.
- A range update shrinks covariance **radially** only; along-ring (tangential) uncertainty is
  untouched by any single range — which is why a maneuver (bearing diversity) is required.

**Update B — visual fix (only when a self-trust gate passes):** full `[p_x, p_y, ψ]` measurement.
- **Gate first (critical):** accept a map-match fix only when match quality (e.g. RANSAC inliers +
  score margin) clears the operating point. An un-gated visual update injects confident-wrong snaps
  on look-alike terrain — better to abstain than to snap wrong.
- Covariance from the geometry budget: inflate by attitude uncertainty (~5 m per degree);
  down-weight low-texture locks. A gated visual fix **collapses the ring to a point and resets drift.**
- Even when no map lock is available, the camera still contributes continuously as the **ground-speed**
  input to the dead-reckoning velocity (the no-map path).

**GPS priority:** a fresh GPS fix overrides and **re-anchors** the filter. The filter drives the
estimate only during a GPS gap; the first restored GPS frame resets it.

**Displayed radius = the filter's covariance, not a constant.** Publish the 95% position ellipse
(or its circular bound) from `P` each frame — an honest, shrinking-and-growing uncertainty that
reflects which sources are currently active, instead of a fixed placeholder radius.

## Degradation ladder (what the pilot sees)

1. **RF + visual + IMU:** point fix, radius a few m. Best case.
2. **RF + dead-reckoning (FPV-VO speed), no map lock — the no-map path.** A single ranging station
   plus own motion collapses the ring over time, **conditionally**: only with trajectory diversity
   (radial run-out is near-unobservable), and velocity quality is the binding constraint
   (~5–15 m under a maneuver). Gate on observability — publish a point only when recent bearing
   diversity + covariance support it, else fall back to the ring.
3. **Vision only, no RF link:** opportunistic point fixes between IMU-drift stretches; radius sawtooths.
4. **IMU only:** pure dead-reckoning; radius grows **unbounded** — show it honestly, do not cap it.

## What must be validated before this is real

1. **Real-appearance visual lock rate** under inverse-perspective warp (the gate's true recall).
2. **RF range validity/persistence through an actual GPS outage** (the sims size the ring from
   agreement during GPS availability, not from a real outage).
3. **On-device compute budget** — the filter is trivial; the warp + sparse match/flow is the cost.
4. **Frame access + telemetry decode + accurate frame timestamps** on the target platform.

Until item 1 gives a non-trivial lock rate, the **RF-ring + IMU + FPV-VO speed** subset (ladder
step 2) is the defensible near-term target — which is exactly what the end-to-end sim evaluates.
