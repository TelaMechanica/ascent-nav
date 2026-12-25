# ascent-nav

**Open R&D: GPS-denied drone positioning from RF link-range + FPV visual odometry.**

A small, reproducible study of whether a drone that has lost GPS can still produce a
useful 2-D position fix using only things it already has on a digital-FPV link — the
link-range estimate to the ground station, and the FPV camera video — fused with the
flight controller's attitude. No map, no extra sensors, no rangefinder.

The headline: **a smooth loiter/orbit yields an ~8 m position fix up to ~400 m AGL with
no map match at all**, from RF range + camera-derived ground speed alone. This is the
interesting result, and it sidesteps the part of the problem that *doesn't* work (matching
the live camera to stored map tiles — see "What doesn't work" below).

Everything here is **Monte-Carlo simulation grounded in a published error budget** — it is
R&D, not a hardware-validated product. The point is to share the method, the numbers, and
the honest negatives so others can build on or shoot holes in it.

---

## The idea

During GPS loss, three GPS-independent signals are each individually insufficient but
jointly useful:

| Source | Gives you | On its own |
|---|---|---|
| **IMU / attitude dead-reckoning** (FC EKF, MAVLink `ATTITUDE`) | heading + incremental motion | drifts without bound |
| **RF link-range** (ground-station distance estimate) | a *ring* — radial distance only | 1-D, no bearing |
| **FPV visual odometry** (frame-to-frame flow) | *ground speed*, map-independent | needs scale (height) + texture |

Note the reframing: the camera is used as a **speed sensor**, not a localizer. Matching the
view to a map is hard (appearance changes with date/season/sensor); measuring how fast the
ground slides past is comparatively easy and works wherever there's texture. That speed,
plus the RF range ring, plus a maneuver, is enough to collapse the ring to a point.

## What's here

| File | What it shows |
|---|---|
| `sims/fpv_vo_groundspeed_sim.py` | FPV-frame visual odometry ground-speed accuracy vs altitude |
| `sims/range_only_localization_sim.py` | can RF range + dead-reckoning localize *without* vision? |
| `sims/end_to_end_nomap_sim.py` | the full no-map chain: FPV-VO speed → RF-range EKF → 2-D fix |
| `docs/fusion-design.md` | the EKF design that combines all three into one estimate |
| `onboard/` | **the runnable localizer** — reads real MAVLink + RF range and produces a live GPS-loss fix |

All three are pure Python + numpy and print their own result tables:

```bash
pip install -r requirements.txt
python3 sims/fpv_vo_groundspeed_sim.py
python3 sims/range_only_localization_sim.py
python3 sims/end_to_end_nomap_sim.py
```

---

## Results

### 1. Ground speed from FPV frames (`fpv_vo_groundspeed_sim.py`)

Warp two consecutive frames to a common nadir view (inverse perspective mapping, using the
known attitude + FOV), measure the pixel displacement, scale to metres by the ground sample
distance (height ÷ focal length). Metric scale comes from **barometric height-above-takeoff**
(GPS-independent); the simulation shows this is the robust scale source and the dominant
error term — recovering scale from the RF range-rate instead **does not work** (too coarse/slow).

| alt AGL (m) | ground-speed error |
|---:|---:|
| 25–100 | ~6 % |
| 200 | ~9 % |
| 400 | ~15 % |
| 800 | ~26 % |

Error decomposition at 100 m: **height-scale 5.2 %** (dominant) > de-rotation 3.2 % > dt bias
1.6 % > flow pixel noise 1.1 %. Unlike a small onboard optical-flow sensor, this has **no
low-altitude floor** — the FPV camera resolves ground texture at height; the ceiling is set
by de-rotation accuracy (how well FC attitude *rates* remove rotational flow).

### 2. Range-only localization (`range_only_localization_sim.py`)

Can a *single* ranging ground station plus a dead-reckoning velocity triangulate 2-D position
over time, with no vision? Yes — **conditionally**:

- **Trajectory diversity is required.** Flying straight at/away from the station (radial) is
  near-unobservable (~25 m even with perfect velocity) — the bearing never changes. The
  aircraft must maneuver.
- **Velocity quality is the binding constraint.** With a realistic GPS-independent velocity
  (attitude heading + an assumed/airspeed magnitude) it reaches ~5–15 m on diverse paths;
  a coasting inertial velocity drifts to ~30–40 m; a velocity *frozen* at the moment of GPS
  loss is catastrophic on turns (~200 m+).

### 3. End-to-end no-map fix (`end_to_end_nomap_sim.py`)

Feed the FPV-VO ground speed (with its altitude-dependent error) into the RF-range EKF.
Median final position error (m), RF σ = 6 m:

| alt AGL | arc (smooth turn) | zigzag | tangential | radial (control) |
|---:|---:|---:|---:|---:|
| 50 m  | **7.6** | 23.7 | 18.1 | 65.2 |
| 100 m | **8.1** | 27.8 | 25.1 | 30.6 |
| 200 m | **7.5** | 28.2 | 22.3 | 49.3 |
| 400 m | **9.5** | 36.0 | 21.2 | 45.1 |
| 800 m | 14.2 | 44.5 | 42.4 | 68.0 |

**Takeaways:** (a) a smooth sustained turn gives a single-digit-metre fix to ~400 m AGL with
no map; (b) trajectory shape is the operational lever — loiter/orbit wins, which is the
natural GPS-loss-failsafe behaviour anyway; (c) radial run-out is the negative control and
fails, as the observability analysis predicts.

---

## What doesn't work (the honest negative)

The original idea was to localize by **matching the live camera view to stored overhead map
tiles**. In testing against real cross-date imagery this fails: look-alike terrain produces
confident *wrong* matches, and the one configuration accurate enough to avoid that is far too
slow for an embedded target. The geometry (perspective correction) is tractable; the
**appearance gap** — the live camera and the stored map differ in date, season, lighting and
sensor — is the wall. That negative result is *why* this project uses the camera as a speed
sensor instead of a localizer. The map-matching path is best treated as an optional refinement
that occasionally snaps the estimate tighter, never the critical path.

## Runnable on-device localizer (`onboard/`)

The sims above are the *why*; [`onboard/`](onboard/) is the *thing you run*. It's a
small C daemon for an Ascent VRX Pro / MAX-class goggle that reads real MAVLink
telemetry (heading + ground speed) from the public ascent-picker telemetry ring,
reads the RF link-range the firmware already emits, runs the same range +
dead-reckoning EKF, and prints a live GPS-loss position fix with a covariance
radius. Build with `make` (host) or `make cross` (aarch64); `make test` validates
the MAVLink parser against authoritative **pymavlink** frames and replays a known
trajectory through the real filter.

It is **validated in simulation and cross-builds for the target, but has not yet
run on a powered goggle** — see [`onboard/README.md`](onboard/README.md) for exactly
what's proven and the bench bring-up checklist.

## Design

`docs/fusion-design.md` sketches the EKF that merges IMU dead-reckoning (continuous backbone),
the RF range update (shrinks the ring radially), and an opportunistic visual fix (collapses the
ring to a point when it passes a self-trust gate). The displayed uncertainty is the filter's
own covariance, not a fixed radius.

## Scope, assumptions, and limits

- **Simulation, not hardware.** These are Monte-Carlo studies over an error budget. They size
  the concept and locate the failure modes; they do **not** prove it on a real airframe.
- **Target class.** ArduPilot/ArduCopter airframes exposing standard MAVLink telemetry
  (`ATTITUDE` for attitude + rates, a barometric height, and a GPS-independent velocity/airspeed
  source). The ground-side needs access to decoded video frames and a link-range estimate.
- **The RF range figures** (~6–11 m 1-σ, ~150 ms cadence, small near bias, ~4 m close-range
  floor) come from a recorded comparison of a digital-FPV-link reported range against ArduPilot's
  GPS distance-to-home *during GPS availability*. That sizes the ring; it does not by itself prove
  the range stays valid through a real GPS outage — that's an open validation item.
- **What would validate it:** a logged flight (FPV video + synchronized ArduPilot telemetry +
  camera intrinsics/mount) over textured ground with a loiter, GPS enabled so its own velocity is
  the ground truth the estimator is scored against (the estimator never uses GPS).

## Related work / prior art

Frame access and on-device compute on digital-FPV goggles is an active open area; this project
builds on the general availability of decoded frames + FC telemetry demonstrated by those
communities rather than any one platform's internals:

- [ArduPilot](https://ardupilot.org/) / [MAVLink](https://mavlink.io/) — the attitude, height and
  velocity telemetry this method consumes.
- [fpvOS](https://github.com/gehee/fpvOS), [PandoraOS](https://github.com/PandorasBuechse/PandoraOS),
  [AnalogAscention](https://github.com/abdukir/AnalogAscention) — open firmware for digital-FPV
  hardware (video decode/display pipeline, NPU, frame handling).
- Classical monocular **visual odometry** and **optical-flow** literature for the speed-from-flow
  core and the metric-scale-from-height relationship.

## License

MIT — see [LICENSE](LICENSE). Contributions, replications and counter-results welcome.
