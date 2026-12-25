# ascent-nav

**A GPS-loss position aid for digital-FPV drones — runnable on-device, backed by simulation.**

When a drone loses GPS, this produces a 2-D position fix from signals that survive the outage: the
**RF link-range** to the ground station (a radio measurement, independent of GPS) and **dead-reckoning**
from the flight controller's attitude and speed over standard MAVLink — fused in an extended Kalman
filter that reports position with an honest uncertainty radius.

Two layers:

- **[`onboard/`](onboard/)** — a small C daemon that runs on the goggle/receiver and does exactly that,
  live. Cross-builds for the device (aarch64), reads real MAVLink, emits a fix each step. **This is the
  thing you run.**
- **[`sims/`](sims/)** — Monte-Carlo studies that validate the method and extend it: adding **FPV visual
  odometry** (ground speed straight from the camera frames) tightens the fix to **~8 m under a loiter,
  with no map match**, and the studies map exactly where it works and where it doesn't.

Independent R&D by TelaMechanica. It consumes standard ArduPilot/MAVLink telemetry and TelaMechanica's
own open [`ascent-picker`](https://github.com/TelaMechanica/ascent-picker) telemetry interface; the
navigation method, filter and analysis are original to this project.

---

## How it works

```mermaid
%%{init:{'theme':'base','themeVariables':{'fontFamily':'ui-monospace,SFMono-Regular,Menlo,Consolas,monospace','primaryColor':'#f4efe4','primaryBorderColor':'#55637a','primaryTextColor':'#20283a','lineColor':'#55637a','fontSize':'14px'}}}%%
flowchart LR
  IMU["attitude dead-reckoning<br/>(MAVLink ATTITUDE)"] -->|"heading + motion · drifts"| EKF["fusion EKF"]:::accent
  RF["RF link-range<br/>to ground station"] -->|"radial ring · GPS-independent"| EKF
  VO["FPV visual odometry<br/>(forward camera, frame-to-frame)"] -->|"ground speed · map-independent"| EKF
  EKF --> FIX["position + heading<br/>+ covariance radius"]:::pos
  classDef accent fill:#f4efe4,stroke:#c2560f,stroke-width:2px,color:#20283a;
  classDef pos fill:#f4efe4,stroke:#5b7a1e,stroke-width:2px,color:#20283a;
```

Three GPS-independent signals, each insufficient alone, cover each other's gaps:

| Source | Gives | Weakness alone |
|---|---|---|
| attitude dead-reckoning (`ATTITUDE`) | heading + incremental motion | drifts without bound |
| RF link-range | radial distance — a ring | 1-D, no bearing |
| FPV visual odometry | ground speed, map-independent | needs height (scale) + texture |

The key move: the camera is a **speed sensor**, not a map-matcher. Measuring how fast the ground slides
past is easy and works wherever there's texture; matching the view to a stored map is not (see *What
doesn't work*). Speed + range + a maneuver collapses the ring to a point:

```
one range                                        →  aircraft lies on a ring (bearing unknown)
+ a maneuver that changes bearing + another range →  the rings intersect → a point
straight at / away from the station               →  bearing never changes → ring never collapses
```

## Run it (`onboard/`)

```mermaid
%%{init:{'theme':'base','themeVariables':{'fontFamily':'ui-monospace,SFMono-Regular,Menlo,Consolas,monospace','primaryColor':'#f4efe4','primaryBorderColor':'#55637a','primaryTextColor':'#20283a','lineColor':'#55637a','fontSize':'14px'}}}%%
flowchart TD
  TAP["ascent-picker telemetry ring<br/>/tmp/ascent_ttyS2_rx.ring"] -->|MAVLink bytes| PARSE["MAVLink parser<br/>ATTITUDE · VFR_HUD · GPS_RAW_INT · GLOBAL_POSITION_INT"]
  DIST["RF range source<br/>(emitted Distance)"] -->|"range (m)"| EKF
  PARSE -->|"heading · speed · GPS fix"| EKF["range + dead-reckoning EKF"]:::accent
  EKF --> OUT["JSON fix per step<br/>px · py · radius_m · mode"]:::pos
  classDef accent fill:#f4efe4,stroke:#c2560f,stroke-width:2px,color:#20283a;
  classDef pos fill:#f4efe4,stroke:#5b7a1e,stroke-width:2px,color:#20283a;
```

```bash
cd onboard
make test     # validate the MAVLink parser (vs pymavlink) + replay the filter
make cross    # static aarch64 binary for the goggle
./build/ascent_nav_localizer --ring /tmp/ascent_ttyS2_rx.ring --distance-file /tmp/ascent_distance_m
```

**Proven today:** MAVLink v1/v2 parse against authoritative reference frames (1150/0), the EKF, the full
replay (a loiter converges to ~7 m, a radial control stays ~30 m — the observability result), and a clean
cross-build for the device. **Not yet proven:** running on a powered goggle — the live path is
bench-unverified. Details and bring-up steps in [`onboard/README.md`](onboard/README.md).

## The research behind it (`sims/`)

Pure Python + numpy; each prints its own table.

```bash
pip install -r requirements.txt
python3 sims/range_only_localization_sim.py   # RF range + dead-reckoning (the onboard method)
python3 sims/fpv_vo_groundspeed_sim.py        # ground speed from FPV frames
python3 sims/end_to_end_nomap_sim.py          # full no-map chain: VO speed → RF-range EKF
```

**Ground speed from FPV frames** — warp consecutive frames to nadir (known attitude + FOV), measure the
pixel displacement, scale by height. Accuracy ~6% to 200 m AGL, ~15% at 400 m; the dominant error is the
height scale, not the flow. No low-altitude floor (unlike a PMW3901-class sensor).

**Range-only localization** — a single ground station + dead-reckoning collapses the ring **only with
trajectory diversity** (radial flight is unobservable) and **only as well as the velocity** (a realistic
GPS-independent velocity → ~5–15 m; a velocity frozen at GPS loss → catastrophic on turns).

**End-to-end no-map fix** — feeding FPV-VO speed into the range EKF; median final error (RF σ = 6 m):

| alt AGL | arc (loiter) | zigzag | tangential | radial (control) |
|---:|---:|---:|---:|---:|
| 50 m  | **7.6** | 23.7 | 18.1 | 65.2 |
| 100 m | **8.1** | 27.8 | 25.1 | 30.6 |
| 400 m | **9.5** | 36.0 | 21.2 | 45.1 |
| 800 m | 14.2 | 44.5 | 42.4 | 68.0 |

A smooth loiter gives a single-digit-metre fix to ~400 m AGL with no map — and a loiter is the natural
GPS-loss failsafe behaviour anyway. The EKF design is in [`docs/fusion-design.md`](docs/fusion-design.md).

## What doesn't work

The original idea was to localize by matching the live camera to stored overhead map tiles. Against real
cross-date imagery it fails: look-alike terrain produces confident *wrong* matches, and the only
configuration accurate enough to avoid that is far too slow for an embedded target. The geometry is
tractable; the **appearance gap** (date/season/lighting/sensor differences between camera and map) is the
wall. That negative is *why* the camera is used for speed, not position. Map-matching is at best an
occasional refinement, never the critical path.

## Scope & honest limits

- **Target:** ArduPilot/ArduCopter airframes with standard MAVLink telemetry routed to the link.
- **Onboard localizer:** validated in simulation and cross-builds for the device; **not yet run on
  powered hardware.** A ~100 m transient can occur right after GPS loss before the range reins the
  dead-reckoning in; the covariance radius reflects it.
- **FPV-VO + no-map fusion:** simulation only so far — the richer version to build on top of the runnable
  localizer.
- **RF range figures** (~6–11 m 1-σ, ~150 ms, ~4 m close-range floor) come from a recorded comparison
  against ArduPilot's distance-to-home; validating persistence through a real GPS outage is an open item.

## References

- [ArduPilot](https://ardupilot.org/) / [MAVLink](https://mavlink.io/) — the telemetry this consumes.
- Classical monocular **visual odometry** / **optical-flow** — the speed-from-flow and scale-from-height basis.

## License

MIT — see [LICENSE](LICENSE). Contributions, replications and counter-results welcome.
