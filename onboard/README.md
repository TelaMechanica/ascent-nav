# ascent-nav / onboard — runnable GPS-loss localizer

A small receiver-side daemon that produces a **2-D position fix during GPS loss**
on an Ascent VRX Pro / MAX-class goggle, from two things the system already has:

- **RF link-range** to the ground station — a GPS-independent radio measurement
  that keeps reading after the aircraft loses GPS.
- **Dead-reckoning** from the flight controller's `ATTITUDE` + `VFR_HUD`
  (heading + ground speed), decoded from standard MAVLink.

These are fused in a 2-D range + dead-reckoning EKF (the `range_only` method from
the top-level sims), and the daemon prints a position fix + an honest covariance
radius each step. **Scope: ArduPilot/ArduCopter airframes with MAVLink telemetry.**

This is the *runnable* counterpart to the simulations in the repo root — same
filter, now reading real inputs on the device.

```mermaid
%%{init:{'theme':'base','themeVariables':{'fontFamily':'ui-monospace,SFMono-Regular,Menlo,Consolas,monospace','primaryColor':'#f4efe4','primaryBorderColor':'#55637a','primaryTextColor':'#20283a','lineColor':'#55637a','fontSize':'14px'}}}%%
stateDiagram-v2
  [*] --> no_anchor
  no_anchor --> gps: first GPS fix (set origin)
  gps --> deadreckon: GPS lost
  deadreckon --> gps: GPS restored (re-anchor)
  gps: gps — fix tracks GPS, origin anchored
  deadreckon: deadreckon — RF range + attitude/speed dead-reckoning
  no_anchor: no_anchor — never had GPS, cannot localize yet
```

## What it reads, and why that's safe

| Input | Source | Notes |
|---|---|---|
| MAVLink telemetry | the public **ascent-picker** shared-memory ring (`/tmp/ascent_ttyS2_rx.ring`) | read-only consumer of an already-published interface; never opens, owns or restarts any stock process |
| RF range | pluggable; default parses the **value the firmware already emits** (`Distance:%dm`) | no baseband/ioctl call — reads an existing output |

The telemetry ring is the interface published in `ascent-picker`
(`ascent_ring.h`). This daemon vendors a minimal, independent reader matching
that documented layout. The range source is an abstraction (`read_distance_file`)
so a fresher adapter can be dropped in without changing the core.

## Build

```bash
make            # host build  -> build/ascent_nav_localizer
make cross      # aarch64 MAX/Pro build (static) -> build/ascent_nav_localizer.aarch64
make test       # host build + offline replay test (needs python3 + pymavlink)
```

## Run (on the goggle)

```bash
# telemetry tap must be loaded (see ascent-picker); then, as a DISTINCT process,
# NOT by restarting any stock service:
./ascent_nav_localizer --ring /tmp/ascent_ttyS2_rx.ring \
                       --distance-file /tmp/ascent_distance_m \
                       --range-sigma 6 --hz 5
# emits one JSON fix per step:
# {"t_ms":...,"mode":"gps|deadreckon|no_anchor","px":..,"py":..,"radius_m":..,"range_m":..,"gps_fix":..}
```

`px,py` are metres in a local frame whose origin is the ground station
(approximated by the launch/home point); `radius_m` is the 95% covariance bound.
While GPS is healthy the fix tracks GPS and re-anchors; when GPS drops it switches
to range + dead-reckoning.

## Validation (what's proven, and what isn't)

Run `make test`. It uses **pymavlink** to generate authoritative MAVLink frames
and a known trajectory (GPS valid, then lost with a biased GPS-independent
velocity), then replays them through the real parser + EKF:

```
[PASS] MAVLink frames decoded (arc/radial)      1150/0, 0 bad  -> wire-compat
[PASS] No bad/garbage frames
[PASS] Arc fix converges (<15 m steady)         steady ~7 m
[PASS] Radial is the weak control (>20 m)       steady ~30 m
[PASS] Observability ordering radial>>arc
```

- **Proven on the host:** MAVLink v1/v2 parse + CRC against reference frames; the
  EKF; the full replay chain; a clean **aarch64 static build** for the target.
- **Honest limitation — post-GPS-loss transient:** right after GPS drops, the fix
  can briefly swing (~up to 100 m in the test's worst step) before the range reins
  the dead-reckoning back in over ~15–20 s. The covariance radius reflects this.
  Smooth maneuvering (loiter/orbit) converges; straight radial run-out stays weak
  (unobservable cross-track) — matching the observability analysis in the root sims.
- **NOT yet proven — on the actual powered goggle.** This has **not** run on a MAX
  or Pro. It needs the live telemetry tap and a live distance source, and the live
  path (ring attach, distance parse, timing) is **bench-unverified**. Treat it as a
  tested-in-simulation daemon that is ready for a bench bring-up, not a qualified
  feature.

## Bench bring-up checklist (when hardware is available)

1. Load the telemetry tap (ascent-picker) so `/tmp/ascent_ttyS2_rx.ring` exists.
2. Confirm the FC routes `ATTITUDE`, `VFR_HUD`, `GPS_RAW_INT`, `GLOBAL_POSITION_INT`
   over the link (run with `--hz 1` and watch `mode`/`gps_fix`).
3. Point `--distance-file` at a source carrying the emitted `Distance` value.
4. Run as a **distinct process**; do **not** restart `ar_ldy_gnd` / GlassesUI.
5. Fly a loiter through a GPS-denied segment; compare the fix against logged GPS.
