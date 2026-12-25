# ascent-nav

**Keep a position fix after GPS loss — on an Ascent VRX, with the gear you already fly.**

If your aircraft loses GPS, `ascent-nav` still gives you a position (with an honest error radius) from
things an Ascent VRX setup already has — no second radio, no extra sensor on the aircraft, no map:

- the **RF link-range** the VRX measures to the aircraft (a radio distance that doesn't depend on GPS), and
- the flight controller's **attitude and speed** over MAVLink, for dead-reckoning.

It runs on the VRX itself (**Ascent VRX Max / Pro**, RK3568) and needs no other app. The research arm then
shows how adding your **own FPV camera as a ground-speed sensor** tightens the fix further — the next layer
to build on top.

Two parts:

- **[`onboard/`](onboard/)** — the thing you run: a small daemon for the VRX that reads MAVLink + the link
  range and prints a live position fix.
- **[`sims/`](sims/)** — the research behind it: where it works, where it doesn't, and the FPV-camera speed
  method that takes it to ~8 m with no map.

By TelaMechanica, for the Ascent platform — standalone, ArduPilot/ArduCopter aircraft.

---

## How it works

A single range measurement puts the aircraft *somewhere on a ring* around the VRX — right distance, unknown
bearing. Give the filter a velocity and fly a gentle turn, and that ring collapses to a point; the flight
controller's attitude dead-reckons between updates. An EKF ties it together and publishes position plus an
uncertainty radius that grows and shrinks with whatever it currently has.

The weak link during a GPS dropout is the *velocity* — the FC's own speed estimate drifts once GPS is gone.
That's the whole reason for the camera: your FPV cam, at its fixed tilt, watches the ground slide past as
you fly, and that gives a **GPS-independent ground speed** (height + tilt turn pixel motion into metres).
It's a speed sensor, not a map-matcher — matching live video to stored map tiles doesn't survive real
appearance differences (see [What doesn't work](#what-doesnt-work)). Today the daemon dead-reckons from the
FC's MAVLink speed; the camera-speed upgrade is the sim-proven next step.

## Install & run

> **Status: bench-stage.** It cross-builds for the VRX and is validated in simulation, but has **not** yet
> run on a powered VRX. Treat the steps below as bring-up, not a flip-and-fly product. You need to be
> comfortable getting a shell on your VRX.

**You need**
- an Ascent VRX **Max** or **Pro** (the ground station);
- an ArduPilot/ArduCopter aircraft on the VRX link, with its MAVLink telemetry forwarded over the link;
- developer access to your VRX (Service Mode / shell — see Ascent Control);
- a toolchain (`gcc`, `aarch64-linux-gnu-gcc`), or a prebuilt binary from Releases.

**1 · Build**
```bash
cd onboard
make test     # sanity-check: MAVLink parser + filter (needs python3 + pymavlink)
make cross    # -> build/ascent_nav_localizer.aarch64   (static; runs on the VRX)
```

**2 · Copy it to the VRX**
```bash
scp build/ascent_nav_localizer.aarch64 root@<vrx-ip>:/tmp/ascent_nav
```

**3 · Wire the two feeds**
- **MAVLink in** — point `--mavlink` at wherever the FC stream is reachable on the VRX: a UDP port
  (`udp:14550`), a serial device (`serial:/dev/ttyS3:115200`), or stdin. Nothing else has to be installed.
- **Range in** — the VRX already reports link distance (the `Distance:…m` in the OSD / DVR subtitles). Feed
  that number into a file and pass it with `--distance-file`. A small tail/adapter for your setup is the one
  piece not yet bundled.

**4 · Run it**
```bash
ssh root@<vrx-ip> '/tmp/ascent_nav --mavlink udp:14550 --distance-file /tmp/ascent_distance_m --hz 5'
```
One JSON line per step:
```
{"t_ms":…,"mode":"gps","px":12.4,"py":-3.9,"radius_m":6.3,"range_m":128.0,"gps_fix":3}
```
While GPS is healthy it tracks GPS. When GPS drops, `mode` flips to `deadreckon` and it holds position from
the link range + dead-reckoning — **fly a gentle loiter during the dropout**, which is what collapses the
fix. Full option list and the bench bring-up checklist: [`onboard/README.md`](onboard/README.md).

## The research behind it (`sims/`)

Pure Python + numpy; each script prints its own table (`python3 sims/<name>.py`).

**Ground speed from your FPV camera** (`fpv_vo_groundspeed_sim.py`) — warp two frames to a common view with
the known tilt + FOV, measure how far the ground moved, scale by height. ~6% error to 200 m AGL, ~15% at
400 m; the dominant error is the height scale, not the flow. No low-altitude floor (unlike a PMW3901-class
sensor).

**Range-only localization** (`range_only_localization_sim.py`) — one VRX + dead-reckoning collapses the ring
**only with a maneuver** (a straight run at/away from the VRX is unobservable) and **only as well as the
velocity** (good GPS-independent speed → ~5–15 m; speed frozen at GPS loss → catastrophic on turns).

**End-to-end, no map** (`end_to_end_nomap_sim.py`) — feed the FPV-camera speed into the range filter; median
final error (RF σ = 6 m):

| alt AGL | arc (loiter) | zigzag | tangential | radial (control) |
|---:|---:|---:|---:|---:|
| 50 m  | **7.6** | 23.7 | 18.1 | 65.2 |
| 100 m | **8.1** | 27.8 | 25.1 | 30.6 |
| 400 m | **9.5** | 36.0 | 21.2 | 45.1 |
| 800 m | 14.2 | 44.5 | 42.4 | 68.0 |

A smooth loiter gives a single-digit-metre fix to ~400 m AGL with no map — and a loiter is the natural
GPS-loss failsafe anyway. EKF design: [`docs/fusion-design.md`](docs/fusion-design.md).

## What doesn't work

The original idea was to localize by matching the live camera to stored overhead map tiles. Against real
cross-date imagery it fails: look-alike terrain produces confident *wrong* matches, and the only config
accurate enough to avoid that is far too slow for the VRX. The geometry is tractable; the **appearance gap**
(date, season, light, sensor) is the wall. That's why the camera is used for speed, not position —
map-matching is at best an occasional refinement, never the critical path.

## Scope & limits

- **Target:** ArduPilot/ArduCopter aircraft on an Ascent VRX (Max / Pro) link with MAVLink routed over it.
- **Onboard localizer:** sim-validated and cross-builds for the VRX; **not yet run on a powered VRX.** Right
  after GPS loss the fix can swing (~100 m worst case in the test) before the range reins the dead-reckoning
  in; the covariance radius shows it.
- **FPV-camera speed + no-map fusion:** simulation so far — the next layer on top of the runnable localizer.
- **RF range figures** (~6–11 m 1-σ, ~150 ms, ~4 m close-range floor) are from a recorded comparison of the
  VRX's reported range against ArduPilot's distance-to-home; proving that range holds through a real GPS
  outage is the open item.

## License

MIT — see [LICENSE](LICENSE). Issues, replications, and counter-results welcome.
