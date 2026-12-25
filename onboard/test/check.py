#!/usr/bin/env python3
"""Assert the localizer's replay behavior: MAVLink wire-compat + observability."""
import sys, re

def parse(path):
    txt=open(path).read()
    return {k:float(v) for k,v in re.findall(r"(\w+)=([-\d.]+)", txt)}

arc=parse(sys.argv[1]); rad=parse(sys.argv[2])
checks=[
    ("MAVLink frames decoded (arc)",      arc["good_frames"]>500),
    ("MAVLink frames decoded (radial)",   rad["good_frames"]>500),
    ("No bad/garbage frames (arc)",       arc["bad_frames"]==0),
    ("No bad/garbage frames (radial)",    rad["bad_frames"]==0),
    ("Arc fix converges (<15 m steady)",  arc["steady_mean"]<15.0),
    ("Radial is the weak control (>20 m)",rad["steady_mean"]>20.0),
    ("Observability ordering radial>>arc",rad["steady_mean"]>arc["steady_mean"]*1.8),
]
ok=True
for name,res in checks:
    print(f"  [{'PASS' if res else 'FAIL'}] {name}")
    ok=ok and res
print(f"\narc:    steady={arc['steady_mean']:.1f}m  max={arc['max_perr']:.1f}m  frames={int(arc['good_frames'])}/{int(arc['bad_frames'])}")
print(f"radial: steady={rad['steady_mean']:.1f}m  max={rad['max_perr']:.1f}m  frames={int(rad['good_frames'])}/{int(rad['bad_frames'])}")
print("\nRESULT:", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
