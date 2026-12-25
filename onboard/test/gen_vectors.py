#!/usr/bin/env python3
"""
Generate an authoritative replay CSV for the on-device localizer test.

MAVLink frames are packed by pymavlink (reference encoder), so the C parser is
validated against real wire bytes + CRCs, not our own assumptions. The flight:
GPS valid for the first segment (GLOBAL_POSITION_INT present, fix_type=3), then
GPS LOST (fix_type=0, no position) while ATTITUDE + VFR_HUD keep flowing and the
RF range persists. During loss the reported groundspeed/heading carry a
systematic bias (as a GPS-independent speed estimate would), so the RF range has
to correct the dead-reckoning: observable trajectories (arc) collapse, the
unobservable control (radial) does not.

CSV columns: t_ms,mav_hex,range_m,truth_x,truth_y   (x=east, y=north; origin=home)
"""
import sys, math, random
from pymavlink.dialects.v20 import common as mav

R=6378137.0; D2R=math.pi/180.0
LAT0, LON0 = 47.0, 8.0
DT=0.2; N=350; GPS_LOST_AT=100
SPEED_BIAS=1.10; YAW_BIAS=math.radians(3.0); RANGE_SIGMA=6.0

def local_to_ll(x,y):
    lat=LAT0 + (y/R)/D2R
    lon=LON0 + (x/(R*math.cos(LAT0*D2R)))/D2R
    return int(round(lat*1e7)), int(round(lon*1e7))

def traj(kind,k):
    t=DT*k
    if kind=='radial':
        return (80.0+12.0*t, 0.0), (12.0,0.0)
    # arc: offset orbit (range AND bearing vary -> observable)
    c=(250.0,0.0); r=130.0; w=2*math.pi/70.0; a=w*t
    px=c[0]+r*math.cos(a+math.pi); py=c[1]+r*math.sin(a+math.pi)
    vx=r*w*(-math.sin(a+math.pi)); vy=r*w*(math.cos(a+math.pi))
    return (px,py),(vx,vy)

def main():
    out=sys.argv[1]; kind='arc'
    if '--traj' in sys.argv: kind=sys.argv[sys.argv.index('--traj')+1]
    rng=random.Random(20261224)
    link=mav.MAVLink(None, srcSystem=1, srcComponent=1)
    rows=["t_ms,mav_hex,range_m,truth_x,truth_y"]
    for k in range(N):
        (px,py),(ve,vn)=traj(kind,k)
        gs=math.hypot(ve,vn); yaw=math.atan2(ve,vn)   # NED heading: north=cos, east=sin
        gps_ok = k < GPS_LOST_AT
        r_yaw = yaw if gps_ok else yaw+YAW_BIAS
        r_gs  = gs  if gps_ok else gs*SPEED_BIAS
        frames=b""
        frames+=link.attitude_encode(k*200, 0.0,0.0,r_yaw, 0.0,0.0,0.0).pack(link)
        frames+=link.vfr_hud_encode(r_gs, r_gs, int(math.degrees(r_yaw))%360, 50, 100.0, 0.0).pack(link)
        frames+=link.gps_raw_int_encode(k*200000, 3 if gps_ok else 0, 0,0,0, 65535,65535,65535,65535, 10 if gps_ok else 0).pack(link)
        if gps_ok:
            lat,lon=local_to_ll(px,py)
            frames+=link.global_position_int_encode(k*200, lat,lon, 100000,100000,
                    int(vn*100),int(ve*100),0, int(math.degrees(yaw)*100)%36000).pack(link)
        rng_m=math.hypot(px,py)+rng.gauss(0,RANGE_SIGMA)
        rows.append(f"{k*200},{frames.hex()},{rng_m:.2f},{px:.2f},{py:.2f}")
    open(out,"w").write("\n".join(rows)+"\n")
    print(f"wrote {out}: {N} rows, traj={kind}, gps_lost_at={GPS_LOST_AT}")

if __name__=="__main__": main()
