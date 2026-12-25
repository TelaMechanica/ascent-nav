/* ascent_nav.h — on-device GPS-loss localizer: shared types.
 *
 * A small receiver-side daemon that fuses, during GPS loss:
 *   - RF link-range to the ground station (GPS-independent), and
 *   - dead-reckoning from the flight controller's attitude + speed,
 * into a 2-D position estimate with an honest covariance radius.
 *
 * Telemetry is read from the public ascent-picker shared-memory ring
 * (/tmp/ascent_ttyS2_rx.ring); the range is read from a pluggable source
 * (default: the value the firmware already emits). Nothing here opens, owns
 * or restarts any stock process. Scope: ArduPilot/ArduCopter + MAVLink.
 */
#ifndef ASCENT_NAV_H
#define ASCENT_NAV_H
#include <stdint.h>
#include <stddef.h>

/* ---- latest decoded telemetry ---- */
typedef struct {
    int      have_att, have_vfr, have_gpi, have_graw;
    double   yaw;          /* rad,  ATTITUDE.yaw                        */
    double   groundspeed;  /* m/s,  VFR_HUD.groundspeed                 */
    double   rel_alt_m;    /* m,    GLOBAL_POSITION_INT.relative_alt    */
    int32_t  lat_e7, lon_e7;/* 1e7 deg, GLOBAL_POSITION_INT             */
    double   vx, vy;       /* m/s NED, GLOBAL_POSITION_INT.vx/vy        */
    int      gps_fix;      /* GPS_RAW_INT.fix_type (>=3 => 3D fix)      */
    uint64_t msgs;         /* decoded messages of interest             */
} nav_telem;

/* ---- MAVLink v1/v2 streaming parser (collect-and-validate) ---- */
typedef struct { uint8_t buf[512]; int n; uint64_t good, bad; } mav_parser;
void mav_reset(mav_parser *p);
void mav_byte (mav_parser *p, uint8_t b, nav_telem *t);

/* ---- range + dead-reckoning EKF (2-D) ---- */
typedef struct {
    double est[2];      /* local frame, m: x=east, y=north, origin=ground station/home */
    double P[2][2];
    int    anchored;
    double lat0_deg, lon0_deg;
} nav_ekf;
void   ekf_init(nav_ekf *f);
void   ekf_set_anchor(nav_ekf *f, int32_t lat_e7, int32_t lon_e7);
void   ekf_local_from_ll(const nav_ekf *f, int32_t lat_e7, int32_t lon_e7, double *x, double *y);
void   ekf_set_pos(nav_ekf *f, double x, double y, double var);          /* GPS update/re-anchor */
void   ekf_predict(nav_ekf *f, double ux, double uy, double dt, double q);
void   ekf_range_update(nav_ekf *f, double range_m, double sigma_r);
double ekf_radius95(const nav_ekf *f);                                   /* 95% circular bound, m */

/* ---- public telemetry ring reader (matches ascent-picker ascent_ring.h) ---- */
typedef struct {
    int      fd; void *map; size_t map_bytes;
    uint32_t data_bytes, hdr_bytes;
    uint64_t rpos, epoch; int ok;
} ring_reader;
int    ring_open (ring_reader *r, const char *path);
size_t ring_drain(ring_reader *r, mav_parser *p, nav_telem *t, int *restarted);
void   ring_close(ring_reader *r);

/* ---- widget-independent telemetry source (udp: / serial: / - / ring:) ---- */
typedef struct { int kind; int fd; ring_reader ring; } telem_src;
int    telem_open (telem_src *s, const char *spec);
size_t telem_drain(telem_src *s, mav_parser *p, nav_telem *t, int *restarted);
void   telem_close(telem_src *s);

#endif
