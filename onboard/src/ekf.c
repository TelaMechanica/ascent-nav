/* ekf.c — 2-D range + dead-reckoning EKF.
 *
 * Local tangent frame: x=east, y=north, origin = ground station (approximated
 * by the launch/home point, i.e. the first GPS fix). The RF range measures the
 * aircraft-to-ground-station distance (~= distance to home), so the ring is
 * centred at the origin. Ported from range_only_localization_sim.py.
 */
#include "ascent_nav.h"
#include <math.h>
#include <string.h>

#define EARTH_R 6378137.0
#define D2R (M_PI/180.0)

void ekf_init(nav_ekf *f){
    memset(f,0,sizeof *f);
    f->P[0][0]=f->P[1][1]=80.0*80.0;     /* initial ring ambiguity ~80 m */
}

void ekf_set_anchor(nav_ekf *f, int32_t lat_e7, int32_t lon_e7){
    f->lat0_deg=lat_e7/1e7; f->lon0_deg=lon_e7/1e7; f->anchored=1;
}

void ekf_local_from_ll(const nav_ekf *f, int32_t lat_e7, int32_t lon_e7, double *x, double *y){
    double lat=lat_e7/1e7, lon=lon_e7/1e7;
    *x = (lon - f->lon0_deg)*D2R*cos(f->lat0_deg*D2R)*EARTH_R;   /* east  */
    *y = (lat - f->lat0_deg)*D2R*EARTH_R;                        /* north */
}

void ekf_set_pos(nav_ekf *f, double x, double y, double var){
    f->est[0]=x; f->est[1]=y;
    f->P[0][0]=var; f->P[1][1]=var; f->P[0][1]=f->P[1][0]=0.0;
}

void ekf_predict(nav_ekf *f, double ux, double uy, double dt, double q){
    f->est[0]+=ux*dt; f->est[1]+=uy*dt;
    double g=(q*dt)*(q*dt)+0.01;          /* process noise, isotropic */
    f->P[0][0]+=g; f->P[1][1]+=g;
}

void ekf_range_update(nav_ekf *f, double range_m, double sigma_r){
    double d=sqrt(f->est[0]*f->est[0]+f->est[1]*f->est[1]);
    if(d<1e-3) return;
    double Hx=f->est[0]/d, Hy=f->est[1]/d;                 /* unit radial */
    double z=range_m-1.0;                                  /* -1 m bias removed */
    if(z<4.0) return;                                      /* close-range floor: uninformative */
    /* S = H P H^T + r */
    double PHx=f->P[0][0]*Hx+f->P[0][1]*Hy;
    double PHy=f->P[1][0]*Hx+f->P[1][1]*Hy;
    double S=Hx*PHx+Hy*PHy + sigma_r*sigma_r;
    double Kx=PHx/S, Ky=PHy/S;                             /* Kalman gain */
    double innov=z-d;
    f->est[0]+=Kx*innov; f->est[1]+=Ky*innov;
    /* P = (I-KH)P */
    double a=1-Kx*Hx, b=-Kx*Hy, c=-Ky*Hx, dd=1-Ky*Hy;
    double P00=a*f->P[0][0]+b*f->P[1][0], P01=a*f->P[0][1]+b*f->P[1][1];
    double P10=c*f->P[0][0]+dd*f->P[1][0], P11=c*f->P[0][1]+dd*f->P[1][1];
    f->P[0][0]=P00; f->P[0][1]=P01; f->P[1][0]=P10; f->P[1][1]=P11;
}

double ekf_radius95(const nav_ekf *f){
    double a=f->P[0][0], b=f->P[0][1], c=f->P[1][1];
    double tr=a+c, det=a*c-b*b;
    double disc=sqrt(fmax(tr*tr/4-det,0.0));
    double lmax=tr/2+disc;                                 /* larger eigenvalue (variance) */
    return sqrt(fmax(lmax,0.0)*5.991);                    /* 95% 2-DOF chi-square bound */
}
