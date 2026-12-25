/* localizer.c — on-device GPS-loss localizer daemon.
 *
 * LIVE:   --mavlink udp:14550  --distance-file /tmp/ascent_distance_m
 *         Reads the FC MAVLink stream from a telemetry source you choose (UDP,
 *         serial, stdin, or an optional ring) and the RF range from the distance
 *         source; prints a JSON fix line each step.
 * REPLAY: --replay-csv FILE   (columns: t_ms,mav_hex,range_m,truth_x,truth_y)
 *         Deterministic offline run for host testing (see test/).
 *
 * Widget-independent: it depends on no other program. Both the telemetry source
 * (see telem_src.c) and the RF range source are pluggable; the default range
 * reader parses the value the firmware already emits ("Distance:%dm" or a bare
 * number) and never calls any baseband/ioctl interface. Scope: ArduPilot + MAVLink.
 */
#include "ascent_nav.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <unistd.h>

typedef struct { nav_ekf ekf; double range_sigma, q; const char *mode; } nav_state;

static void nav_init(nav_state *s, double sigma, double q){
    ekf_init(&s->ekf); s->range_sigma=sigma; s->q=q; s->mode="init";
}

/* One fused step. range_m < 0 means "no range this step". */
static void nav_step(nav_state *s, const nav_telem *t, double range_m, double dt){
    int gps_ok = t->have_graw && t->gps_fix>=3 && t->have_gpi;
    if(gps_ok){
        if(!s->ekf.anchored) ekf_set_anchor(&s->ekf, t->lat_e7, t->lon_e7);
        double x,y; ekf_local_from_ll(&s->ekf, t->lat_e7, t->lon_e7, &x,&y);
        ekf_set_pos(&s->ekf, x, y, 4.0);         /* GPS known: tight */
        s->mode="gps";
        return;
    }
    if(!s->ekf.anchored){ s->mode="no_anchor"; return; }   /* never had GPS: cannot localize */
    double gs = t->have_vfr ? t->groundspeed : hypot(t->vx,t->vy);
    double ux = gs*sin(t->yaw), uy = gs*cos(t->yaw);        /* heading+speed dead-reckoning */
    ekf_predict(&s->ekf, ux, uy, dt, s->q);
    if(range_m >= 0.0) ekf_range_update(&s->ekf, range_m, s->range_sigma);
    s->mode="deadreckon";
}

/* ---- pluggable LIVE distance source: parse the emitted value ---- */
static double read_distance_file(const char *path){
    FILE *f=fopen(path,"r"); if(!f) return -1.0;
    char line[256], last[256]; last[0]=0;
    while(fgets(line,sizeof line,f)) if(line[0]) snprintf(last,sizeof last,"%s",line);
    fclose(f);
    if(!last[0]) return -1.0;
    char *p=strstr(last,"Distance:");
    if(p){ p+=9; double v=atof(p); return v>0?v:-1.0; }
    double v=atof(last); return v>0?v:-1.0;      /* bare number fallback */
}

static double now_s(void){ struct timespec ts; clock_gettime(CLOCK_MONOTONIC,&ts); return ts.tv_sec+ts.tv_nsec/1e9; }

static void emit(const nav_state *s, long t_ms, double range_m, int gps_fix){
    printf("{\"t_ms\":%ld,\"mode\":\"%s\",\"px\":%.2f,\"py\":%.2f,\"radius_m\":%.2f,"
           "\"range_m\":%.1f,\"gps_fix\":%d}\n",
           t_ms, s->mode, s->ekf.est[0], s->ekf.est[1], ekf_radius95(&s->ekf),
           range_m, gps_fix);
    fflush(stdout);
}

/* ---- hex helper for replay ---- */
static int hexval(int c){ if(c>='0'&&c<='9')return c-'0'; if(c>='a'&&c<='f')return c-'a'+10; if(c>='A'&&c<='F')return c-'A'+10; return -1; }

static int run_replay(const char *csv, double sigma, double q){
    FILE *f=fopen(csv,"r"); if(!f){ fprintf(stderr,"cannot open %s\n",csv); return 2; }
    nav_state s; nav_init(&s,sigma,q);
    mav_parser p; mav_reset(&p);
    nav_telem t; memset(&t,0,sizeof t);
    char line[8192]; int header=1; long prev_ms=-1; double maxerr=0;
    static double perrs[4096]; long np=0;
    while(fgets(line,sizeof line,f)){
        if(header){ header=0; continue; }                 /* skip CSV header */
        /* split 5 comma fields (mav_hex may be empty) */
        char *f0=line, *c1=strchr(f0,','); if(!c1) continue; *c1=0;
        char *f1=c1+1, *c2=strchr(f1,','); if(!c2) continue; *c2=0;
        char *f2=c2+1, *c3=strchr(f2,','); if(!c3) continue; *c3=0;
        char *f3=c3+1, *c4=strchr(f3,','); if(!c4) continue; *c4=0;
        char *f4=c4+1; /* to EOL */
        long t_ms=atol(f0);
        double range_m = (f2[0]? atof(f2) : -1.0);
        double truth_x=atof(f3), truth_y=atof(f4);
        /* feed mav hex bytes */
        for(char *h=f1; h[0] && h[1]; h+=2){ int hi=hexval(h[0]),lo=hexval(h[1]); if(hi<0||lo<0) break; mav_byte(&p,(uint8_t)((hi<<4)|lo),&t); }
        double dt = (prev_ms<0)?0.1:(t_ms-prev_ms)/1000.0; if(dt<=0) dt=0.1; prev_ms=t_ms;
        nav_step(&s,&t,range_m,dt);
        double perr=hypot(s.ekf.est[0]-truth_x, s.ekf.est[1]-truth_y);
        printf("{\"t_ms\":%ld,\"mode\":\"%s\",\"px\":%.2f,\"py\":%.2f,\"radius_m\":%.2f,"
               "\"truth_x\":%.2f,\"truth_y\":%.2f,\"perr\":%.2f}\n",
               t_ms,s.mode,s.ekf.est[0],s.ekf.est[1],ekf_radius95(&s.ekf),truth_x,truth_y,perr);
        if(strcmp(s.mode,"deadreckon")==0){ if(np<4096) perrs[np++]=perr; if(perr>maxerr)maxerr=perr; }
    }
    fclose(f);
    /* steady-state = mean over the last 20% of dead-reckoning steps (sim-comparable;
     * excludes the post-GPS-loss settling transient). */
    long tail = np/5; if(tail<1) tail=np; double ssum=0; for(long i=np-tail;i<np;i++) ssum+=perrs[i];
    double wsum=0; for(long i=0;i<np;i++) wsum+=perrs[i];
    fprintf(stderr,"REPLAY SUMMARY: deadreckon_steps=%ld whole_mean=%.2f steady_mean=%.2f max_perr=%.2f "
            "good_frames=%llu bad_frames=%llu\n",
            np, np?wsum/np:0.0, tail?ssum/tail:0.0, maxerr,
            (unsigned long long)p.good,(unsigned long long)p.bad);
    return 0;
}

static int run_live(const char *telem_spec, const char *dist_path, double sigma, double q, double hz){
    telem_src ts;
    if(!telem_open(&ts,telem_spec)){
        fprintf(stderr,"cannot open telemetry source '%s'\n"
                       "  try: udp:14550 | serial:/dev/ttyS3:115200 | - (stdin) | ring:/path\n",telem_spec);
        return 2;
    }
    nav_state s; nav_init(&s,sigma,q);
    mav_parser p; mav_reset(&p);
    nav_telem t; memset(&t,0,sizeof t);
    double period=1.0/(hz>0?hz:5.0), last=now_s();
    for(;;){
        int restarted=0; telem_drain(&ts,&p,&t,&restarted);
        double tn=now_s(), dt=tn-last;
        if(dt>=period){
            double range_m=read_distance_file(dist_path);
            nav_step(&s,&t,range_m,dt);
            emit(&s,(long)(tn*1000), range_m, t.gps_fix);
            last=tn;
        }
        usleep(10000);
    }
    telem_close(&ts); return 0;
}

int main(int argc,char**argv){
    const char *mavlink="udp:14550", *dist="/tmp/ascent_distance_m", *replay=NULL;
    double sigma=6.0, q=1.5, hz=5.0;
    for(int i=1;i<argc;i++){
        if(!strcmp(argv[i],"--mavlink")&&i+1<argc) mavlink=argv[++i];
        else if(!strcmp(argv[i],"--distance-file")&&i+1<argc) dist=argv[++i];
        else if(!strcmp(argv[i],"--replay-csv")&&i+1<argc) replay=argv[++i];
        else if(!strcmp(argv[i],"--range-sigma")&&i+1<argc) sigma=atof(argv[++i]);
        else if(!strcmp(argv[i],"--q")&&i+1<argc) q=atof(argv[++i]);
        else if(!strcmp(argv[i],"--hz")&&i+1<argc) hz=atof(argv[++i]);
        else if(!strcmp(argv[i],"--help")){
            printf("usage: %s [--mavlink SRC --distance-file PATH | --replay-csv FILE]"
                   " [--range-sigma M] [--q M] [--hz N]\n"
                   "  --mavlink SRC   udp:PORT | serial:DEV[:BAUD] | - (stdin) | ring:PATH"
                   "   (default udp:14550)\n",argv[0]); return 0;
        }
    }
    return replay ? run_replay(replay,sigma,q) : run_live(mavlink,dist,sigma,q,hz);
}
