/* telem_src.c — widget-independent MAVLink telemetry input.
 *
 * The localizer does not depend on any other program. It reads the FC MAVLink
 * stream from a source you choose:
 *   udp:PORT              listen on a UDP port (the usual MAVLink transport)
 *   serial:DEV[:BAUD]     a serial device (default 115200)
 *   -                     stdin (pipe anything in)
 *   ring:PATH             OPTIONAL: a shared-memory byte ring, if you happen to
 *                         run an LD_PRELOAD UART mirror. Never required.
 * How the FC stream reaches that source is a deployment choice; nothing here
 * assumes a particular widget, receiver service, or tap.
 */
#include "ascent_nav.h"
#include <string.h>
#include <stdlib.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/socket.h>
#include <netinet/in.h>

enum { TS_NONE, TS_UDP, TS_SERIAL, TS_STDIN, TS_RING };

static speed_t baud_const(int b){
    switch(b){
        case 9600:return B9600; case 57600:return B57600; case 115200:return B115200;
        case 230400:return B230400; case 460800:return B460800; case 921600:return B921600;
        default:return B115200;
    }
}

int telem_open(telem_src *s, const char *spec){
    memset(s,0,sizeof *s); s->fd=-1; s->kind=TS_NONE;
    if(!spec || !*spec) return 0;

    if(!strncmp(spec,"udp:",4)){
        int port=atoi(spec+4); if(port<=0||port>65535) return 0;
        int fd=socket(AF_INET,SOCK_DGRAM,0); if(fd<0) return 0;
        int yes=1; setsockopt(fd,SOL_SOCKET,SO_REUSEADDR,&yes,sizeof yes);
        struct sockaddr_in a; memset(&a,0,sizeof a);
        a.sin_family=AF_INET; a.sin_addr.s_addr=htonl(INADDR_ANY); a.sin_port=htons((unsigned short)port);
        if(bind(fd,(struct sockaddr*)&a,sizeof a)<0){ close(fd); return 0; }
        fcntl(fd,F_SETFL,O_NONBLOCK);
        s->fd=fd; s->kind=TS_UDP; return 1;
    }
    if(!strncmp(spec,"serial:",7)){
        const char *arg=spec+7; char dev[256]; int baud=115200;
        const char *lc=strrchr(arg,':');
        if(lc && lc>arg && lc[1]){
            int allnum=1; for(const char *q=lc+1;*q;q++) if(*q<'0'||*q>'9'){allnum=0;break;}
            if(allnum){ baud=atoi(lc+1); size_t dl=(size_t)(lc-arg); if(dl>=sizeof dev){ dl=sizeof dev-1; } memcpy(dev,arg,dl); dev[dl]=0; }
            else { strncpy(dev,arg,sizeof dev-1); dev[sizeof dev-1]=0; }
        } else { strncpy(dev,arg,sizeof dev-1); dev[sizeof dev-1]=0; }
        int fd=open(dev,O_RDONLY|O_NONBLOCK|O_NOCTTY); if(fd<0) return 0;
        struct termios t; if(tcgetattr(fd,&t)==0){ cfmakeraw(&t); cfsetispeed(&t,baud_const(baud)); cfsetospeed(&t,baud_const(baud)); tcsetattr(fd,TCSANOW,&t); }
        s->fd=fd; s->kind=TS_SERIAL; return 1;
    }
    if(!strcmp(spec,"-") || !strcmp(spec,"stdin")){
        fcntl(0,F_SETFL,O_NONBLOCK); s->fd=0; s->kind=TS_STDIN; return 1;
    }
    if(!strncmp(spec,"ring:",5)){
        if(!ring_open(&s->ring, spec+5)) return 0;
        s->kind=TS_RING; return 1;
    }
    return 0;  /* unknown spec */
}

size_t telem_drain(telem_src *s, mav_parser *p, nav_telem *t, int *restarted){
    if(restarted) *restarted=0;
    if(s->kind==TS_RING) return ring_drain(&s->ring,p,t,restarted);
    if(s->fd<0) return 0;
    uint8_t buf[2048]; size_t total=0;
    for(;;){
        ssize_t n = (s->kind==TS_UDP) ? recv(s->fd,buf,sizeof buf,0) : read(s->fd,buf,sizeof buf);
        if(n<=0) break;
        for(ssize_t i=0;i<n;i++) mav_byte(p,buf[i],t);
        total += (size_t)n;
        if(total>=65536) break;   /* bounded work per call */
    }
    return total;
}

void telem_close(telem_src *s){
    if(s->kind==TS_RING) ring_close(&s->ring);
    else if(s->fd>0) close(s->fd);
    s->fd=-1; s->kind=TS_NONE;
}
