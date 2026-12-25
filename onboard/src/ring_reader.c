/* ring_reader.c — read-only consumer of the public ascent-picker telemetry
 * ring (ascent_ring.h). Mirrors the documented reader contract: attach at the
 * current write position, detect writer restart by epoch, detect a lap and
 * skip to the freshest window. Never writes; never touches any stock process.
 */
#include "ascent_nav.h"
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <string.h>

#define RING_MAGIC 0x474E5241u   /* 'ARNG', from ascent_ring.h */

/* Layout identical to a_ring_hdr in ascent-picker ascent_ring.h. */
typedef struct {
    uint32_t magic, version, hdr_bytes, data_bytes;
    uint64_t epoch, wpos, writes, write_bytes, lock_drops, oversize_trims;
    uint32_t wlock; uint32_t reserved[11];
} ring_hdr;
_Static_assert(sizeof(ring_hdr)==112, "ring_hdr must match a_ring_hdr (112 bytes)");

static volatile ring_hdr *H(ring_reader *r){ return (volatile ring_hdr*)r->map; }
static const uint8_t *DATA(ring_reader *r){ return (const uint8_t*)r->map + r->hdr_bytes; }

int ring_open(ring_reader *r, const char *path){
    memset(r,0,sizeof *r); r->fd=-1;
    int fd=open(path,O_RDONLY);
    if(fd<0) return 0;
    struct stat st;
    if(fstat(fd,&st)<0 || (size_t)st.st_size < sizeof(ring_hdr)){ close(fd); return 0; }
    void *m=mmap(NULL,(size_t)st.st_size,PROT_READ,MAP_SHARED,fd,0);
    if(m==MAP_FAILED){ close(fd); return 0; }
    r->fd=fd; r->map=m; r->map_bytes=(size_t)st.st_size;
    volatile ring_hdr *h=(volatile ring_hdr*)m;
    if(h->magic!=RING_MAGIC){ ring_close(r); return 0; }
    r->hdr_bytes=h->hdr_bytes ? h->hdr_bytes : (uint32_t)sizeof(ring_hdr);
    r->data_bytes=h->data_bytes;
    if(r->data_bytes==0 || r->hdr_bytes + (size_t)r->data_bytes > r->map_bytes){ ring_close(r); return 0; }
    r->epoch=h->epoch;
    r->rpos=h->wpos;              /* start fresh: no stale replay */
    r->ok=1;
    return 1;
}

size_t ring_drain(ring_reader *r, mav_parser *p, nav_telem *t, int *restarted){
    if(restarted) *restarted=0;
    if(!r->ok) return 0;
    volatile ring_hdr *h=H(r);
    uint64_t epoch=h->epoch, wpos=h->wpos;
    if(epoch!=r->epoch){ r->epoch=epoch; r->rpos=wpos; mav_reset(p); if(restarted)*restarted=1; return 0; }
    if(wpos < r->rpos){ r->rpos=wpos; mav_reset(p); if(restarted)*restarted=1; return 0; }
    uint64_t avail=wpos - r->rpos;
    if(avail > r->data_bytes){                 /* lapped: jump to freshest window */
        r->rpos = wpos - r->data_bytes; avail=r->data_bytes; mav_reset(p); if(restarted)*restarted=1;
    }
    const uint8_t *data=DATA(r);
    size_t did=0;
    while(r->rpos < wpos){
        uint8_t b = data[r->rpos % r->data_bytes];
        mav_byte(p,b,t);
        r->rpos++; did++;
        if(did >= r->data_bytes) break;        /* bounded work per call */
    }
    return did;
}

void ring_close(ring_reader *r){
    if(r->map && r->map!=MAP_FAILED) munmap(r->map,r->map_bytes);
    if(r->fd>=0) close(r->fd);
    r->map=NULL; r->fd=-1; r->ok=0;
}
