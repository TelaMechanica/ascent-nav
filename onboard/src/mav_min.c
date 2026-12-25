/* mav_min.c — minimal MAVLink v1/v2 parser for the few messages the localizer
 * needs: ATTITUDE(30), VFR_HUD(74), GLOBAL_POSITION_INT(33), GPS_RAW_INT(24).
 *
 * CRC is MAVLink's X.25/MCRF4XX with the per-message CRC_EXTRA seed; field
 * offsets follow the MAVLink wire order (fields sorted by type size desc,
 * stable). Validated against pymavlink-generated frames in test/.
 */
#include "ascent_nav.h"
#include <string.h>

static void crc_acc(uint8_t d, uint16_t *crc){
    uint8_t t = (uint8_t)(d ^ (uint8_t)(*crc & 0xff));
    t = (uint8_t)(t ^ (uint8_t)(t << 4));
    *crc = (uint16_t)((*crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ ((uint16_t)t >> 4));
}

/* CRC_EXTRA seeds (common.xml). Returning 1 marks a message we CRC-validate. */
static int crc_extra(uint32_t id, uint8_t *ex){
    switch(id){
        case 0:  *ex=50;  return 1;  /* HEARTBEAT            */
        case 1:  *ex=124; return 1;  /* SYS_STATUS           */
        case 24: *ex=24;  return 1;  /* GPS_RAW_INT          */
        case 30: *ex=39;  return 1;  /* ATTITUDE             */
        case 33: *ex=104; return 1;  /* GLOBAL_POSITION_INT  */
        case 74: *ex=20;  return 1;  /* VFR_HUD              */
        default: return 0;
    }
}
static int base_len(uint32_t id){
    switch(id){ case 24:return 30; case 30:return 28; case 33:return 28; case 74:return 20; default:return -1; }
}

static uint32_t u32(const uint8_t*p){return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static int32_t  i32(const uint8_t*p){return (int32_t)u32(p);}
static uint16_t u16(const uint8_t*p){return (uint16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8));}
static int16_t  i16(const uint8_t*p){return (int16_t)u16(p);}
static float    f32(const uint8_t*p){uint32_t v=u32(p); float f; memcpy(&f,&v,4); return f;}

static void decode(uint32_t id, const uint8_t *pl, nav_telem *t){
    switch(id){
        case 30: t->yaw=f32(pl+12); t->have_att=1; break;                 /* ATTITUDE.yaw @12 */
        case 74: t->groundspeed=f32(pl+4); t->have_vfr=1; break;          /* VFR_HUD.groundspeed @4 */
        case 33: t->lat_e7=i32(pl+4); t->lon_e7=i32(pl+8);                /* GLOBAL_POSITION_INT */
                 t->rel_alt_m=i32(pl+16)/1000.0;                          /*   relative_alt(mm) @16 */
                 t->vx=i16(pl+20)/100.0; t->vy=i16(pl+22)/100.0;          /*   vx,vy(cm/s) @20,22 */
                 t->have_gpi=1; break;
        case 24: t->gps_fix=pl[28]; t->have_graw=1; break;               /* GPS_RAW_INT.fix_type @28 */
    }
    t->msgs++;
}

/* Decide the frame anchored at buf[0]. Return consumed bytes (>0), 0 if more
 * bytes are needed, or -1 to shift one byte and resync. */
static int try_frame(mav_parser *p, nav_telem *t){
    const uint8_t *b=p->buf; int n=p->n;
    if(n<1) return 0;
    uint8_t stx=b[0];
    if(stx!=0xFE && stx!=0xFD) return -1;
    int v2=(stx==0xFD);
    if(n<2) return 0;
    int len=b[1], sig=0, payload_off; uint32_t id;
    if(v2){
        if(n<10) return 0;
        sig=(b[2]&0x01)?13:0;
        id=(uint32_t)b[7]|((uint32_t)b[8]<<8)|((uint32_t)b[9]<<16);
        payload_off=10;
    } else {
        if(n<6) return 0;
        id=b[5]; payload_off=6;
    }
    int total=payload_off+len+2+sig;
    if(total>(int)sizeof p->buf) return -1;      /* implausible; resync */
    if(n<total) return 0;
    uint8_t ex; int interesting=crc_extra(id,&ex);
    if(interesting){
        uint16_t crc=0xFFFF;
        for(int i=1;i<payload_off+len;i++) crc_acc(b[i],&crc);
        crc_acc(ex,&crc);
        uint16_t rx=(uint16_t)(b[payload_off+len]|((uint16_t)b[payload_off+len+1]<<8));
        if(crc!=rx){ p->bad++; return -1; }      /* known msg, bad CRC => resync */
        int bl=base_len(id);
        if(bl>=0){
            uint8_t pl[64]; memset(pl,0,sizeof pl);
            int cpy=len; if(cpy>bl) cpy=bl; if(cpy>(int)sizeof pl) cpy=(int)sizeof pl;
            memcpy(pl,b+payload_off,cpy);
            decode(id,pl,t);
        }
        p->good++;
        return total;
    }
    return total;                                 /* uninteresting: skip whole frame */
}

void mav_reset(mav_parser *p){ p->n=0; p->good=p->bad=0; }

void mav_byte(mav_parser *p, uint8_t b, nav_telem *t){
    if(p->n < (int)sizeof p->buf) p->buf[p->n++]=b;
    else { memmove(p->buf,p->buf+1,(size_t)(--p->n)); p->buf[p->n++]=b; }
    for(;;){
        int r=try_frame(p,t);
        if(r==0) break;
        if(r<0){ memmove(p->buf,p->buf+1,(size_t)(--p->n)); if(p->n==0) break; continue; }
        memmove(p->buf,p->buf+r,(size_t)(p->n-r)); p->n-=r;
        if(p->n==0) break;
    }
}
