#include "components/feedback.h"
#include <math.h>
int mp6540_zero(Offset *o,uint16_t a,uint16_t b) {
    unsigned i;
    uint16_t raw[2];
    raw[0]=a; raw[1]=b;
    if(o->samples>=2048u) return o->valid;
    for(i=0;i<2;i++) {
        if(!o->samples||raw[i]<o->low[i]) o->low[i]=raw[i];
        if(!o->samples||raw[i]>o->high[i]) o->high[i]=raw[i];
        o->sum[i]+=raw[i];
    }
    if(++o->samples<2048u) return 0;
    for(i=0;i<2;i++) {
        o->zero[i]=o->sum[i]/2048.f;
        if(o->zero[i]<1950.f || o->zero[i]>2146.f || o->high[i]-o->low[i]>32) return o->valid=-1;
    }
    return o->valid=1;
}
/* KTH5701 continuous XY, unprogrammed TXYZ format. */
int kth_xy(const uint8_t frame[6],float *radians) {
    int x=frame[2]*256+frame[3]-32768;
    int y=frame[4]*256+frame[5]-32768;
    float mag=(float)x*x+(float)y*y;
    if((frame[1]&0xf2u)!=0x80u || mag<256.f*256.f ||
       x<=-32767 || x>=32767 || y<=-32767 || y>=32767) return 0;
    *radians=atan2f((float)y,(float)x);
    return 1;
}
