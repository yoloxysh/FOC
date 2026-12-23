#ifndef FEEDBACK_H
#define FEEDBACK_H
#include <stdint.h>
typedef struct {
    uint32_t samples, sum[2];
    float zero[2];
    uint16_t low[2], high[2];
    int valid;
} Offset;
int mp6540_zero(Offset *,uint16_t a,uint16_t b);
int kth_xy(const uint8_t frame[6], float *radians);
#endif
