#ifndef FOC_PORT_H
#define FOC_PORT_H
#include <stdint.h>
/* Coherent feedback. All callbacks run in the control ISR, never block. */
typedef struct {
    float ia, ib, angle;
    uint32_t encoder_us;
    uint8_t current_ok, angle_ok, fault;
} Feedback;

typedef struct {
    void *ctx;
    void (*read)(void *, Feedback *);
    void (*write)(void *, const float duty[3]);
    void (*stop)(void *);
    uint8_t has_high_z;
} MotorPort;
#endif
