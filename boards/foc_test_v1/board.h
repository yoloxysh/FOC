#ifndef FOC_BOARD_H
#define FOC_BOARD_H
#include "config/motors.h"
#include "components/feedback.h"
#define AXES 3u
/* Keep zero until timing, polarity and physical stop have been verified. */
#define FOC_OUTPUT_MASK 0u
#define TIMER_CLOCK_HZ 240000000u
#define ADC_TRIGGER_TICKS 1200u
#define CURRENT_SCALE 0.003008f
#define ADC_SETTLE_MS 50u
typedef struct {
    Feedback feedback;
    Offset calibration;
    uint16_t raw[2];
    float scale[2];
    uint32_t samples, frames, bad_frames;
} AxisIO;
typedef struct {
    uint32_t interrupts, max_cycles, overrun, now_us, spi_errors, init_error;
} BoardStats;
extern BoardStats board_stats;
extern AxisIO axis_io[AXES];
extern Motor motors[AXES];
void board_start(void);
void board_service(void);
int at32_start(void);
void at32_pwm(unsigned axis,const float duty[3]);
void at32_stop(unsigned axis);
int at32_fault(unsigned axis);
void board_sample(uint32_t now);
void at32_monitor(void);
#endif
