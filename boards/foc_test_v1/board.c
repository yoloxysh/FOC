#include "boards/foc_test_v1/board.h"
static const MotorConfig profiles[AXES]={MOTOR_2804,MOTOR_2804,MOTOR_2804};
AxisIO axis_io[AXES];
Motor motors[AXES];
BoardStats board_stats;
static void capture(void *ctx, Feedback *out) {
    *out=((AxisIO*)ctx)->feedback;
}
static void pwm(void *ctx,const float duty[3]) {
    unsigned i=(unsigned)((AxisIO*)ctx-axis_io);
    if(FOC_OUTPUT_MASK & (1u<<i)) at32_pwm(i,duty);
}
static void brake(void *ctx) {
    at32_stop((unsigned)((AxisIO*)ctx-axis_io));
}
void board_start(void) {
    unsigned i;
    MotorPort port;
    port.read=capture; port.write=pwm; port.stop=brake; port.has_high_z=0;
    for(i=0;i<AXES;i++) {
        axis_io[i].scale[0]=axis_io[i].scale[1]=CURRENT_SCALE;
        port.ctx=&axis_io[i];
        if(!motor_init(&motors[i],&profiles[i],port)) {
            board_stats.init_error=1;
            return;
        }
    }
    if(!at32_start()) board_stats.init_error=2;
}
void board_sample(uint32_t now) {
    unsigned i;
    for(i=0;i<AXES;i++) {
        AxisIO *s=&axis_io[i];
        Feedback *f=&s->feedback;
        f->fault=(uint8_t)at32_fault(i);
        if(!s->calibration.valid && !f->fault && motors[i].mode==OFF &&
           board_stats.interrupts>ADC_SETTLE_MS*(CONTROL_HZ/1000u))
            mp6540_zero(&s->calibration,s->raw[0],s->raw[1]);
        f->current_ok=(s->calibration.valid==1 && s->raw[0]>0 && s->raw[0]<4095 &&
                       s->raw[1]>0 && s->raw[1]<4095);
        if(f->current_ok) {
            f->ia=(s->raw[0]-s->calibration.zero[0])*s->scale[0];
            f->ib=(s->raw[1]-s->calibration.zero[1])*s->scale[1];
        }
        s->samples++;
        if(!(FOC_OUTPUT_MASK & (1u<<i)) && motors[i].mode!=OFF && motors[i].mode!=TRIPPED)
            motor_trip(&motors[i],F_DRIVER);
        motor_step(&motors[i],now);
    }
}
void board_service(void) {
    if(!board_stats.init_error) at32_monitor();
}
