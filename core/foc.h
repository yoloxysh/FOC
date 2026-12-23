#ifndef FOC_H
#define FOC_H
#include "interfaces/foc_port.h"
typedef struct {
    float kp, ki, sum;
} PI;
typedef struct {
    float rs, ls, flux, inertia, bus, amps, volts, speed, accel;
    float current_hz, speed_hz, position_hz, damping;
    uint32_t rate, speed_div, position_div, timeout_us;
    unsigned poles;
} MotorConfig;
typedef enum { OFF, TORQUE, VELOCITY, POSITION, TRIPPED } Mode;
enum { F_DRIVER=1, F_CURRENT=2, F_ENCODER=4, F_MATH=8, F_TIMING=16, F_ALIGN=32 };
typedef struct {
    const MotorConfig *cfg;
    MotorPort io;
    PI d, q, velocity;
    Mode mode;
    uint32_t faults, tick, stamp, last_us;
    float last_angle, angle, omega, zero, command, speed_ref, target_w, target_i;
    float id, iq, electrical, duty[3];
    int direction, ready, seen;
} Motor;
/* Single writer: invoke from the control context or while its IRQ is masked. */
int motor_init(Motor *, const MotorConfig *, MotorPort);
int motor_calibrate(Motor *, int direction, float electrical_zero);
int motor_request(Motor *, Mode, float setpoint);
void motor_step(Motor *, uint32_t now_us);
void motor_stop(Motor *);
void motor_trip(Motor *, uint32_t fault);
int motor_reset(Motor *);
void foc_svpwm(float alpha, float beta, float bus, float duty[3]);
#endif

