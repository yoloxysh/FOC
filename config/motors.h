#ifndef MOTORS_H
#define MOTORS_H
#include "core/foc.h"
/* SI units. Separate profiles may share a common control clock. */
#define CONTROL_HZ 20000u
#define SPEED_HZ 1000u
#define POSITION_HZ 200u
#if CONTROL_HZ % SPEED_HZ || SPEED_HZ % POSITION_HZ
#error Control rates must divide exactly
#endif
/* 2804 12N14P, nominal bus. Use designated fields for board overrides. */
#define MOTOR_2804 { \
    .rs=2.55f, .ls=0.0009f, .flux=0.0035f, .inertia=3.7e-6f, \
    .bus=12.f, .amps=0.15f, .volts=1.5f, .speed=6.2831853f, .accel=12.f, \
    .current_hz=300.f, .speed_hz=15.f, .position_hz=2.f, .damping=0.9f, \
    .rate=CONTROL_HZ, .speed_div=CONTROL_HZ/SPEED_HZ, \
    .position_div=CONTROL_HZ/POSITION_HZ, .timeout_us=5000u, .poles=7u }
#endif
