#ifndef OPENCR_NEW_MECANUM_DRIVER_H
#define OPENCR_NEW_MECANUM_DRIVER_H

#include <Arduino.h>
#include "config.h"

#define MECANUM_WHEELS 4

enum { W_FL = 0, W_FR = 1, W_RL = 2, W_RR = 3 };

typedef struct {
    volatile long ticks;
    volatile uint32_t last_isr_us;
    long last_ticks;
    float rpm;
    float rpm_filtered;
    float fbuf[OPENCR_NEW_FILTER_SIZE];
    uint8_t fidx;
    bool invert;
} Wheel_Encoder;

typedef struct {
    float kp, ki, kd;
    float integral;
    float last_error;
    float target_rpm;
    int pwm;
    int last_pwm;
} Wheel_PID;

typedef struct {
    long ticks[MECANUM_WHEELS];
    float rpm[MECANUM_WHEELS];
    int pwm[MECANUM_WHEELS];
    float vx;
    float vy;
    float wz;
} Mecanum_State;

void Mecanum_Init(void);
void Mecanum_SetVelocity(float vx, float vy, float wz);
void Mecanum_Stop(void);
void Mecanum_Update(void);
void Mecanum_ReadState(Mecanum_State *s);

#endif
