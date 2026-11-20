#ifndef OPENCR_NEW_CONFIG_H
#define OPENCR_NEW_CONFIG_H

#include <Arduino.h>

#ifndef PI
#define PI 3.14159265358979323846f
#endif

#define OPENCR_NEW_BAUD_PC       115200
#define OPENCR_NEW_BAUD_LDS      230400  


#define OPENCR_NEW_FL_DIR  8
#define OPENCR_NEW_FL_PWM  9
#define OPENCR_NEW_FR_DIR  4
#define OPENCR_NEW_FR_PWM  11
#define OPENCR_NEW_RL_DIR  13
#define OPENCR_NEW_RL_PWM  10
#define OPENCR_NEW_RR_DIR  7
#define OPENCR_NEW_RR_PWM  6

#define OPENCR_NEW_FL_C1   A2
#define OPENCR_NEW_FL_C2   A3
#define OPENCR_NEW_FR_C1   2
#define OPENCR_NEW_FR_C2   3
#define OPENCR_NEW_RL_C1   A4
#define OPENCR_NEW_RL_C2   A5
#define OPENCR_NEW_RR_C1   A0
#define OPENCR_NEW_RR_C2   A1

#define OPENCR_NEW_ENC_INV_FL  true
#define OPENCR_NEW_ENC_INV_FR  false
#define OPENCR_NEW_ENC_INV_RL  true
#define OPENCR_NEW_ENC_INV_RR  false

#define OPENCR_NEW_PULSES_PER_REV 990.0f
#define OPENCR_NEW_DEBOUNCE_US    30
#define OPENCR_NEW_FILTER_SIZE    3

#define OPENCR_NEW_KP             4.6f
#define OPENCR_NEW_KI             2.5f
#define OPENCR_NEW_KD             0.0f
#define OPENCR_NEW_FF_GAIN        2.2f
#define OPENCR_NEW_PWM_RAMP_MAX   10
#define OPENCR_NEW_DISTURBANCE_THRESHOLD 65.0f
#define OPENCR_NEW_BRAKE_LIMIT    15.0f
#define OPENCR_NEW_PID_INTERVAL_MS 20

#define OPENCR_NEW_WHEEL_DIAMETER 0.095f
#define OPENCR_NEW_WHEEL_RADIUS   (OPENCR_NEW_WHEEL_DIAMETER * 0.5f)
#define OPENCR_NEW_WHEEL_BASE_X   0.355f/2  
#define OPENCR_NEW_WHEEL_BASE_Y   0.295f/2  // đã đo thật — sửa lại đúng
#define OPENCR_NEW_RPM_MAX        110.0f
#define OPENCR_NEW_MAX_VX         0.55f
#define OPENCR_NEW_MAX_VY         0.25f
#define OPENCR_NEW_MAX_WZ         1.20f


#define OPENCR_NEW_PRINT_IMU_MS   20
#define OPENCR_NEW_PRINT_ODOM_MS  40
#define OPENCR_NEW_LDS_SAMPLES    360

#endif
  