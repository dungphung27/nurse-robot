#ifndef OPENCR_NEW_ROS2_BRIDGE_H
#define OPENCR_NEW_ROS2_BRIDGE_H

#include <Arduino.h>
#include "config.h"

void Bridge_Init(uint32_t baud);
void Bridge_SendIMU(float ax, float ay, float az,
                    float gx, float gy, float gz,
                    float roll, float pitch, float yaw);
void Bridge_SendOdom(float vx, float vy, float wz,
                     const long ticks[4], const float rpm[4], const int pwm[4]);
void Bridge_SendLDS(const uint16_t ranges[OPENCR_NEW_LDS_SAMPLES]);
void Bridge_Receive(void);

extern void cb_cmd_vel(float vx, float vy, float wz);
extern void cb_stop(void);

#endif
