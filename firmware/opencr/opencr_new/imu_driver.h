#ifndef OPENCR_NEW_IMU_DRIVER_H
#define OPENCR_NEW_IMU_DRIVER_H

#include <Arduino.h>
#include <IMU.h>

typedef struct {
    float ax, ay, az;        // m/s^2
    float gx, gy, gz;        // rad/s
    float roll, pitch, yaw;  // rad; yaw đã lọc wrap-safe
    float yaw_deg;           // deg, backup-compatible; yaw đã lọc wrap-safe
} IMU_Data;

void IMU_Init(void);
void IMU_Update(IMU_Data *d);
float IMU_GetGyroZBias(void);

#endif
