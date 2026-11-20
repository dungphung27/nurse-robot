#ifndef OPENCR_NEW_LDS_DRIVER_H
#define OPENCR_NEW_LDS_DRIVER_H

#include <Arduino.h>
#include "config.h"

typedef struct {
    uint16_t range;
    uint16_t intensity;
    uint16_t reserved;
} LDS_Packet;

typedef struct {
    uint8_t state;
    uint8_t buffer_index;
    uint8_t buffer[42];
    uint16_t index;
    uint16_t packet_index;
    uint32_t motor_speed;
    uint32_t motor_speed_sum;
    uint32_t scan_time;
    float angle_min;
    float angle_max;
    float angle_increment;
    float range_min;
    float range_max;
    LDS_Packet data[OPENCR_NEW_LDS_SAMPLES];
} LDS_Scan;

void LDS_Init(HardwareSerial *serial);
void LDS_Reset(LDS_Scan *scan);
bool LDS_Update(LDS_Scan *scan);

#endif
