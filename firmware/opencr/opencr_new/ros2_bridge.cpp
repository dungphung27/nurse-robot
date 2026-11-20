#include "ros2_bridge.h"

static char    _buf[96];
static uint8_t _idx = 0;

static void _parse(char *line);

// void Bridge_Init(uint32_t baud) {
//     Serial.begin(baud);
// }

void Bridge_SendIMU(float ax, float ay, float az,
                    float gx, float gy, float gz,
                    float roll, float pitch, float yaw) {
    Serial.print("I,");
    Serial.print(ax, 4);    Serial.print(",");
    Serial.print(ay, 4);    Serial.print(",");
    Serial.print(az, 4);    Serial.print(",");
    Serial.print(gx, 4);    Serial.print(",");
    Serial.print(gy, 4);    Serial.print(",");
    Serial.print(gz, 4);    Serial.print(",");
    Serial.print(roll,  4); Serial.print(",");
    Serial.print(pitch, 4); Serial.print(",");
    Serial.println(yaw, 4);
}

void Bridge_SendOdom(float vx, float vy, float wz,
                     const long ticks[4], const float rpm[4], const int pwm[4]) {
    Serial.print("O,");
    Serial.print(vx, 4); Serial.print(",");
    Serial.print(vy, 4); Serial.print(",");
    Serial.print(wz, 4);
    for (uint8_t i = 0; i < 4; i++) {
        Serial.print(","); Serial.print(ticks[i]);
    }
    for (uint8_t i = 0; i < 4; i++) {
        Serial.print(","); Serial.print(rpm[i], 2);
    }
    for (uint8_t i = 0; i < 4; i++) {
        Serial.print(","); Serial.print(pwm[i]);
    }
    Serial.println();
}

void Bridge_SendLDS(const uint16_t ranges[OPENCR_NEW_LDS_SAMPLES]) {
    Serial.print("L");
    for (int i = 0; i < OPENCR_NEW_LDS_SAMPLES; i++) {
        Serial.print(",");
        Serial.print(ranges[i]);
    }
    Serial.println();
}

void Bridge_Receive(void) {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n') {
            _buf[_idx] = '\0';
            _parse(_buf);
            _idx = 0;
        } else if (c != '\r') {
            if (_idx < sizeof(_buf) - 1) _buf[_idx++] = c;
        }
    }
}

static void _parse(char *line) {
    if (line[0] == 'V') {
        float vx = 0.0f, vy = 0.0f, wz = 0.0f;
        sscanf(line, "V,%f,%f,%f", &vx, &vy, &wz);
        cb_cmd_vel(vx, vy, wz);
    } else if (line[0] == 'M') {
        // Legacy: M,left,right -> treat as vx,wz only, no vy.
        int left = 0, right = 0;
        sscanf(line, "M,%d,%d", &left, &right);
        float vx = (left + right) * 0.5f / 1000.0f;
        float wz = (right - left) / 1000.0f;
        cb_cmd_vel(vx, 0.0f, wz);
    } else if (line[0] == 'S') {
        cb_stop();
    } else if (line[0] == 'P') {
        Serial.println("OK");
    }
}
