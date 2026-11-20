#include "config.h"
#include "imu_driver.h"
#include "mecanum_driver.h"
#include "lds_driver.h"
#include "ros2_bridge.h"
                                                                                                           
IMU_Data      imu;
Mecanum_State mecanum;
LDS_Scan      lds;

uint32_t t_imu = 0;   // 50Hz
uint32_t t_odom = 0;  // 25Hz
uint32_t t_lds = 0;   // max 10Hz

void cb_cmd_vel(float vx, float vy, float wz) {
    Mecanum_SetVelocity(vx, vy, wz);
}

void cb_stop(void) {
    Mecanum_Stop();
}

void setup() {
    Serial.begin(OPENCR_NEW_BAUD_PC);

   
    Mecanum_Init();

    // LDS_Init(&Serial2);
    // LDS_Reset(&lds);

    IMU_Init();

    delay(500);
    Serial.println("OK MECANUM");
    Serial.print("PRINT_IMU_MS="); Serial.println(OPENCR_NEW_PRINT_IMU_MS);
    Serial.print("PRINT_ODOM_MS="); Serial.println(OPENCR_NEW_PRINT_ODOM_MS);
}

void loop() {
    uint32_t now = millis();
    IMU_Update(&imu);
    Mecanum_Update();

    if (now - t_imu >= OPENCR_NEW_PRINT_IMU_MS) {
        t_imu = now;
        Bridge_SendIMU(
            imu.ax, imu.ay, imu.az,
            imu.gx, imu.gy, imu.gz,
            imu.roll, imu.pitch, imu.yaw
        );
    }

    if (now - t_odom >= OPENCR_NEW_PRINT_ODOM_MS) {
        t_odom = now;
        Mecanum_ReadState(&mecanum);
        Bridge_SendOdom(
            mecanum.vx, mecanum.vy, mecanum.wz,
            mecanum.ticks, mecanum.rpm, mecanum.pwm
        );
    }



    Bridge_Receive();
}
