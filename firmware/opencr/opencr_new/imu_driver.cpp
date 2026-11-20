#include "imu_driver.h"

static cIMU imu;
static float gyro_z_bias = 0.0f;
static float yaw_filt = 0.0f;
static bool yaw_filt_init = false;

static float wrapDeg180(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static float wrapRadPi(float a) {
    while (a > PI) a -= 2.0f * PI;
    while (a < -PI) a += 2.0f * PI;
    return a;
}

static float filterAngleRad(float prev, float input, float alpha) {
    const float err = wrapRadPi(input - prev);
    return wrapRadPi(prev + alpha * err);
}

void IMU_Init(void) {
    imu.begin();
    imu.update();

    double sum = 0.0;
    int cnt = 0;
    for (int i = 0; i < 200; i++) {
        if (imu.update() > 0) {
            sum += (double)imu.gyroData[2];
            cnt++;
        }
        delay(10);
    }
    gyro_z_bias = (cnt > 10) ? (float)(sum / cnt) : 0.0f;
    yaw_filt = wrapDeg180((float)imu.rpy[2]) * DEG_TO_RAD;
    yaw_filt_init = true;
}

void IMU_Update(IMU_Data *d) {
    if (imu.update() <= 0) return;

    // OpenCR cIMU accData là raw count, quy đổi về m/s^2 cho đúng chuẩn ROS IMU.
    static const float ACC_RAW_TO_MPS2 = 9.80665f / 16384.0f;
    d->ax = imu.accData[0] * ACC_RAW_TO_MPS2;
    d->ay = imu.accData[1] * ACC_RAW_TO_MPS2;
    d->az = imu.accData[2] * ACC_RAW_TO_MPS2;

    d->gx = imu.gyroData[0] * DEG_TO_RAD;
    d->gy = imu.gyroData[1] * DEG_TO_RAD;
    d->gz = (imu.gyroData[2] - gyro_z_bias) * DEG_TO_RAD;

    d->roll  = imu.rpy[0] * DEG_TO_RAD;
    d->pitch = imu.rpy[1] * DEG_TO_RAD;

    // OpenCR cIMU đã lọc Madgwick trong imu.rpy[]. Ta lọc thêm yaw nhẹ,
    // nhưng phải lọc theo sai số góc wrap-safe để không nhảy tại biên +/-pi.
    const float yaw_raw = wrapDeg180((float)imu.rpy[2]) * DEG_TO_RAD;
    if (!yaw_filt_init) {
        yaw_filt = yaw_raw;
        yaw_filt_init = true;
    } else {
        yaw_filt = filterAngleRad(yaw_filt, yaw_raw, 0.15f);
    }
    d->yaw = yaw_filt;
    d->yaw_deg = d->yaw * RAD_TO_DEG;

    // Bias tracking nhẹ giống backup, chỉ cập nhật khi gần đứng yên.
    static double bacc = 0.0;
    static int bn = 0;
    const float gz_unbiased = imu.gyroData[2] - gyro_z_bias;
    if (fabsf(gz_unbiased) < 2.0f) {
        bacc += imu.gyroData[2];
        bn++;
        if (bn >= 150) {
            gyro_z_bias = 0.97f * gyro_z_bias + 0.03f * (float)(bacc / bn);
            bacc = 0.0;
            bn = 0;
        }
    } else {
        bacc = 0.0;
        bn = 0;
    }
}

float IMU_GetGyroZBias(void) {
    return gyro_z_bias;
}
