#include "mecanum_driver.h"

static const uint8_t DIR_PIN[MECANUM_WHEELS] = {
    OPENCR_NEW_FL_DIR, OPENCR_NEW_FR_DIR, OPENCR_NEW_RL_DIR, OPENCR_NEW_RR_DIR
};
static const uint8_t PWM_PIN[MECANUM_WHEELS] = {
    OPENCR_NEW_FL_PWM, OPENCR_NEW_FR_PWM, OPENCR_NEW_RL_PWM, OPENCR_NEW_RR_PWM
};
static const uint8_t ENC_C1[MECANUM_WHEELS] = {
    OPENCR_NEW_FL_C1, OPENCR_NEW_FR_C1, OPENCR_NEW_RL_C1, OPENCR_NEW_RR_C1
};
static const uint8_t ENC_C2[MECANUM_WHEELS] = {
    OPENCR_NEW_FL_C2, OPENCR_NEW_FR_C2, OPENCR_NEW_RL_C2, OPENCR_NEW_RR_C2
};

static Wheel_Encoder enc[MECANUM_WHEELS];
static Wheel_PID pid[MECANUM_WHEELS];
static uint32_t last_pid_ms = 0;
static float odom_vx = 0.0f, odom_vy = 0.0f, odom_wz = 0.0f;
static float cmd_vx = 0.0f, cmd_vy = 0.0f, cmd_wz = 0.0f;
static uint8_t enc_prev_c1[MECANUM_WHEELS] = {0, 0, 0, 0};

static float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}


static void poll_encoders(void) {
    // OpenCR: A0/A2/A4 khong on dinh voi attachInterrupt nhu Uno PCINT.
    // Polling du cho JG37-520 110RPM neu loop khong bi block.
    for (uint8_t i = 0; i < MECANUM_WHEELS; i++) {
        uint8_t c1 = digitalRead(ENC_C1[i]);
        if (c1 != enc_prev_c1[i]) {
            enc_prev_c1[i] = c1;
            if (c1 == digitalRead(ENC_C2[i])) enc[i].ticks++;
            else enc[i].ticks--;
        }
    }
}

static void set_motor(uint8_t i, int pwm) {
    pwm = constrain(pwm, -255, 255);
    if (pwm == 0) {
        analogWrite(PWM_PIN[i], 0);
        return;
    }

    // User hardware: speed>0 => DIR LOW = TIEN, speed<0 => DIR HIGH = LUI
    digitalWrite(DIR_PIN[i], pwm > 0 ? LOW : HIGH);
    analogWrite(PWM_PIN[i], abs(pwm));
}

static float rpm_from_mps(float mps) {
    return (mps / (2.0f * PI * OPENCR_NEW_WHEEL_RADIUS)) * 60.0f;
}

static float mps_from_rpm(float rpm) {
    return (rpm / 60.0f) * (2.0f * PI * OPENCR_NEW_WHEEL_RADIUS);
}

static void compute_rpm(uint8_t i, float dt) {
    noInterrupts();
    long cur = enc[i].ticks;
    interrupts();

    long delta = cur - enc[i].last_ticks;
    enc[i].last_ticks = cur;

    float raw = 0.0f;
    if (delta != 0) {
        raw = ((float)delta / (OPENCR_NEW_PULSES_PER_REV * 2.0f)) / dt * 60.0f;
    }
    if (enc[i].invert) raw = -raw;
    raw = clampf(raw, -OPENCR_NEW_RPM_MAX, OPENCR_NEW_RPM_MAX);

    enc[i].rpm = raw;
    enc[i].fbuf[enc[i].fidx] = raw;
    enc[i].fidx = (enc[i].fidx + 1) % OPENCR_NEW_FILTER_SIZE;

    float sum = 0.0f;
    for (uint8_t k = 0; k < OPENCR_NEW_FILTER_SIZE; k++) sum += enc[i].fbuf[k];
    enc[i].rpm_filtered = sum / OPENCR_NEW_FILTER_SIZE;
}

static int compute_pid(uint8_t i, float actual_rpm, float dt) {
    Wheel_PID &p = pid[i];
    if (p.target_rpm == 0.0f) {
        p.integral = 0.0f;
        p.last_error = 0.0f;
        p.last_pwm = 0;
        p.pwm = 0;
        return 0;
    }

    float err = p.target_rpm - actual_rpm;
    float abs_err = fabs(err);
    float effective_kp = p.kp;
    if (abs_err > 30.0f) effective_kp = p.kp * 30.0f / abs_err;

    if (p.ki > 0.0f) {
        float lim = 100.0f / p.ki;
        if (abs_err < 30.0f) p.integral += err * dt;
        p.integral = clampf(p.integral, -lim, lim);
    } else {
        p.integral = 0.0f;
    }

    float der = dt > 0.0f ? (err - p.last_error) / dt : 0.0f;
    p.last_error = err;

    float out = p.target_rpm * OPENCR_NEW_FF_GAIN
              + effective_kp * err
              + p.ki * p.integral
              + p.kd * der;

    if (p.target_rpm > 0.0f) out = clampf(out, -OPENCR_NEW_BRAKE_LIMIT, 255.0f);
    else                     out = clampf(out, -255.0f, OPENCR_NEW_BRAKE_LIMIT);

    int target_pwm = (int)out;
    int diff = target_pwm - p.last_pwm;
    if (abs_err < OPENCR_NEW_DISTURBANCE_THRESHOLD) {
        if (diff > OPENCR_NEW_PWM_RAMP_MAX) target_pwm = p.last_pwm + OPENCR_NEW_PWM_RAMP_MAX;
        else if (diff < -OPENCR_NEW_PWM_RAMP_MAX) target_pwm = p.last_pwm - OPENCR_NEW_PWM_RAMP_MAX;
    }

    p.last_pwm = target_pwm;
    p.pwm = target_pwm;
    return target_pwm;
}

static void update_body_velocity(void) {
    float vfl = mps_from_rpm(enc[W_FL].rpm_filtered);
    float vfr = mps_from_rpm(enc[W_FR].rpm_filtered);
    float vrl = mps_from_rpm(enc[W_RL].rpm_filtered);
    float vrr = mps_from_rpm(enc[W_RR].rpm_filtered);
    float k = OPENCR_NEW_WHEEL_BASE_X + OPENCR_NEW_WHEEL_BASE_Y;


    odom_vx = (vfl + vfr + vrl + vrr) * 0.25f;
    odom_vy = (-vfl + vfr + vrl - vrr) * 0.25f;
    odom_wz = (-vfl + vfr - vrl + vrr) / (4.0f * k);
}

static void apply_velocity_targets(bool reset_pid) {
    float k = OPENCR_NEW_WHEEL_BASE_X + OPENCR_NEW_WHEEL_BASE_Y;
    float wheel_mps[MECANUM_WHEELS] = {
        cmd_vx - cmd_vy - k * cmd_wz,
        cmd_vx + cmd_vy + k * cmd_wz,
        cmd_vx + cmd_vy - k * cmd_wz,
        cmd_vx - cmd_vy + k * cmd_wz
    };

    for (uint8_t i = 0; i < MECANUM_WHEELS; i++) {
        pid[i].target_rpm = clampf(rpm_from_mps(wheel_mps[i]),
                                   -OPENCR_NEW_RPM_MAX, OPENCR_NEW_RPM_MAX);
        if (reset_pid) {
            pid[i].integral = 0.0f;
            pid[i].last_error = 0.0f;
        }
    }
}

void Mecanum_Init(void) {
    const bool inv[MECANUM_WHEELS] = {
        OPENCR_NEW_ENC_INV_FL, OPENCR_NEW_ENC_INV_FR,
        OPENCR_NEW_ENC_INV_RL, OPENCR_NEW_ENC_INV_RR
    };

    for (uint8_t i = 0; i < MECANUM_WHEELS; i++) {
        pinMode(DIR_PIN[i], OUTPUT);
        pinMode(PWM_PIN[i], OUTPUT);
        pinMode(ENC_C1[i], INPUT_PULLUP);
        pinMode(ENC_C2[i], INPUT_PULLUP);
        enc[i] = {0, 0, 0, 0, 0, {0}, 0, inv[i]};
        enc_prev_c1[i] = digitalRead(ENC_C1[i]);
        pid[i] = {OPENCR_NEW_KP, OPENCR_NEW_KI, OPENCR_NEW_KD, 0, 0, 0, 0, 0};
        set_motor(i, 0);
    }

    last_pid_ms = millis();
}


static float last_cmd_vx = 0.0f, last_cmd_vy = 0.0f, last_cmd_wz = 0.0f;

void Mecanum_SetVelocity(float vx, float vy, float wz) {
    cmd_vx = clampf(vx, -OPENCR_NEW_MAX_VX, OPENCR_NEW_MAX_VX);
    cmd_vy = clampf(vy, -OPENCR_NEW_MAX_VY, OPENCR_NEW_MAX_VY);
    cmd_wz = clampf(wz, -OPENCR_NEW_MAX_WZ, OPENCR_NEW_MAX_WZ);


    bool changed = fabs(cmd_vx - last_cmd_vx) > 0.01f || fabs(cmd_vy - last_cmd_vy) > 0.01f || fabs(cmd_wz - last_cmd_wz) > 0.05f;
    last_cmd_vx = cmd_vx;
    last_cmd_vy = cmd_vy;
    last_cmd_wz = cmd_wz;

    apply_velocity_targets(changed);
}

void Mecanum_Stop(void) {
    cmd_vx = 0.0f;
    cmd_vy = 0.0f;
    cmd_wz = 0.0f;
    last_cmd_vx = 0.0f;
    last_cmd_vy = 0.0f;
    last_cmd_wz = 0.0f;

    for (uint8_t i = 0; i < MECANUM_WHEELS; i++) {
        pid[i].target_rpm = 0.0f;
        pid[i].integral = 0.0f;
        pid[i].last_error = 0.0f;
        pid[i].last_pwm = 0;
        pid[i].pwm = 0;
        set_motor(i, 0);
    }
}

void Mecanum_Update(void) {
    poll_encoders();

    uint32_t now = millis();
    if (now - last_pid_ms < OPENCR_NEW_PID_INTERVAL_MS) return;

    float dt = (now - last_pid_ms) / 1000.0f;
    last_pid_ms = now;

    apply_velocity_targets(false);
    for (uint8_t i = 0; i < MECANUM_WHEELS; i++) compute_rpm(i, dt);

    for (uint8_t i = 0; i < MECANUM_WHEELS; i++) {
        set_motor(i, compute_pid(i, enc[i].rpm_filtered, dt));
    }
    update_body_velocity();
}

void Mecanum_ReadState(Mecanum_State *s) {
    if (!s) return;
    noInterrupts();
    for (uint8_t i = 0; i < MECANUM_WHEELS; i++) s->ticks[i] = enc[i].ticks;
    interrupts();
    for (uint8_t i = 0; i < MECANUM_WHEELS; i++) {
        s->rpm[i] = enc[i].rpm_filtered;
        s->pwm[i] = pid[i].pwm;
    }
    s->vx = odom_vx;
    s->vy = odom_vy;
    s->wz = odom_wz;
}
