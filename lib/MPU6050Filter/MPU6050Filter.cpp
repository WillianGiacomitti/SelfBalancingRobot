#include "MPU6050Filter.h"

MPU6050Filter::MPU6050Filter()
    : pitch(0.0), roll(0.0), lastTime(0), initialized(false) {}

bool MPU6050Filter::begin() {
    if (!mpu.begin()) {
        return false;
    }

    kalmanX.init();
    kalmanY.init();
    lastTime = micros();
    initialized = true;
    return true;
}

void MPU6050Filter::update() {
    if (!initialized) return;

    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    unsigned long now = micros();
    float dt = (now - lastTime) / 1000000.0;
    lastTime = now;
    if (dt <= 0) return;

    // Ângulos do acelerômetro
    float accelRoll  = atan2(a.acceleration.y, a.acceleration.z) * 180 / PI;
    float accelPitch = atan(-a.acceleration.x /
                           sqrt(a.acceleration.y * a.acceleration.y +
                                a.acceleration.z * a.acceleration.z)) * 180 / PI;

    // Taxas do giroscópio
    float gyroRollRate  = g.gyro.x * 180 / PI;
    float gyroPitchRate = g.gyro.y * 180 / PI;

    // Atualização do filtro Kalman
    roll  = kalmanY.update(accelRoll,  gyroRollRate,  dt);
    pitch = kalmanX.update(accelPitch, gyroPitchRate, dt);
}

float MPU6050Filter::getPitch() const {
    return pitch;
}

float MPU6050Filter::getRoll() const {
    return roll;
}
