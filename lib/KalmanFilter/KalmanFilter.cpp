#include "KalmanFilter.h"

KalmanFilter::KalmanFilter() {
    init();
}

void KalmanFilter::init(float Q_angle_, float Q_bias_, float R_measure_) {
    Q_angle = Q_angle_;
    Q_bias = Q_bias_;
    R_measure = R_measure_;

    angle = 0.0;
    bias = 0.0;
    rate = 0.0;

    P[0][0] = 0;
    P[0][1] = 0;
    P[1][0] = 0;
    P[1][1] = 0;
}

float KalmanFilter::update(float newAngle, float newRate, float dt) {
    rate = newRate - bias;
    angle += dt * rate;

    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;

    float S = P[0][0] + R_measure;
    float K_gain[2];
    K_gain[0] = P[0][0] / S;
    K_gain[1] = P[1][0] / S;

    float y = newAngle - angle;
    angle += K_gain[0] * y;
    bias += K_gain[1] * y;

    float P00_temp = P[0][0];
    float P01_temp = P[0][1];

    P[0][0] -= K_gain[0] * P00_temp;
    P[0][1] -= K_gain[0] * P01_temp;
    P[1][0] -= K_gain[1] * P00_temp;
    P[1][1] -= K_gain[1] * P01_temp;

    return angle;
}
