#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <Arduino.h>

class KalmanFilter {
private:
    float Q_angle;
    float Q_bias;
    float R_measure;

    float angle;
    float bias;
    float rate;
    float P[2][2];

public:
    KalmanFilter();

    void init(float Q_angle = 0.001, float Q_bias = 0.003, float R_measure = 0.03);
    float update(float newAngle, float newRate, float dt);

    float getAngle() const { return angle; }
    float getBias() const { return bias; }

    void setAngle(float newAngle) { angle = newAngle; }
    void setQangle(float newQangle) { Q_angle = newQangle; }
    void setQbias(float newQbias) { Q_bias = newQbias; }
    void setRmeasure(float newRmeasure) { R_measure = newRmeasure; }
};

#endif