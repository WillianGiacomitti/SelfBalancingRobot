#ifndef MPU6050_FILTER_H
#define MPU6050_FILTER_H

#include <Arduino.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "KalmanFilter.h"

class MPU6050Filter {
private:
    Adafruit_MPU6050 mpu;
    KalmanFilter kalmanX;
    KalmanFilter kalmanY;

    unsigned long lastTime;
    float pitch, roll;
    bool initialized;

public:
    MPU6050Filter();

    bool begin();              // Inicializa o sensor
    void update();             // Lê os dados e atualiza os ângulos filtrados
    float getPitch() const;    // Ângulo X (Pitch)
    float getRoll() const;     // Ângulo Y (Roll)
};

#endif