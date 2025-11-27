#include <Arduino.h>
#include <KalmanFilter.h>
#include <MPU6050Filter.h>

MPU6050Filter mpu;


void setup() {
  Serial.begin(115200);

  if (!mpu.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) {
      Serial.print(".");
      delay(10);
    }
  }
}

void loop() {

  mpu.update();
  float pitch = mpu.getPitch();
  float roll = mpu.getRoll();

  Serial.print("Pitch: ");
  Serial.print(pitch);
  Serial.print(" Roll: ");
  Serial.println(roll);
  // put your main code here, to run repeatedly:
}