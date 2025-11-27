#ifndef ENCODER_HALL_H
#define ENCODER_HALL_H

#include <Arduino.h>

class EncoderHall {
public:
    EncoderHall(uint8_t pinA, uint8_t pinB, int pulsesPerRevolution, float wheelRadius = 0.0);

    void begin();
    void update();  // opcional, caso queira calcular RPM periodicamente

    long getPulses() const;
    int getDirection() const;   // +1 horário, -1 anti-horário
    float getRPM();
    float getSpeed();           // m/s (se raio for definido)

private:
    static void handleInterruptA0();
    static void handleInterruptB0();
    static void handleInterruptA1();
    static void handleInterruptB1();

    void handleInterrupt(bool channelAChanged);

    uint8_t _pinA;
    uint8_t _pinB;
    int _pulsesPerRevolution;
    float _wheelRadius;

    volatile long _pulseCount;
    volatile int _direction;
    volatile uint8_t _lastState;

    unsigned long _lastTime;
    long _lastPulses;

    // ====== Suporte a múltiplas instâncias (ex: 2 encoders) ======
    static EncoderHall* instances[2];
    static int instanceCount;
    int instanceId;
};

#endif