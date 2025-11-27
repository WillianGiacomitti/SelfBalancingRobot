#include "EncoderHall.h"

// Inicialização dos ponteiros estáticos
EncoderHall* EncoderHall::instances[2] = {nullptr, nullptr};
int EncoderHall::instanceCount = 0;

// =======================
// Construtor
// =======================
EncoderHall::EncoderHall(uint8_t pinA, uint8_t pinB, int pulsesPerRevolution, float wheelRadius)
: _pinA(pinA), _pinB(pinB), _pulsesPerRevolution(pulsesPerRevolution),
  _wheelRadius(wheelRadius), _pulseCount(0), _direction(1),
  _lastState(0), _lastTime(0), _lastPulses(0)
{
    instanceId = instanceCount;
    if (instanceCount < 2) {
        instances[instanceCount++] = this;
    }
}

// =======================
// Inicialização
// =======================
void EncoderHall::begin() {
    pinMode(_pinA, INPUT_PULLUP);
    pinMode(_pinB, INPUT_PULLUP);

    _lastState = (digitalRead(_pinA) << 1) | digitalRead(_pinB);

    if (instanceId == 0) {
        attachInterrupt(digitalPinToInterrupt(_pinA), handleInterruptA0, CHANGE);
        attachInterrupt(digitalPinToInterrupt(_pinB), handleInterruptB0, CHANGE);
    } else if (instanceId == 1) {
        attachInterrupt(digitalPinToInterrupt(_pinA), handleInterruptA1, CHANGE);
        attachInterrupt(digitalPinToInterrupt(_pinB), handleInterruptB1, CHANGE);
    }
}

// =======================
// Manipulação de interrupções
// =======================
void EncoderHall::handleInterrupt(bool channelAChanged) {
    uint8_t stateA = digitalRead(_pinA);
    uint8_t stateB = digitalRead(_pinB);
    uint8_t newState = (stateA << 1) | stateB;

    int8_t transition = (_lastState << 2) | newState;

    // Tabela de transição de quadratura
    switch (transition) {
        case 0b0001:
        case 0b0111:
        case 0b1110:
        case 0b1000:
            _pulseCount++;
            _direction = +1;
            break;
        case 0b0010:
        case 0b0100:
        case 0b1101:
        case 0b1011:
            _pulseCount--;
            _direction = -1;
            break;
        default:
            break;
    }

    _lastState = newState;
}

// =======================
// ISRs (duas instâncias)
// =======================
void EncoderHall::handleInterruptA0() { if (instances[0]) instances[0]->handleInterrupt(true); }
void EncoderHall::handleInterruptB0() { if (instances[0]) instances[0]->handleInterrupt(false); }
void EncoderHall::handleInterruptA1() { if (instances[1]) instances[1]->handleInterrupt(true); }
void EncoderHall::handleInterruptB1() { if (instances[1]) instances[1]->handleInterrupt(false); }

// =======================
// Leitura dos parâmetros
// =======================
long EncoderHall::getPulses() const { return _pulseCount; }

int EncoderHall::getDirection() const { return _direction; }

float EncoderHall::getRPM() {
    unsigned long now = millis();
    unsigned long deltaT = now - _lastTime;
    if (deltaT == 0) return 0.0;

    long deltaP = _pulseCount - _lastPulses;

    _lastPulses = _pulseCount;
    _lastTime = now;

    float revs = (float)deltaP / _pulsesPerRevolution;
    float minutes = deltaT / 60000.0;
    return revs / minutes;
}

float EncoderHall::getSpeed() {
    if (_wheelRadius <= 0) return 0.0;
    float rpm = getRPM();
    return (rpm * 2.0 * PI * _wheelRadius) / 60.0;
}

void EncoderHall::update() {
    // Opcional — aqui pode calcular média móvel, filtrar, etc.
}
