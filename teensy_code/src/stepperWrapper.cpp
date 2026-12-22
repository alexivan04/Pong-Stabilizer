#include "stepperWrapper.h"

stepperWrapper::stepperWrapper(uint8_t dir, uint8_t step, MT6835* encoder)
    : _dir(dir), _step(step), _encoder(encoder) {}

void stepperWrapper::begin() {
    pinMode(_dir, OUTPUT);
    pinMode(_step, OUTPUT);
    digitalWriteFast(_dir, HIGH);   // matches _dirForward
    
    _sTimer.begin([this] { this->tick(); }, 20);
}

void stepperWrapper::tick() {
    if (_stepPulseActive) {
        digitalWriteFast(_step, LOW);
        _stepPulseActive = false;
    }

    _accumulator += abs(_currentSpeed);

    if (_dirWait > 0) { _dirWait--; return; }

    if (_accumulator >= 50000.0f && _currentSpeed != 0) {
        // The DM556 needs DIR stable before the STEP edge (5 us on paper, see
        // DIR_LEAD_TICKS): after a reversal, set DIR now and step DIR_LEAD_TICKS later.
        bool fwd = _currentSpeed > 0;
        if (fwd != _dirForward) {
            digitalWriteFast(_dir, fwd ? HIGH : LOW);
            _dirForward = fwd;
            _dirWait = DIR_LEAD_TICKS - 1;
            return;
        }
        _accumulator -= 50000.0f;
        _internalSteps += fwd ? 1 : -1;
        _pulses += fwd ? 1 : -1;
        digitalWriteFast(_step, HIGH);
        _stepPulseActive = true;
    }
}

// ==========================================
long long stepperWrapper::getActualPosition() {
    if (_encoder != nullptr) {
        long long rawPulses = _encoder->getRawPulses();
        return (rawPulses * (long long)MOTOR_PPR) / (long long)ENCODER_PPR;
    }
    // internal counter if no encoder
    return _internalSteps;
}

void stepperWrapper::rawPulse(bool positive) {
    digitalWriteFast(_dir, positive ? HIGH : LOW);
    _dirForward = positive;   // tick() relies on knowing the pin's level
    _pulses += positive ? 1 : -1;
    delayMicroseconds(100);   // DIR settled before the STEP edge (see DIR_LEAD_TICKS)
    digitalWriteFast(_step, HIGH);
    delayMicroseconds(5);
    digitalWriteFast(_step, LOW);
}

long long stepperWrapper::getSteps() {
    return getActualPosition();
}

void stepperWrapper::setCurrentPositionInSteps(long long steps) {
    _internalSteps = steps;
    _targetStep = steps;
    // offset pe encoder daca folosim
}

void stepperWrapper::setTargetRPM(float rpm) {
    _targetSpeed = (rpm / 60.0f) * MOTOR_PPR;
}

void stepperWrapper::setMaxRPM(float rpm) {
    _maxSpeed = (rpm / 60.0f) * MOTOR_PPR;
}

void stepperWrapper::setAccelerationRate(float accelRate) {
    _accel = accelRate; 
}

void stepperWrapper::setTrack(long long target, float speedStepsPerS) {
    _targetStep = target;
    _ffSpeed = speedStepsPerS;
    _track = true;
    long long err = _targetStep - getActualPosition();
    if (err > TRACK_DEADBAND) err -= TRACK_DEADBAND;
    else if (err < -TRACK_DEADBAND) err += TRACK_DEADBAND;
    else err = 0;
    float s = _ffSpeed + TRACK_KP * (float)err;
    _currentSpeed = constrain(s, -TRACK_MAX, TRACK_MAX);
}

void stepperWrapper::update() {
    if (_track) return;   // setTrack() sets the speed itself
    if (_runWithoutPosition) {
        // speed mode, no encoder
        if (_currentSpeed < _targetSpeed) {
            _currentSpeed += _accel;
            if (_currentSpeed > _targetSpeed) _currentSpeed = _targetSpeed;
        } else if (_currentSpeed > _targetSpeed) {
            _currentSpeed -= _accel;
            if (_currentSpeed < _targetSpeed) _currentSpeed = _targetSpeed;
        }
        
    } else {
        // with encoder
        long long currentPos = getActualPosition();
        long long error = _targetStep - currentPos;
        
        if (abs(error) <= 2) {
            _currentSpeed = 0;
            return;
        }

        float desiredSpeed = (float)error * _Kp;
        
        if (desiredSpeed > _maxSpeed) desiredSpeed = _maxSpeed;
        if (desiredSpeed < -_maxSpeed) desiredSpeed = -_maxSpeed;
        
        if (_currentSpeed < desiredSpeed) {
            _currentSpeed += _accel;
            if (_currentSpeed > desiredSpeed) _currentSpeed = desiredSpeed;
        } else if (_currentSpeed > desiredSpeed) {
            _currentSpeed -= _accel;
            if (_currentSpeed < desiredSpeed) _currentSpeed = desiredSpeed;
        }
    }
}
