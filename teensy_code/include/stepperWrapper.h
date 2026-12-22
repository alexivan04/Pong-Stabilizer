#ifndef STEPPER_WRAPPER_H
#define STEPPER_WRAPPER_H

#include <Arduino.h>
#include "TeensyTimerTool.h"
#include "MT6835_encoder.h"

// mechanical settings
#define MOTOR_PPR 3200.0f     // microsteps per motor turn (DM556 at 1/16)
#define GEAR_RATIO 5.0f       // 5:1 planetary gearbox between each motor and its arm
// arm angle -> microsteps at the motor
#define DEG_TO_MOTOR_STEPS(deg) ((deg) * MOTOR_PPR * GEAR_RATIO / 360.0f)

class stepperWrapper{
public:
    stepperWrapper(uint8_t dir, uint8_t step, MT6835* encoder);

    void begin();
    void update();

    void setTargetStep(long long target) { _targetStep = target; _track = false; }
    // Follow a smooth trajectory (the bounce dry run): the step rate is the
    // trajectory's own speed plus a stiff correction, with no acceleration limit
    // (the launch needs ~10x the balancing loop's limit). Call every ~1 ms.
    void setTrack(long long target, float speedStepsPerS);
    void setCurrentPositionInSteps(long long steps);
    long long getSteps();
    // one step pulse straight to the driver, not counted in the position
    // (the start-up tune pairs every pulse with one back, so it nets to zero)
    void rawPulse(bool positive);
    // every step pulse sent since boot, signed by DIR (rawPulse included, never
    // reset): what the motor itself was told, for the twin's live mirror. 32 bits,
    // so a read is atomic against the step interrupt.
    int32_t getPulses() const { return _pulses; }

    void setTargetRPM(float rpm); 
    void setRunWithoutPosition(bool state) { _runWithoutPosition = state; }

    void setMaxRPM(float rpm);
    void setAccelerationRate(float accelRate);

private:
    void tick();
    long long getActualPosition();

    uint8_t _dir, _step;
    TeensyTimerTool::PeriodicTimer _sTimer;
    MT6835* _encoder;

    bool _runWithoutPosition = false;

    volatile long long _internalSteps = 0;
    volatile int32_t _pulses = 0;
    volatile long long _targetStep = 0;

    volatile float _currentSpeed = 0;
    float _targetSpeed = 0;

    // Limits in microsteps at the motor; with the 5:1 gearbox one arm degree is
    // 44.4 microsteps. 20000/s = 450 deg/s of arm (375 rpm motor); balancing
    // needs ~110 deg/s. Direct drive was 10000/s (1125 deg/s of arm).
    float _maxSpeed = 20000.0f;
    float _accel = 90.0f * GEAR_RATIO;   // per 5 ms update: the same arm acceleration as direct drive
    float _Kp = 25.0f;          // aggressiveness

    bool  _track = false;
    float _ffSpeed = 0;
    static constexpr float TRACK_KP  = 200.0f;     // 1/s, at 1 ms updates
    // No correction within +-1 microstep: without it the tracking mode stepped back
    // and forth while holding (hundreds of reversals a second, see DIR_LEAD_TICKS)
    static constexpr long long TRACK_DEADBAND = 1;
    // Ticks (20 us) between a DIR change and the next STEP. The DM556 asks for 5 us,
    // but its optocoupler inputs driven at 3.3 V switch one way much slower: with
    // 20 us and the tracking mode's fast reversals, opposite arms drifted apart
    // (M0/M2 step up negative, M1/M3 positive) and bent the plate.
    static constexpr int DIR_LEAD_TICKS = 5;      // 100 us
    static constexpr float TRACK_MAX = 40000.0f;   // microsteps/s (900 deg/s of arm)

    volatile float _accumulator = 0;
    volatile bool _stepPulseActive = false;
    volatile bool _dirForward = true;   // level of the DIR pin (HIGH = forward)
    volatile int  _dirWait = 0;         // ticks left before stepping after a DIR change
};

#endif
