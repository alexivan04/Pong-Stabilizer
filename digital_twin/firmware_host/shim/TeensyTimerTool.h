#pragma once
// PeriodicTimer stand-in: callbacks run from the virtual clock like an ISR
#include "Arduino.h"
namespace TeensyTimerTool {
void registerTimer(std::function<void()> cb, uint32_t period_us);
class PeriodicTimer {
public:
    template <class F> void begin(F cb, uint32_t period_us) { registerTimer(std::function<void()>(cb), period_us); }
};
}
