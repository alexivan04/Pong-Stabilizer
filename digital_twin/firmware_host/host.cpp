// Runs the unchanged Teensy firmware (teensy_code/src) on a PC, in lock-step with
// the MuJoCo twin.
//
// The firmware runs in its own thread on a virtual clock. Every call that reads
// the time or polls the UART costs CALL_COST_NS of virtual time, so the
// firmware's busy-wait loops advance the clock the same way they do on the
// Teensy. Periodic timers (the 20 us stepper ISR) fire from the clock. When the
// clock reaches the limit the host has set (fw_run_until), the firmware thread
// blocks and the host steps the physics.
//
// Step pins are watched: each rising edge counts one step. The DM556 needs DIR
// to be stable for dir_setup_ns before the STEP edge; if it changed later than
// that, the driver still moves in the old direction (counted in dir_errors).
// Time does not pass inside an ISR, so writes there are timed by the delays the
// ISR makes (delayNanoseconds) on top of the ISR's start time.
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>

#include "Arduino.h"
#include "TeensyTimerTool.h"

int firmware_main();   // the firmware's main(), renamed at compile time

namespace {
const uint64_t CALL_COST_NS = 1000;   // virtual time per millis/micros/available call

uint64_t vt_ns = 0;      // virtual time
uint64_t limit_ns = 0;   // the firmware may run until here
bool in_isr = false;
uint64_t isr_ns = 0;     // time spent inside the current ISR (its delays)
uint64_t dir_setup_ns = 0;

struct Timer { std::function<void()> cb; uint64_t period_ns, next_ns; };
std::vector<Timer> timers;
uint64_t next_timer_ns = UINT64_MAX;

uint8_t pins[64] = {0};
uint8_t pins_before[64] = {0};    // level before the last change
uint64_t pin_changed_ns[64] = {0};
struct Stepper { int step_pin = -1, dir_pin = -1; long long steps = 0, dir_errors = 0; };
Stepper steppers[8];
int stepper_of_pin[64];

struct RxByte { uint64_t t_ns; uint8_t b; };
std::deque<RxByte> rx;     // Pi -> Teensy (Serial1), with arrival times
std::vector<uint8_t> tx;   // Teensy -> Pi (Serial1)
long usb_messages = 0;
std::vector<uint8_t> usb;  // Teensy -> USB (Serial), kept only with fw_usb_capture(1)
bool usb_capture = false;
bool verbose = false;

// never destroyed: the firmware thread still waits on them when the process exits
std::mutex &mx = *new std::mutex;
std::condition_variable &cv = *new std::condition_variable;
bool fw_turn = false;
bool started = false;

void yield_to_host() {
    std::unique_lock<std::mutex> lk(mx);
    while (vt_ns >= limit_ns) {
        fw_turn = false;
        cv.notify_all();
        cv.wait(lk, [] { return fw_turn; });
    }
}

void fire_timers() {
    while (next_timer_ns <= vt_ns) {
        in_isr = true;
        uint64_t nxt = UINT64_MAX;
        for (auto &t : timers) {
            while (t.next_ns <= vt_ns) { isr_ns = 0; t.cb(); t.next_ns += t.period_ns; }
            if (t.next_ns < nxt) nxt = t.next_ns;
        }
        next_timer_ns = nxt;
        in_isr = false;
    }
}

void advance(uint64_t ns) {
    if (in_isr) return;          // time does not pass inside an ISR
    vt_ns += ns;
    fire_timers();
    if (vt_ns >= limit_ns) yield_to_host();
}

void advance_to(uint64_t t_ns) {
    while (vt_ns < t_ns) {
        uint64_t step = t_ns - vt_ns;
        if (next_timer_ns > vt_ns && next_timer_ns - vt_ns < step) step = next_timer_ns - vt_ns;
        if (limit_ns > vt_ns && limit_ns - vt_ns < step) step = limit_ns - vt_ns;
        advance(step ? step : 1);
    }
}

void firmware_thread() {
    {
        std::unique_lock<std::mutex> lk(mx);
        cv.wait(lk, [] { return fw_turn; });
    }
    firmware_main();
    // main() never returns on the Teensy; if it does, idle forever
    for (;;) advance(1000000);
}
}  // namespace

// ---------------- Arduino API ----------------
uint32_t millis() { advance(CALL_COST_NS); return (uint32_t)(vt_ns / 1000000ULL); }
uint32_t micros() { advance(CALL_COST_NS); return (uint32_t)(vt_ns / 1000ULL); }
void delay(uint32_t ms) { advance_to(vt_ns + (uint64_t)ms * 1000000ULL); }
void delayMicroseconds(uint32_t us) { if (!in_isr) advance_to(vt_ns + (uint64_t)us * 1000ULL); }
void delayNanoseconds(uint32_t ns) { if (in_isr) isr_ns += ns; else advance_to(vt_ns + ns); }
void pinMode(uint8_t, uint8_t) {}

void digitalWrite(uint8_t pin, uint8_t val) {
    if (pin >= 64) return;
    uint64_t now = vt_ns + (in_isr ? isr_ns : 0);
    uint8_t old = pins[pin];
    uint8_t v = val ? 1 : 0;
    if (v != old) { pins_before[pin] = old; pin_changed_ns[pin] = now; }
    pins[pin] = v;
    int s = stepper_of_pin[pin];
    if (s >= 0 && !old && v) {
        int dp = steppers[s].dir_pin;
        uint8_t dir = pins[dp];
        if (now - pin_changed_ns[dp] < dir_setup_ns && pins_before[dp] != dir) {
            dir = pins_before[dp];      // DIR changed too late: the old direction
            steppers[s].dir_errors++;
        }
        steppers[s].steps += dir ? 1 : -1;
    }
}

int HardwareSerialHost::available() {
    advance(CALL_COST_NS);
    if (id_ != 1) return 0;
    int n = 0;
    for (auto &r : rx) { if (r.t_ns > vt_ns) break; n++; }
    return n;
}
int HardwareSerialHost::read() {
    if (id_ != 1 || rx.empty() || rx.front().t_ns > vt_ns) return -1;
    int b = rx.front().b;
    rx.pop_front();
    return b;
}
size_t HardwareSerialHost::write(uint8_t b) {
    if (id_ == 1) tx.push_back(b);
    else if (usb_capture) usb.push_back(b);
    return 1;
}
// USB with nobody reading fills up and has no room, as on the Teensy
int HardwareSerialHost::availableForWrite() { return id_ == 1 || usb_capture ? 4096 : 0; }
void HardwareSerialHost::print(const char *s) { usb_messages++; if (verbose) fprintf(stderr, "[fw] %s", s); }
void HardwareSerialHost::println(const char *s) { usb_messages++; if (verbose) fprintf(stderr, "[fw] %s\n", s); }
HardwareSerialHost Serial(0);
HardwareSerialHost Serial1(1);

void TeensyTimerTool::registerTimer(std::function<void()> cb, uint32_t period_us) {
    uint64_t p = (uint64_t)period_us * 1000ULL;
    timers.push_back({cb, p, vt_ns + p});
    if (vt_ns + p < next_timer_ns) next_timer_ns = vt_ns + p;
}

// ---------------- host interface (ctypes) ----------------
extern "C" {
void fw_set_stepper(int idx, int step_pin, int dir_pin) {
    steppers[idx].step_pin = step_pin;
    steppers[idx].dir_pin = dir_pin;
    stepper_of_pin[step_pin] = idx;
}
void fw_start(int verbose_usb) {
    verbose = verbose_usb != 0;
    if (started) return;
    started = true;
    std::thread(firmware_thread).detach();
}
// let the firmware run until virtual time t_ns (it blocks there)
void fw_run_until(uint64_t t_ns) {
    std::unique_lock<std::mutex> lk(mx);
    limit_ns = t_ns;
    if (vt_ns >= limit_ns) return;
    fw_turn = true;
    cv.notify_all();
    cv.wait(lk, [] { return !fw_turn; });
}
uint64_t fw_now_ns() { return vt_ns; }
long long fw_steps(int idx) { return steppers[idx].steps; }
long long fw_dir_errors(int idx) { return steppers[idx].dir_errors; }
void fw_set_dir_setup_ns(uint64_t ns) { dir_setup_ns = ns; }
void fw_steps_all(long long *out, int n) { for (int i = 0; i < n; i++) out[i] = steppers[i].steps; }
long fw_usb_messages() { return usb_messages; }
void fw_usb_capture(int on) { usb_capture = on != 0; }
int fw_usb_pop(uint8_t *out, int max) {
    int n = (int)usb.size() < max ? (int)usb.size() : max;
    memcpy(out, usb.data(), n);
    usb.erase(usb.begin(), usb.begin() + n);
    return n;
}
// queue bytes for Serial1, the first arriving at t_ns, then one every byte_ns
void fw_uart_push(const uint8_t *buf, int n, uint64_t t_ns, uint32_t byte_ns) {
    uint64_t t = t_ns;
    if (!rx.empty() && rx.back().t_ns + byte_ns > t) t = rx.back().t_ns + byte_ns;   // the line is busy
    for (int i = 0; i < n; i++, t += byte_ns) rx.push_back({t, buf[i]});
}
int fw_uart_pop(uint8_t *out, int max) {
    int n = (int)tx.size() < max ? (int)tx.size() : max;
    memcpy(out, tx.data(), n);
    tx.erase(tx.begin(), tx.begin() + n);
    return n;
}
}

// stepper_of_pin starts at -1
static struct Init { Init() { for (int &s : stepper_of_pin) s = -1; } } init_;
