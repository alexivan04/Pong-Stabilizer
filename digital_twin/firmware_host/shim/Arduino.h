// Host stand-in for the Arduino/Teensy API, so teensy_code/src compiles unchanged
// on a PC and runs against the digital twin. Time is virtual: it only advances
// when the firmware asks for it (millis, micros, Serial1.available, delays) and
// the host decides how far it may run (see host.cpp).
#pragma once
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <functional>
#include <type_traits>

typedef bool boolean;
typedef uint8_t byte;

#ifndef PI
#define PI 3.14159265358979323846f
#endif
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0

uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
void delayNanoseconds(uint32_t ns);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
inline void digitalWriteFast(uint8_t pin, uint8_t val) { digitalWrite(pin, val); }

template <class T> inline T sq(T x) { return x * x; }
template <class T, class L, class H> inline T constrain(T x, L lo, H hi) {
    return x < (T)lo ? (T)lo : (x > (T)hi ? (T)hi : x);
}
// by value: decltype(a < b ? a : b) would be a reference to a parameter
template <class A, class B> inline typename std::common_type<A, B>::type min(A a, B b) { return a < b ? a : b; }
template <class A, class B> inline typename std::common_type<A, B>::type max(A a, B b) { return a > b ? a : b; }
using std::abs;

#define PROGMEM   // flash on the Teensy; ordinary memory here

class HardwareSerialHost {
public:
    explicit HardwareSerialHost(int id) : id_(id) {}
    void begin(uint32_t) {}
    void addMemoryForWrite(void *, size_t) {}
    int available();
    int read();
    size_t write(uint8_t b);
    size_t write(const uint8_t *buf, size_t n) { for (size_t i = 0; i < n; i++) write(buf[i]); return n; }
    int availableForWrite();
    void print(const char *s);
    void println(const char *s);
    template <class... A> void printf(const char *f, A... a) {
        char b[256]; snprintf(b, sizeof b, f, a...); print(b);
    }
    void flush() {}
private:
    int id_;
};
extern HardwareSerialHost Serial;
extern HardwareSerialHost Serial1;
