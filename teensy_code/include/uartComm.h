#ifndef UART_COMM_H
#define UART_COMM_H

#include <Arduino.h>

// --- COMMUNICATION PROTOCOL ---
const byte START_BYTE = 0xAA;
const byte END_BYTE = 0xBB;
const byte PACKET_TYPE_BALL_DATA = 1;
const byte PACKET_TYPE_PID_UPDATE = 2;
const byte PACKET_TYPE_START = 3;
const byte PACKET_TYPE_PATTERN_CHANGE = 4;  // bidirectional: pattern index
const byte PACKET_TYPE_TARGET_POS     = 5;  // Teensy -> Pi: current target (tx, ty) + plate height deg
const byte PACKET_TYPE_BOUNCE_HEIGHT  = 7;  // Pi -> Teensy: how high the ball should bounce (float, mm)
const byte PACKET_TYPE_BOUNCE_STATUS  = 6;  // Teensy -> Pi: the bounce pattern's state (bounce.cpp)
const byte PACKET_TYPE_ESTOP          = 8;  // Pi -> Teensy: emergency stop on (1) / off (0)
const byte PACKET_TYPE_FALSE_BALL     = 9;  // Teensy -> Pi: the "ball" didn't roll when leaned on (x, y mm)
const byte PACKET_TYPE_CONTROLLER     = 10; // both ways: the balancing controller, 0 PID, 1 LQR, 2 MPC (modelControl.h)

struct __attribute__((packed)) BallData {
  uint8_t is_found;
  float x;
  float y;
  float z;
};

struct __attribute__((packed)) PIDValues {
    float P;
    float I;
    float D;
};

extern BallData ballData;
extern float ballExtra[3];             // the ball packet's trailing floats
extern volatile uint32_t ballPackets;  // ball packets received so far
extern PIDValues pidValues;
extern volatile float bounceHeight;    // the requested bounce height, mm (bounce.cpp limits it)
extern volatile boolean isStarted;
// Emergency stop (Pi's STOP button): ball data reads "not found", the PID's tilt
// eases to level and the plate holds its height; a bounce run ends first.
extern volatile bool estopActive;

void checkSerial();
void sendPatternChange(uint8_t patternIndex);
void sendTargetPos(float tx, float ty, float heightDeg);
void sendBounceStatus(const uint8_t *payload, uint8_t size);
void sendFalseBall(float x, float y);
void sendController(uint8_t mode);

#endif // UART_COMM_H