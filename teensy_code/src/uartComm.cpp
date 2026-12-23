#include "uartComm.h"
#include "stepperWrapper.h"
#include "modelControl.h"

extern stepperWrapper stepper_1, stepper_2, stepper_3, stepper_4;

// Referenced from main.cpp
extern uint8_t pendingPattern;
extern bool    pendingPatternFlag;

static byte rxBuffer[32];
float ballExtra[3];
volatile uint32_t ballPackets = 0;
volatile float bounceHeight = 40.0f;
volatile bool estopActive = false;
static uint8_t payloadSize = 0;

static void processPacket() {
    byte packetType = rxBuffer[0];

    if (packetType == PACKET_TYPE_BALL_DATA) {
        memcpy(&ballData, &rxBuffer[2], sizeof(BallData));
        if (estopActive) ballData.is_found = 0;
        // the packet's three trailing floats: the frame's age, the height's
        // standard deviation and the ball's height from the camera (bounce.cpp)
        if (rxBuffer[1] >= sizeof(BallData) + sizeof(ballExtra))
            memcpy(ballExtra, &rxBuffer[2 + sizeof(BallData)], sizeof(ballExtra));
        ballPackets++;
    }
    if (packetType == PACKET_TYPE_PID_UPDATE) {
        memcpy(&pidValues, &rxBuffer[2], sizeof(PIDValues));
    }
    if (packetType == PACKET_TYPE_BOUNCE_HEIGHT && rxBuffer[1] == sizeof(float)) {
        float h;
        memcpy(&h, &rxBuffer[2], sizeof(h));
        if (h > 0.0f && h < 1000.0f) bounceHeight = h;   // (also false for NaN)
    }
    if (packetType == PACKET_TYPE_ESTOP && rxBuffer[1] >= 1) {
        bool on = rxBuffer[2] != 0;
        if (on && !estopActive) {
            ballData.is_found = 0;
            pendingPattern     = 0;   // CENTER: a bounce run ends (bounce.cpp), then the plate holds level
            pendingPatternFlag = true;
        }
        estopActive = on;
    }
    if (packetType == PACKET_TYPE_CONTROLLER && rxBuffer[1] >= 1 && rxBuffer[2] <= CTRL_MPC) {
        controlMode = rxBuffer[2];
    }
    if (packetType == PACKET_TYPE_START) {
        isStarted = true;
    }
    // Pi -> Teensy: manual pattern selection
    if (packetType == PACKET_TYPE_PATTERN_CHANGE && rxBuffer[1] >= 1) {
        pendingPattern     = rxBuffer[2];
        pendingPatternFlag = true;
    }
}

// The arms' step pulses for the twin's live mirror (digital_twin/mirror.py), on
// USB: "A <ms since boot> <M0> <M1> <M2> <M3>" every ARM_STREAM_US. Read-only, and never
// waits: a line that does not fit in the USB buffer (nobody reading) is dropped.
const uint32_t ARM_STREAM_US = 5000;
static void streamArms() {
    static uint32_t last = 0;
    uint32_t now = micros();
    if (now - last < ARM_STREAM_US) return;
    last = now;
    char line[64];
    int n = snprintf(line, sizeof line, "A %lu %ld %ld %ld %ld\n", (unsigned long)millis(),
                     (long)stepper_1.getPulses(), (long)stepper_2.getPulses(),
                     (long)stepper_3.getPulses(), (long)stepper_4.getPulses());
    if (n > 0 && Serial.availableForWrite() >= n) Serial.write((const uint8_t *)line, n);
}

void checkSerial() {
    streamArms();
    static enum {
        WAITING_FOR_START,
        READING_PACKET
    } state = WAITING_FOR_START;

    static uint8_t bytesRead = 0;

    while (Serial1.available()) {
        byte b = Serial1.read();

        if (state == WAITING_FOR_START) {
            if (b == START_BYTE) {
                bytesRead = 0;
                state = READING_PACKET;
            }
        }
        else if (state == READING_PACKET) {
            rxBuffer[bytesRead++] = b;

            if (bytesRead == 2) {
                payloadSize = rxBuffer[1];
            }

            if (bytesRead > 1 && bytesRead == (payloadSize + 4)) {
                if (rxBuffer[bytesRead - 1] == END_BYTE) {
                    byte receivedChecksum   = rxBuffer[bytesRead - 2];
                    byte calculatedChecksum = 0;
                    for (int i = 0; i < bytesRead - 2; i++) {
                        calculatedChecksum ^= rxBuffer[i];
                    }
                    if (calculatedChecksum == receivedChecksum) {
                        processPacket();
                    } else {
                        Serial.println("Checksum mismatch!");
                    }
                } else {
                    Serial.println("End byte mismatch!");
                }
                state = WAITING_FOR_START;
            }
        }
    }
}

void sendPatternChange(uint8_t patternIndex) {
    uint8_t payload_size = 1;
    byte checksum = PACKET_TYPE_PATTERN_CHANGE ^ payload_size ^ patternIndex;

    Serial1.write(START_BYTE);
    Serial1.write(PACKET_TYPE_PATTERN_CHANGE);
    Serial1.write(payload_size);
    Serial1.write(patternIndex);
    Serial1.write(checksum);
    Serial1.write(END_BYTE);
}

void sendTargetPos(float tx, float ty, float heightDeg) {
    uint8_t payload[12];
    memcpy(payload,     &tx, 4);
    memcpy(payload + 4, &ty, 4);
    memcpy(payload + 8, &heightDeg, 4);   // plate height setting, deg above the low stop
    uint8_t payload_size = 12;

    byte checksum = PACKET_TYPE_TARGET_POS ^ payload_size;
    for (int i = 0; i < 12; i++) checksum ^= payload[i];

    Serial1.write(START_BYTE);
    Serial1.write(PACKET_TYPE_TARGET_POS);
    Serial1.write(payload_size);
    Serial1.write(payload, 12);
    Serial1.write(checksum);
    Serial1.write(END_BYTE);
}

void sendBounceStatus(const uint8_t *payload, uint8_t size) {
    byte checksum = PACKET_TYPE_BOUNCE_STATUS ^ size;
    for (int i = 0; i < size; i++) checksum ^= payload[i];
    Serial1.write(START_BYTE);
    Serial1.write(PACKET_TYPE_BOUNCE_STATUS);
    Serial1.write(size);
    Serial1.write(payload, size);
    Serial1.write(checksum);
    Serial1.write(END_BYTE);
}

void sendFalseBall(float x, float y) {
    uint8_t payload[8];
    memcpy(payload, &x, 4);
    memcpy(payload + 4, &y, 4);
    byte checksum = PACKET_TYPE_FALSE_BALL ^ sizeof payload;
    for (unsigned i = 0; i < sizeof payload; i++) checksum ^= payload[i];
    Serial1.write(START_BYTE);
    Serial1.write(PACKET_TYPE_FALSE_BALL);
    Serial1.write((uint8_t)sizeof payload);
    Serial1.write(payload, sizeof payload);
    Serial1.write(checksum);
    Serial1.write(END_BYTE);
}

void sendController(uint8_t mode) {
    byte checksum = PACKET_TYPE_CONTROLLER ^ 1 ^ mode;
    Serial1.write(START_BYTE);
    Serial1.write(PACKET_TYPE_CONTROLLER);
    Serial1.write((uint8_t)1);
    Serial1.write(mode);
    Serial1.write(checksum);
    Serial1.write(END_BYTE);
}
