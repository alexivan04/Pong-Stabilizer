#include "inverseKinematics.h"
#include "uartComm.h"
#include "modelControl.h"

volatile float Kp = 0.149f / UNIT_SCALE;
volatile float Ki = 0.112f / UNIT_SCALE;
volatile float Kd = 0.068f / UNIT_SCALE;

float errX_int = 0, lastErrX = 0;
float errY_int = 0, lastErrY = 0;

float filteredX = 0;
float filteredY = 0;
const float ALPHA = 0.15; 

// Derivative Smoothing Variables
float smoothedDerivX = 0;
float smoothedDerivY = 0;

// Variables for Derivative-on-Measurement
float lastFilteredX = 0;
float lastFilteredY = 0;

// Target velocity for the D term, filtered exactly like the ball so both
// velocities have the same lag and their difference is the real tracking error
float filteredTX = 0, filteredTY = 0;
float lastFilteredTX = 0, lastFilteredTY = 0;
float smoothedTargetDerivX = 0, smoothedTargetDerivY = 0;

// While the ball is lost the filters decay towards 0 (the plate levels out). When
// it comes back they restart from the new measurement: blending from 0 up to the
// ball's position looked like a fast move to the D term and tilted the plate
// several degrees (the "D kick on re-acquisition").
bool wasFound = false;
bool falseBall = false;

void resetPID() {
    errX_int = 0;
    errY_int = 0;
    resetPIDFilters();
}

// everything but the integral, which holds the tilt that keeps the ball still
// (the plate's own level error): for the PID taking over again after a pause
void resetPIDFilters() {
    wasFound = false;
    lastErrX = 0;
    lastErrY = 0;
    filteredX = 0;
    filteredY = 0;
    smoothedDerivX = 0;
    smoothedDerivY = 0;
    lastFilteredX = 0;
    lastFilteredY = 0;
    filteredTX = filteredTY = 0;
    lastFilteredTX = lastFilteredTY = 0;
    smoothedTargetDerivX = smoothedTargetDerivY = 0;
}

// --- INTEGRAL ---
// Frozen while the ball is lost, and emptied over ~1 s when it comes back after a
// longer loss (a re-home has then removed the tilt it was compensating). It is not
// limited to small errors: a tilt offset (e.g. from lost steps) holds the ball far
// from the target, and only the integral can work that off.
const uint32_t I_LOST_MS  = 500;     // a loss this long empties the integral on return
const uint32_t I_BLEED_MS = 1000;
const float I_BLEED_TAU_S = 0.3f;

// PLATE BOUNDARY LIMITS (in mm)
const float PLATE_LIMIT_X = 180.0f * UNIT_SCALE;
const float PLATE_LIMIT_Y = 180.0f * UNIT_SCALE;

float calculateArmAngle(int i, float pitch, float roll) {
    float Zi = h0 + Rp * (sin(roll) * cos(servo_gamma[i]) + sin(pitch) * sin(servo_gamma[i]));
    float Z_target = Zi - L3;
    float X_offset = abs(Rb - Rp); 

    float D = sqrt(sq(X_offset) + sq(Z_target));
    if (D > (L1 + L2)) D = L1 + L2; 

    float gamma_angle = atan2(Z_target, X_offset);
    float cosBeta = (sq(L1) + sq(D) - sq(L2)) / (2 * L1 * D);
    float beta = acos(constrain(cosBeta, -1.0f, 1.0f));

    return (gamma_angle + beta) * 180.0f / PI;
}

// --- MODEL-BASED MODES (modelControl.h): their estimator runs in every mode, so a
// switch takes over from a warm state; BOUNCE always uses the PID (allowModel false).
static const uint32_t CTL_LOST_RESET_MS = 100;   // lost longer: the estimate rests on the target

void computeMotorAngles(float targetX, float targetY, volatile float *motorAngles, bool allowModel) {
    float rawX = 0;
    float rawY = 0;
    bool found = false;

    // Ball Bounds Checking
    if (ballData.is_found) {
        if (abs(ballData.x) <= PLATE_LIMIT_X && abs(ballData.y) <= PLATE_LIMIT_Y) {
            rawX = ballData.x;
            rawY = ballData.y;
            found = true;
        } else {
            rawX = 0;
            rawY = 0;
        }
    }

    if (found && !wasFound) {
        filteredX = lastFilteredX = rawX;
        filteredY = lastFilteredY = rawY;
        filteredTX = lastFilteredTX = targetX;
        filteredTY = lastFilteredTY = targetY;
        smoothedDerivX = smoothedDerivY = 0;
        smoothedTargetDerivX = smoothedTargetDerivY = 0;
    }
    wasFound = found;

    // EMA Filter
    filteredX = (ALPHA * rawX) + ((1.0f - ALPHA) * filteredX);
    filteredY = (ALPHA * rawY) + ((1.0f - ALPHA) * filteredY);
    filteredTX = (ALPHA * targetX) + ((1.0f - ALPHA) * filteredTX);
    filteredTY = (ALPHA * targetY) + ((1.0f - ALPHA) * filteredTY);

    float errorX = filteredX - targetX;
    float errorY = filteredY - targetY;

    // EXACT TIMING
    static uint32_t lastTime = 0;
    uint32_t now = millis();
    float dt = (now - lastTime) / 1000.0f; 
    if (dt <= 0.0f || dt > 0.1f) dt = 0.01f; 
    lastTime = now;

    // --- D TERM: BALL VELOCITY RELATIVE TO THE TARGET'S ---
    // Still derivative on measurement (no kick when the pattern jumps), but a
    // ball that moves along with a moving target isn't braked any more; braking
    // it made the ball lag the circle/figure-8 by ~0.4 s and swing wide.
    // With a still target (CENTER) this is the same as before.

    // --- INTEGRAL: see I_LOST_MS ---
    static uint32_t lostSince = 0, bleedUntil = 0;
    if (!ballData.is_found) {
        if (lostSince == 0) lostSince = now ? now : 1;
    } else if (lostSince != 0) {
        if (now - lostSince >= I_LOST_MS) bleedUntil = now + I_BLEED_MS;
        lostSince = 0;
    }
    // --- the model's estimate (all modes) and its command (LQR / MPC) ---
    static uint32_t seenPackets = 0, ctlLostSince = 0;
    static bool ctlHad = false;
    bool fresh = ballPackets != seenPackets;
    seenPackets = ballPackets;
    const float tgtIn[2] = {targetX, targetY}, meas[2] = {rawX, rawY};
    if (found) {
        bool longLoss = ctlLostSince != 0 && now - ctlLostSince >= I_LOST_MS;
        for (int a = 0; a < 2; a++) {
            if (!ctlHad || !ctlAxis[a].valid) ctlReset(ctlAxis[a], meas[a]);
            if (longLoss) ctlAxis[a].d = 0;            // re-homed meanwhile: its level error is gone
            if (fresh) ctlMeasure(ctlAxis[a], meas[a]);
        }
        ctlLostSince = 0;
        ctlHad = true;
    } else {
        if (ctlLostSince == 0) ctlLostSince = now ? now : 1;
        if (now - ctlLostSince >= CTL_LOST_RESET_MS)
            for (int a = 0; a < 2; a++) { ctlAxis[a].x = tgtIn[a]; ctlAxis[a].v = 0; }
        ctlHad = false;
    }
    // a frame or two without the ball: main.cpp's target drops to the centre, which the
    // PID doesn't feel (its position drops too) but the model would chase from where it
    // still thinks the ball is; so it keeps the last target until the estimate rests
    static float tgtHeld[2] = {0, 0};
    bool shortLoss = !found && now - ctlLostSince < CTL_LOST_RESET_MS;
    float tgt[2];
    for (int a = 0; a < 2; a++) {
        if (found) tgtHeld[a] = tgtIn[a];
        tgt[a] = shortLoss ? tgtHeld[a] : tgtIn[a];
    }
    // (BOUNCE mixes the PID's output with its own: the model's plate is not the real one there)
    if (!allowModel) ctlAxis[0].d = ctlAxis[1].d = 0;
    bool model = allowModel && controlMode != CTRL_PID;
    float uModel[2] = {0, 0};
    // the solve time, logged on USB every 10 s (the loop has 5 ms)
    static uint32_t ctlMaxUs = 0, ctlLogged = 0;
    uint32_t ctlT0 = micros();
    if (model) {
        for (int a = 0; a < 2; a++) {
            if (controlMode == CTRL_LQR) {
                float rd = 0, rdd = 0;
                if (ctlPreviewOk) {
                    float D = ctlPreviewDt(), r1 = ctlPreview[a][0], r2 = ctlPreview[a][1];
                    rd  = (-3 * tgt[a] + 4 * r1 - r2) / (2 * D);
                    rdd = (tgt[a] - 2 * r1 + r2) / (D * D);
                }
                uModel[a] = ctlLQR(ctlAxis[a], tgt[a], rd, rdd);
            } else {
                uModel[a] = ctlMPC(ctlAxis[a], a, tgt[a]);
            }
        }
        uint32_t us = micros() - ctlT0;
        if (us > ctlMaxUs) ctlMaxUs = us;
        if (now - ctlLogged >= 10000) {
            ctlLogged = now;
            Serial.printf("ctl %s: longest %lu us of the 5000 us tick\n", controlMode == CTRL_LQR ? "LQR" : "MPC",
                          (unsigned long)ctlMaxUs);
            ctlMaxUs = 0;
        }
    }

    // --- FALSE BALL: see FALSE_* in inverseKinematics.h ---
    static uint32_t stillSince = 0, falseLostSince = 0, falseSent = 0;
    static float stillX = 0, stillY = 0, falseX = 0, falseY = 0;
    if (found) {
        falseLostSince = 0;
        if (falseBall) {
            if (sqrtf(sq(rawX - falseX) + sq(rawY - falseY)) > FALSE_FREE_MM) falseBall = false;
        } else {
            float leanX = model ? uModel[0] : pidValues.P * errorX + pidValues.I * errX_int;
            float leanY = model ? uModel[1] : pidValues.P * errorY + pidValues.I * errY_int;
            bool leaning = sqrtf(sq(errorX) + sq(errorY)) >= FALSE_ERR_MM &&
                           sqrtf(sq(leanX) + sq(leanY)) >= FALSE_LEAN_DEG;
            if (!leaning) stillSince = 0;
            else if (stillSince == 0 || sqrtf(sq(rawX - stillX) + sq(rawY - stillY)) > FALSE_STILL_MM) {
                stillSince = now ? now : 1; stillX = rawX; stillY = rawY;
            } else if (now - stillSince >= FALSE_HOLD_MS) {
                falseBall = true; falseX = rawX; falseY = rawY; falseSent = 0; stillSince = 0;
                Serial.printf("false ball at %.0f, %.0f mm: it didn't roll\n", rawX, rawY);
            }
        }
    } else if (falseBall) {
        if (falseLostSince == 0) falseLostSince = now ? now : 1;
        if (now - falseLostSince >= FALSE_LOST_MS) falseBall = false;
    } else stillSince = 0;
    if (falseBall && (falseSent == 0 || now - falseSent >= 500)) {   // again, in case the Pi missed it
        falseSent = now ? now : 1;
        sendFalseBall(falseX, falseY);
    }
    // level: the integral goes (the tilt it held is the one being undone)
    bool level = falseBall || estopActive;
    if (level) { errX_int = 0; errY_int = 0; ctlAxis[0].d = ctlAxis[1].d = 0; }

    const float intLimit = 50.0f * UNIT_SCALE;
    if (ballData.is_found && !level) {
        errX_int += errorX * dt;
        errY_int += errorY * dt;
        if ((int32_t)(bleedUntil - now) > 0) {
            float k = expf(-dt / I_BLEED_TAU_S);
            errX_int *= k;
            errY_int *= k;
        }
    }
    errX_int = constrain(errX_int, -intLimit, intLimit);
    errY_int = constrain(errY_int, -intLimit, intLimit);

    // X Axis PID (Roll / Left-Right Tilt)
    float rawDerivX = (filteredX - lastFilteredX) / dt;
    smoothedDerivX = (0.2f * rawDerivX) + (0.8f * smoothedDerivX);
    float rawTargetDerivX = (filteredTX - lastFilteredTX) / dt;
    smoothedTargetDerivX = (0.2f * rawTargetDerivX) + (0.8f * smoothedTargetDerivX);
    float roll_deg = (pidValues.P * errorX) + (pidValues.I * errX_int)
                   + (pidValues.D * (smoothedDerivX - smoothedTargetDerivX));

    lastFilteredX = filteredX;
    lastFilteredTX = filteredTX;
    lastErrX = errorX;

    // Y Axis PID (Pitch / Front-Back Tilt)
    float rawDerivY = (filteredY - lastFilteredY) / dt;
    smoothedDerivY = (0.2f * rawDerivY) + (0.8f * smoothedDerivY);
    float rawTargetDerivY = (filteredTY - lastFilteredTY) / dt;
    smoothedTargetDerivY = (0.2f * rawTargetDerivY) + (0.8f * smoothedTargetDerivY);
    float pitch_deg = (pidValues.P * errorY) + (pidValues.I * errY_int)
                    + (pidValues.D * (smoothedDerivY - smoothedTargetDerivY));

    lastFilteredY = filteredY;
    lastFilteredTY = filteredTY;
    lastErrY = errorY;

    if (model) { roll_deg = uModel[0]; pitch_deg = uModel[1]; }
    // the model's command goes to full lean on both axes at once after a push, more
    // than the steppers hold (lost steps in the twin): the tilt vector's length is
    // limited (CTL_U_NORM), and optionally its rate (CTL_U_RATE), from what was last
    // applied in any mode, so a switch is still smooth
    if (model && ctlUNorm() > 0) {
        float n = sqrtf(sq(roll_deg) + sq(pitch_deg));
        if (n > ctlUNorm()) { roll_deg *= ctlUNorm() / n; pitch_deg *= ctlUNorm() / n; }
    }
    static float lastU[2] = {0, 0};
    if (model && ctlURate() > 0) {
        float du = ctlURate() * dt;
        roll_deg  = constrain(roll_deg,  lastU[0] - du, lastU[0] + du);
        pitch_deg = constrain(pitch_deg, lastU[1] - du, lastU[1] + du);
    }
    lastU[0] = constrain(roll_deg, -12.0f, 15.0f);
    lastU[1] = constrain(pitch_deg, -12.0f, 15.0f);

    // Constrain the maximum tilt to 15 degrees to prevent mechanical crashes
    pitch_deg = constrain(pitch_deg, -12.0f, 15.0f) * 1.0f;
    roll_deg = constrain(roll_deg, -12.0f, 15.0f) * -1.0f;

    // eased to level (and back) while the ball is false or the e-stop is on
    static float drive = 1.0f;
    drive = constrain(drive + (level ? -dt : dt) / LEVEL_EASE_S, 0.0f, 1.0f);
    pitch_deg *= drive;
    roll_deg  *= drive;
    // the estimator's plate follows what is applied (roll's sign flipped above)
    ctlPredict(ctlAxis[0], -roll_deg);
    ctlPredict(ctlAxis[1], pitch_deg);

    // --- LINEAR DEGREE MIXING ---
    // Tilt only, relative to the current plate height; main.cpp adds the
    // height and keeps every arm inside its safe range.
    motorAngles[0] = - pitch_deg + roll_deg; // M0: Right-Back
    motorAngles[1] = + pitch_deg + roll_deg; // M1: Right-Front
    motorAngles[2] = + pitch_deg - roll_deg; // M2: Left-Front
    motorAngles[3] = - pitch_deg - roll_deg; // M3: Left-Back
}