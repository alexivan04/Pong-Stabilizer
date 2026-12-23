#ifndef MODEL_CONTROL_H
#define MODEL_CONTROL_H

#include <Arduino.h>

// The model-based controllers next to the PID (inverseKinematics.cpp), per axis:
//   LQR  state feedback on the ball's estimated position and speed, the plate's
//        tilt and last command, plus feed-forward of the target's acceleration
//   MPC  the same model, optimised over the next MPC_N * MPC_DT s with the
//        target's coming path (the patterns are known ahead) and the tilt limit
// Both use a Kalman estimator of [position, speed, constant acceleration]: the
// last one is the plate's level error (what the PID's integral works off). The
// gains come from digital_twin/experiments/control/design.py (controlGains.h).
// All in the PID's units: mm, s, degrees of tilt command, x'' = -b * tilt.

enum ControlMode : uint8_t { CTRL_PID = 0, CTRL_LQR = 1, CTRL_MPC = 2 };
extern volatile uint8_t controlMode;

const int CTL_PREVIEW_MAX = 40;
// the target's coming positions, MPC_DT apart from now (filled by main.cpp each
// tick); not valid: the target stays where it is
extern float ctlPreview[2][CTL_PREVIEW_MAX];
extern bool  ctlPreviewOk;
int   ctlPreviewN();          // MPC_N
float ctlPreviewDt();         // MPC_DT
float ctlURate();             // deg/s limit on the LQR / MPC command's rate (0: none)
float ctlUNorm();             // deg limit on the length of the LQR / MPC (roll, pitch) (0: none)

struct AxisModel {
    float x = 0, v = 0, d = 0;  // estimate now: mm, mm/s, mm/s^2
    float p = 0, q = 0;         // the plate's modelled tilt and the last command (deg)
    float hist[16] = {0};       // the estimated position of the last ticks (for late frames)
    int   head = 0;
    bool  valid = false;
};
extern AxisModel ctlAxis[2];

void  ctlReset(AxisModel &m, float x);
void  ctlPredict(AxisModel &m, float uApplied);       // one tick
void  ctlMeasure(AxisModel &m, float z);              // a frame, CTL_MEAS_DELAY old
float ctlLQR(const AxisModel &m, float r, float rd, float rdd);
float ctlMPC(const AxisModel &m, int axis, float r0);

#endif
