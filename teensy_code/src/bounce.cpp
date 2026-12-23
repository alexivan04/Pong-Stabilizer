// Bouncing the ball at the plate's centre (closed loop): the BOUNCE pattern
// (PATTERN_BOUNCE, key 6 in the GUI) of the normal firmware, which calls
// runBounceSession() while that pattern is selected; -DBOUNCE_MODE builds a
// firmware that only bounces (runBounce()). The controller:
//
//   RISE     from where the arms are (the balancing loop's height, or the low
//            stop) to H0_DEG
//   CENTRE   at H0_DEG the normal PID brings the ball to the centre; once it has
//            been still there for CENTRE_OK_S its tilt eases out and the ball's
//            resting height becomes the reference
//   CALIB    once: the plate lifts the resting ball and the camera's height
//            change is scaled to that
//   BOUNCE   launch (peak LAUNCH_V), then the plate vibrates (the rhythm, see
//            VIB_HZ) and a steady tilt steers the ball to the centre
//            (-DBNC_STROKES: the earlier camera-timed strokes instead)
//   LOWER    when the ball rests, is lost or strays: back down to H0_DEG, then
//            CENTRE again (no ball for PARK_AFTER_S: down onto the stops)
//
// The Pi sends the usual ball packet with, in its trailing floats, the frame's
// age at sending (s), the height's standard deviation (mm) and the ball's
// height from this frame alone (mm from the camera, radius bias removed);
// see pi_code/ball_tracking/4_gui_track_w_mode.py and bounce_run.py. It gets
// a BOUNCE_STATUS packet back every STATUS_EVERY_S.

#include <Arduino.h>
#include "stepperWrapper.h"
#include "uartComm.h"
#include "inverseKinematics.h"
#include "plateCurve.h"
#include "patterns.h"

extern uint8_t pendingPattern;
extern bool    pendingPatternFlag;

extern stepperWrapper stepper_1, stepper_2, stepper_3, stepper_4;

#ifndef BNC_LATENCY_S
#define BNC_LATENCY_S 0.0026f        // UART time of one ball packet, added to the frame's age
#endif
#ifndef BNC_H_TARGET
#define BNC_H_TARGET 40.0f
#endif
#ifndef BNC_E_EST
#define BNC_E_EST 0.75f
#endif

// Height control. Default: a fixed rhythm (-DBNC_STROKES: the earlier
// camera-timed strokes). The plate oscillates A sin(2 pi f t) after the launch,
// and the ball locks onto it like a ball on a vibrating table: it lands while
// the plate is still rising but slowing, a hop too high lands later and gets
// less, one too low gets more. The flight lasts one period, so f sets the
// height (apex g / (8 f^2): 5.5 Hz ~40 mm); A must give the speed the ball
// loses, (1 - e) / (1 + e) of it, and keep A (2 pi f)^2 under
// 2 g (1 + e^2) / (1 + e)^2 (~1 g) for the rhythm to be stable.
#ifndef BNC_VIB_HZ
#define BNC_VIB_HZ 5.5f
#endif
#ifndef BNC_VIB_MM
#define BNC_VIB_MM 7.0f
#endif
const float VIB_HZ = BNC_VIB_HZ;
const float VIB_MM = BNC_VIB_MM;
const float VIB_RAMP_S = 0.3f;
// The bounce height is set from the Pi (bounceHeight) through the frequency:
// h ~ 1 / f^2, with VIB_HZ giving H_BASE_MM. The amplitude goes with h, which
// keeps the peak acceleration, and so the rhythm's stability, the same. Every
// launch is at H_BASE_MM; the rhythm then glides to the requested height slowly
// enough for the ball to stay locked to it.
#ifndef BNC_H_MIN
#define BNC_H_MIN 15.0f
#endif
#ifndef BNC_H_MAX
#define BNC_H_MAX 140.0f
#endif
#ifndef BNC_H_RATE
#define BNC_H_RATE 10.0f
#endif
const float H_BASE_MM   = 40.0f;
const float H_RATE_MM_S = BNC_H_RATE;
const float H_GLIDE_AFTER_S = 2.5f;   // from the launch: the plate has come down to RHYTHM_BASE_MM
static float hzFor(float h) { return VIB_HZ * sqrtf(H_BASE_MM / h); }
// Steering in the rhythm: a steady tilt from the ball's position averaged over
// one period (which also cancels the camera's tilt, periodic with the hops),
// like a PID. A spinning ping-pong ball takes only a fraction of the push a
// tilt would give it without friction, hence the large tilt range.
#ifndef BNC_VS_SCALE
#define BNC_VS_SCALE 0.5f
#endif
const float VS_KP = 0.0027f * BNC_VS_SCALE;     // rad per mm
const float VS_KD = 0.0017f * BNC_VS_SCALE;     // rad per mm/s
const float VS_KI = 0.0015f * BNC_VS_SCALE;     // rad per mm s
const float VS_MAX = 6.0f * PI / 180.0f;
const float VS_EVERY_S = 0.05f;
// after the launch the plate comes down from the launch's top to this (mm
// above H0) while the ball bounces: the arms then work around ~22 deg, with
// room for the rhythm and the tilts (at the top they ran into their 40 deg limit)
const float RHYTHM_BASE_MM = 20.0f;
const float RHYTHM_DOWN_S  = 1.5f;
const float H0_DEG       = 12.0f;
const float RISE_S       = 2.0f;
const float LAUNCH_V     = 1000.0f;   // mm/s: the launch test that threw the ball ~50 mm
const float LAUNCH_UP_G  = 3.5f;
const float LAUNCH_DN_G  = 7.0f;
const float H_TARGET_MM  = BNC_H_TARGET;   // apex above the plate
const float E_EST        = BNC_E_EST;      // restitution (launch test: ~0.75)
const float SIG_E        = 0.05f;
const float Q_V          = 20000.0f;
const float CARRY_SV     = 150.0f;
const float TB_S         = 0.14f;     // stroke length (up and back down)
const float VP_MAX       = 400.0f;    // stroke peak speed limit, mm/s
const float APEX_GAIN    = 0.4f;
// height scale: before the first launch the plate lifts the resting ball by
// CAL_MM and back, and the camera's height change is scaled to that
static float CAL_MM      = 0.0f;      // set to the launch's top in runBounce(): the ball bounces there
const float CAL_RAMP_S   = 2.5f;
const float CAL_HOLD_S   = 1.0f;
const float CENTRE_MIN_S = 3.0f;      // at least this long in CENTRE
const float CENTRE_OK_S  = 1.0f;      // ball within CENTRE_TOL_MM and slow for this long
const float CENTRE_TOL_MM = 4.0f;
const float REST_S       = 0.6f;      // resting this long: lower and relaunch
const float LOST_S       = 0.3f;
const float STRAY_MM     = 85.0f;
const float PARK_AFTER_S = 5.0f;
const float LOWER_MM_S   = 40.0f;
const float G_MM         = 9810.0f;
const float DT           = 0.001f;
const float STATUS_EVERY_S = 0.05f;
// a session restarts (from CENTRE, between launches) after this long, so its
// float clock keeps millisecond resolution
const float SESSION_MAX_S = 1800.0f;

// leg (arm tip) positions in the Pi's ball coordinates, mm (from the twin;
// the same signs as computeMotorAngles' mixing: M0/M1 at +X, M0/M3 at +Y)
static const float LX[4] = {90.3f, 90.3f, -90.3f, -90.3f};
static const float LY[4] = {90.3f, -90.3f, -90.3f, 90.3f};

static float cosRamp(float a, float b, float f) {
    f = constrain(f, 0.0f, 1.0f);
    return a + (b - a) * (1.0f - cosf(PI * f)) / 2.0f;
}

// ---------------------------------------------------------------- plate ----
// Commanded plate height (mm above H0_DEG's height) and tilt, as functions of
// time, so the filter can use the plate's motion at any time.
static float zH0;
static float T1, T2, launchZ1, launchV1, launchTop;
static float bellZ(float a, float T, float t) {
    return a * (t * t / 4.0f + T * T / (8.0f * PI * PI) * (cosf(2.0f * PI * t / T) - 1.0f));
}
static float launchZ(float t) {
    if (t <= 0) return 0;
    if (t <= T1) return bellZ(LAUNCH_UP_G * G_MM, T1, t);
    float tau = min(t - T1, T2);
    return launchZ1 + launchV1 * tau - bellZ(LAUNCH_DN_G * G_MM, T2, tau);
}

enum BaseMode { B_HOLD, B_LAUNCH, B_RAMP };
static BaseMode baseMode = B_HOLD;
static float baseHold = 0, tLaunch = 0, rampFrom = 0, rampTo = 0, rampT0 = 0, rampDur = 1;

struct Stroke { float ts, Tb, s; };
struct TiltP  { float tc, Tt, ax, ay; };
const int NS = 4;
static Stroke strokes[NS]; static int nStrokes = 0;
static TiltP  tilts[NS];   static int nTilts = 0;

static float plateBase(float t) {
    switch (baseMode) {
        case B_LAUNCH:
#ifndef BNC_STROKES
            if (t > tLaunch + T1 + T2 + 0.05f)
                return cosRamp(launchTop, RHYTHM_BASE_MM, (t - tLaunch - T1 - T2 - 0.05f) / RHYTHM_DOWN_S);
#endif
            return launchZ(t - tLaunch);
        case B_RAMP:   return cosRamp(rampFrom, rampTo, (t - rampT0) / rampDur);
        default:       return baseHold;
    }
}
static float vibT0 = 1e9f, vibStopT = 1e9f;
// the frequency goes from glF0 to glF1 over glDur from glT0, where the phase was
// glC0 cycles: the phase stays continuous through every change
static float glT0 = 0, glDur = 1, glF0 = VIB_HZ, glF1 = VIB_HZ, glC0 = 0, glTarget = H_BASE_MM;
static float vibHz(float t) { return glF0 + (glF1 - glF0) * constrain((t - glT0) / glDur, 0.0f, 1.0f); }
static float vibCycles(float t) {
    float tau = t - glT0;
    if (tau <= 0) return glC0 + glF0 * tau;
    if (tau < glDur) return glC0 + glF0 * tau + (glF1 - glF0) * tau * tau / (2.0f * glDur);
    return glC0 + (glF0 + glF1) / 2.0f * glDur + glF1 * (tau - glDur);
}
// cycles since the launch (vibCycles restarts near 0 at every change of height)
static int glWhole = 0;
static float vibCyclesTotal(float t) { return glWhole + vibCycles(t); }
static float vibHeight(float t) { return H_BASE_MM * sq(VIB_HZ / vibHz(t)); }
static void glideTo(float t, float h) {
    float f = vibHz(t), c = vibCycles(t);
    glDur = max(0.3f, fabsf(h - vibHeight(t)) / H_RATE_MM_S);
    glF0 = f; glF1 = hzFor(h); glWhole += (int)floorf(c); glC0 = c - floorf(c); glT0 = t; glTarget = h;
}
static float vibZ(float t) {
    if (t <= vibT0) return 0;
    float k = cosRamp(0, 1, (t - vibT0) / VIB_RAMP_S);
    if (t > vibStopT) k *= cosRamp(1, 0, (t - vibStopT) / VIB_RAMP_S);
    float f = vibHz(t);
    return k * VIB_MM * sq(VIB_HZ / f) * sinf(2.0f * PI * vibCycles(t));
}
static float plateZ_(float t) {
    float z = plateBase(t) + vibZ(t);
    for (int i = 0; i < nStrokes; i++) {
        float tau = t - strokes[i].ts;
        if (tau >= 0 && tau <= strokes[i].Tb)
            z += strokes[i].s / 2.0f * (1.0f - cosf(2.0f * PI * tau / strokes[i].Tb));
    }
    return z;
}
static float plateV(float t) {
    const float h = 0.0005f;
    return (plateZ_(t + h) - plateZ_(t - h)) / (2 * h);
}
// The steering: a steady plate tilt, changed right after each impact (the
// ball is in the air) and held through the next landing, so the landing's
// timing doesn't matter and the gearbox play is taken up once a hop.
const float STEER_RAMP_S = 0.06f;
static float steerRampS = STEER_RAMP_S;
static float steerFromX = 0, steerFromY = 0, steerToX = 0, steerToY = 0, steerT0 = -10;
static void steerTo(float t, float x, float y, float rampS = STEER_RAMP_S);
static void plateTilt(float t, float &tx, float &ty) {
    float k = constrain((t - steerT0) / steerRampS, 0.0f, 1.0f);
    k = (1.0f - cosf(PI * k)) / 2.0f;
    tx = steerFromX + (steerToX - steerFromX) * k;
    ty = steerFromY + (steerToY - steerFromY) * k;
    for (int i = 0; i < nTilts; i++) {
        float d = t - tilts[i].tc;
        if (fabsf(d) < tilts[i].Tt / 2) {
            float k = (1.0f + cosf(2.0f * PI * d / tilts[i].Tt)) / 2.0f;
            tx += tilts[i].ax * k;
            ty += tilts[i].ay * k;
        }
    }
}
static void prunePlan(float now) {
    int j = 0;
    for (int i = 0; i < nStrokes; i++) if (strokes[i].ts + strokes[i].Tb > now - 0.5f) strokes[j++] = strokes[i];
    nStrokes = j;
    j = 0;
    for (int i = 0; i < nTilts; i++) if (tilts[i].tc + tilts[i].Tt / 2 > now - 0.5f) tilts[j++] = tilts[i];
    nTilts = j;
}
static void steerTo(float t, float x, float y, float rampS) {
    float cx, cy;
    float k = constrain((t - steerT0) / steerRampS, 0.0f, 1.0f);
    k = (1.0f - cosf(PI * k)) / 2.0f;
    cx = steerFromX + (steerToX - steerFromX) * k;
    cy = steerFromY + (steerToY - steerFromY) * k;
    steerFromX = cx; steerFromY = cy; steerToX = x; steerToY = y; steerT0 = t; steerRampS = rampS;
}
// keep what has started, replace what is still to come (a tilt only if one is given)
static void setNext(float now, Stroke s, TiltP tp) {
    int j = 0;
    for (int i = 0; i < nStrokes; i++) if (strokes[i].ts <= now) strokes[j++] = strokes[i];
    nStrokes = j;
    if (nStrokes < NS) strokes[nStrokes++] = s;
    if (tp.Tt <= 0) return;
    j = 0;
    for (int i = 0; i < nTilts; i++) if (tilts[i].tc - tilts[i].Tt / 2 <= now) tilts[j++] = tilts[i];
    nTilts = j;
    if (nTilts < NS) tilts[nTilts++] = tp;
}

// --------------------------------------------------------------- filter ----
// Kalman filter on the ball's height above the resting level at H0 (mm) and
// vertical speed (mm/s), with impacts against the commanded plate motion.
// Measurements arrive late: the filter keeps its history, updates where the
// frame was taken, and runs forward again.
const int NH = 256;
struct FState { float t, h, v, p00, p01, p11; };
static FState hist[NH];
static int hHead = -1, hCount = 0;
static FState f;                    // current
static bool fOn = false;
const int NI = 8;
static float impacts[NI]; static int nImp = 0;

static void pushHist() {
    hHead = (hHead + 1) % NH;
    hist[hHead] = f;
    if (hCount < NH) hCount++;
}
static void addImpact(float t) {
    if (nImp == NI) { for (int i = 1; i < NI; i++) impacts[i - 1] = impacts[i]; nImp--; }
    impacts[nImp++] = t;
}
static void fStep() {
    float dt = DT;
    f.h += f.v * dt - 0.5f * G_MM * dt * dt;
    f.v -= G_MM * dt;
    f.p00 += 2 * dt * f.p01 + dt * dt * f.p11;
    f.p01 += dt * f.p11;
    f.p11 += Q_V * dt;
    f.t += dt;
    float zp = plateZ_(f.t);
    if (f.h <= zp) {
        float vp = plateV(f.t);
        if (f.v < vp - 30.0f) {                 // an impact
            float vrel = vp - f.v;
            f.h = zp;
            f.v = vp + E_EST * vrel;
            f.p01 *= -E_EST;
            f.p11 = E_EST * E_EST * f.p11 + sq(SIG_E * vrel);
            addImpact(f.t);
        } else {                                 // resting on it / carried
            f.h = zp;
            f.v = max(f.v, vp);
            f.p00 = 1.0f; f.p01 = 0; f.p11 = CARRY_SV * CARRY_SV;
        }
    }
}
static void fStart(float t) {
    f = {t, plateZ_(t), 0.0f, 1.0f, 0.0f, 25.0f};
    hHead = -1; hCount = 0; nImp = 0;
    pushHist();
    fOn = true;
}
static void fAdvance(float now) {
    while (f.t + DT <= now) { fStep(); pushHist(); }
}
static void fUpdate(float tMeas, float hMeas, float sigma) {
    int k = hHead, n = 0;
    while (n < hCount && hist[k].t > tMeas) { k = (k - 1 + NH) % NH; n++; }
    if (n >= hCount) return;
    float now = f.t;
    FState s = hist[k];
    float S = s.p00 + sigma * sigma;
    float innov = hMeas - s.h;
    if (fabsf(innov) > 4.0f * sqrtf(S)) return;     // outlier
    float k0 = s.p00 / S, k1 = s.p01 / S;
    s.h += k0 * innov;
    s.v += k1 * innov;
    float p00 = s.p00 - k0 * s.p00, p01 = s.p01 - k0 * s.p01, p11 = s.p11 - k1 * s.p01;
    s.p00 = p00; s.p01 = p01; s.p11 = p11;
    hist[k] = s;
    hHead = k; hCount -= n;
    f = s;
    while (nImp > 0 && impacts[nImp - 1] > f.t) nImp--;
    fAdvance(now);
}
// next impact with the plate at its base + extraS/2: true and (tImpact, vBall)
static bool predictImpact(float extraS, float &tI, float &vB) {
    float h = f.h, v = f.v, t0 = f.t;
    float zc = plateBase(t0) + extraS / 2;
    float tau = 0;
    for (int it = 0; it < 3; it++) {
        float A = -0.5f * G_MM, B = v, C = h - zc;
        float disc = B * B - 4 * A * C;
        if (disc < 0) return false;
        tau = (-B - sqrtf(disc)) / (2 * A);
        if (tau <= 0) return false;
        zc = plateBase(t0 + tau) + extraS / 2;
    }
    tI = t0 + tau;
    vB = v - G_MM * tau;
    return true;
}

// ------------------------------------------------------------- planning ----
const int NXY = 30;
static float xyT[NXY], xyX[NXY], xyY[NXY], xyH[NXY]; static int nXY = 0;
static float hCmd = H_TARGET_MM, flightMax = 0;
// the launch throws the ball sideways (~90 mm/s on the rig, always the same
// way): the ball leaves along the plate's normal, so the next launch is tilted
// against what this one's first flight showed
static float launchVx = 0, launchVy = 0; static bool haveLaunchV = false;
static float launchTiltX = 0, launchTiltY = 0;
const float LAUNCH_TILT_GAIN = 0.7f;
const float MAX_LAUNCH_TILT  = 8.0f * PI / 180.0f;
static bool planned = false;
static float plannedTI = 0, plannedStart = 0, plannedVrel = 1200;
// the camera's tilt against the plate (sideways mm per mm of height), learned over the flights
static float camCx = 0, camCy = 0;
const float CAM_C_GAIN = 0.2f, CAM_C_MAX = 0.3f;
const float STEER_GAIN = 0.7f;            // of the computed correction, against errors in the impact model
static float lastMarkTI = 0;
static float lastSteerT = 0, lastAirT = 0, lastReport = 0, apexWin = 0;
const int NMEAN = 8;
static float meanT[NMEAN], meanX[NMEAN], meanY[NMEAN]; static int nMean = 0;
static float intX = 0, intY = 0;          // integral of the position: the steady push
const float RETURN_S   = 0.6f;            // send the ball back to the centre over this long
const float INT_S      = 1.5f;            // integral time
const float MAX_INT_MM = 60.0f;
const float MAX_STEER_RAD = 4.0f * PI / 180.0f;
static int nPlanned = 0;

static void addXY(float t, float x, float y, float h = 0) {
    if (nXY == NXY) { for (int i = 1; i < NXY; i++) { xyT[i-1] = xyT[i]; xyX[i-1] = xyX[i]; xyY[i-1] = xyY[i]; xyH[i-1] = xyH[i]; } nXY--; }
    xyT[nXY] = t; xyX[nXY] = x; xyY[nXY] = y; xyH[nXY] = h; nXY++;
}
// least squares v = a + b (t - tRef) + c h over the points after tFrom (a camera
// tilted against the plate sees the ball's height as sideways motion: c)
static bool fitFlight(const float *vals, float tFrom, float tRef, float &a, float &b, float &c) {
    float S[3][3] = {{0}}, r[3] = {0};
    int n = 0;
    for (int i = 0; i < nXY; i++) {
        if (xyT[i] <= tFrom) continue;
        float u[3] = {1.0f, xyT[i] - tRef, xyH[i]};
        for (int j = 0; j < 3; j++) { r[j] += u[j] * vals[i]; for (int k = 0; k < 3; k++) S[j][k] += u[j] * u[k]; }
        n++;
    }
    if (n < 6) return false;
    // 3x3 solve (Cramer)
    auto det3 = [](float m[3][3]) {
        return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
             + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    };
    float D = det3(S);
    if (fabsf(D) < 1e-6f) return false;
    float out[3];
    for (int col = 0; col < 3; col++) {
        float M[3][3];
        for (int j = 0; j < 3; j++) for (int k = 0; k < 3; k++) M[j][k] = (k == col) ? r[j] : S[j][k];
        out[col] = det3(M) / D;
    }
    a = out[0]; b = out[1]; c = out[2];
    return true;
}
// least squares a + b (t - tRef) through the points after tFrom
static bool fitLine(const float *vals, float tFrom, float tRef, float &a, float &b) {
    float n = 0, st = 0, sv = 0, stt = 0, stv = 0;
    for (int i = 0; i < nXY; i++) {
        if (xyT[i] <= tFrom) continue;
        float t = xyT[i] - tRef;
        n++; st += t; sv += vals[i]; stt += t * t; stv += t * vals[i];
    }
    if (n < 3) return false;
    float den = n * stt - st * st;
    if (fabsf(den) < 1e-9f) return false;
    b = (n * stv - st * sv) / den;
    a = (sv - b * st) / n;
    return true;
}

static void plan(float now) {
    if (f.h - plateZ_(f.t) < 0.5f && f.v - plateV(f.t) < 50.0f) return;   // resting or carried
    if (planned && plannedStart <= now) return;                          // the stroke has started
    float sGuess = 1.0f, Tb = TB_S, tI = 0, vB = 0, vp = 0, vOut = 0;
    for (int it = 0; it < 4; it++) {
        if (!predictImpact(sGuess, tI, vB)) return;
        Tb = min(TB_S, max(0.06f, 4.0f * (tI - now - 0.005f)));
        vOut = sqrtf(2.0f * G_MM * hCmd);
        vp = (vOut + E_EST * vB) / (1.0f + E_EST);
        vp = constrain(vp, 0.0f, VP_MAX);
        float sNew = vp * Tb / PI;
        bool done = fabsf(sNew - sGuess) < 0.05f;
        sGuess = sNew;
        if (done) break;
    }
    float tStart = tI - Tb / 4;
    if (min(tStart, tI - 0.03f) < now + 0.004f) return;   // too late to change
    // fit only the current flight: after the last impact, or after the launch's push
    float lastImp = nImp ? impacts[nImp - 1] : tLaunch + T1 + T2 - 0.01f;
    float cx0, cx1, cy0, cy1;
    if (nPlanned == 0 && fitLine(xyX, lastImp + 0.01f, tI, cx0, cx1) && fitLine(xyY, lastImp + 0.01f, tI, cy0, cy1)) {
        launchVx = cx1; launchVy = cy1; haveLaunchV = true;   // the launch's own flight: its sideways speed
    }
    plannedVrel = vp - vB;
    setNext(now, {tStart, Tb, sGuess}, {tI, 0, 0, 0});
    planned = true;
    plannedTI = tI;
    plannedStart = min(tStart, tI - 0.03f);
}

// ----------------------------------------------------------------- arms ----
static float pidShare[4];   // the centring PID's tilt share of each arm, eased
// the PID's share when it stopped (the launch): held through the bounce, since
// "level" by the arm angles isn't level, and the PID's integral was holding
// the ball against that (dropping it rolled the ball off just before the kick)
static float pidHold[4];

static void armsAt(float t, float out[4]) {
    float z = zH0 + plateZ_(t);
    float h = plateDeg(z);
    float k = plateMmPerDeg(h);
    float tx, ty;
    plateTilt(t, tx, ty);
    float m[4];
    for (int i = 0; i < 4; i++)
        m[i] = -(tanf(tx) * LX[i] + tanf(ty) * LY[i]) / k + pidShare[i];
    flatPlateArms(h, m, out);
}
static void track(stepperWrapper &s, int sign, float deg, float degPerS) {
    deg = constrain(deg, 0.0f, ARM_MAX_DEG);
    s.setTrack(sign * (long long)lroundf(DEG_TO_MOTOR_STEPS(deg)), sign * DEG_TO_MOTOR_STEPS(degPerS));
}

// ----------------------------------------------------------------- main ----
enum State { S_RISE, S_CENTRE, S_BOUNCE, S_LOWER, S_PARK, S_CALIB };
static const char *STATE_NAME[] = {"RISE", "CENTRE", "BOUNCE", "LOWER", "PARK", "CALIB"};

static int launches = 0, hops = 0, bestHops = 0;
static uint8_t stopReason = 0;          // 0 -, 1 resting, 2 lost, 3 strayed, 4 pattern change
static float apexLast = 0;      // the bounce height as the camera sees it, mm, from the fit below

// ---- the hop counter ----
// A locked ball lands once per plate cycle. One frame's height is too noisy to
// see a landing, so each cycle is judged from the HC_SPAN cycles of frames around
// it: how strongly the height swings at the plate's frequency (hopping every
// cycle) and at half of it (a hop over two cycles, 4x as high). A resting ball
// has neither.
const float HC_SPAN = 4.0f;
const float HC_SWING = 0.60f;           // swing / bounce height as set (15-140 mm on the twin)
const int   HC_N = 160;                 // frames kept: HC_SPAN cycles at 60 fps down to 2.9 Hz, and spare
static float hcC[HC_N], hcH[HC_N]; static int hcHead = 0, hcCount = 0;
static int  hcNext = 0;                 // the next cycle to judge
static bool hcHalf = false;             // one cycle of a two-cycle hop has passed
static void hopsReset() {
    hops = 0; apexLast = 0; hcHead = hcCount = hcNext = 0; hcHalf = false;
}
// swing (amplitude) of the height at freq (per plate cycle) over cycles [c0, c1]
static float swingAt(float freq, float c0, float c1, int &n) {
    // least squares of h = a + b cos + c sin: the frames don't fill whole cycles evenly
    float S[3][3] = {{0}}, r[3] = {0};
    n = 0;
    for (int i = 0; i < hcCount; i++) {
        if (hcC[i] < c0 || hcC[i] > c1) continue;
        float w = 2.0f * PI * freq * (hcC[i] - c0);
        float u[3] = {1.0f, cosf(w), sinf(w)};
        for (int j = 0; j < 3; j++) { r[j] += u[j] * hcH[i]; for (int k = 0; k < 3; k++) S[j][k] += u[j] * u[k]; }
        n++;
    }
    if (n < 6) return 0;
    for (int c = 0; c < 3; c++) {       // Gauss-Jordan (S is positive definite)
        if (S[c][c] < 1e-3f) return 0;
        for (int j = 0; j < 3; j++) if (j != c) {
            float m = S[j][c] / S[c][c];
            for (int k = c; k < 3; k++) S[j][k] -= m * S[c][k];
            r[j] -= m * r[c];
        }
    }
    float b = r[1] / S[1][1], c = r[2] / S[2][2];
    return sqrtf(b * b + c * c);
}
static void countHops(float tMeas, float hAbove) {
    float c = vibCyclesTotal(tMeas);
    if (c < 0) return;
    hcC[hcHead] = c; hcH[hcHead] = hAbove;
    hcHead = (hcHead + 1) % HC_N;
    if (hcCount < HC_N) hcCount++;
    while (c >= hcNext + 0.5f + HC_SPAN / 2) {
        float mid = hcNext + 0.5f;
        int n;
        float a1 = swingAt(1.0f, mid - HC_SPAN / 2, mid + HC_SPAN / 2, n);
        float a2 = swingAt(0.5f, mid - HC_SPAN / 2, mid + HC_SPAN / 2, n);
        hcNext++;
        float expect = HC_SWING * vibHeight(tMeas);
        if (max(a1, a2) < 0.35f * expect) { hcHalf = false; continue; }   // not hopping
        if (a2 > a1) {                                                   // every other cycle
            hcHalf = !hcHalf;
            if (hcHalf) continue;
        } else {
            hcHalf = false;
            apexLast += (apexLast == 0 ? 1.0f : 0.2f) * (a1 / HC_SWING - apexLast);
        }
        hops++; bestHops = max(bestHops, hops);
    }
}
static float zcRef = 0, zScale = 1.0f; static bool calibrated = false;

static void sendStatus(uint8_t state, float t) {
    struct __attribute__((packed)) {
        uint8_t state, stopReason; uint16_t launches, hops, bestHops;
        float bounceS, apex, tiltX, tiltY, zcRef, zScale, plateMm, hWant, hNow;
    } p;
    float tx, ty;
    plateTilt(t, tx, ty);
    p.state = state; p.stopReason = stopReason;
    p.launches = launches; p.hops = hops; p.bestHops = bestHops;
    p.bounceS = state == 2 ? t - tLaunch : 0.0f;
    p.apex = apexLast; p.tiltX = tx * 180 / PI; p.tiltY = ty * 180 / PI;
    p.zcRef = zcRef; p.zScale = calibrated ? zScale : 0.0f;
    p.plateMm = plateBase(t);
    p.hWant = constrain((float)bounceHeight, BNC_H_MIN, BNC_H_MAX);
    p.hNow = state == 2 ? vibHeight(t) : 0.0f;
    sendBounceStatus((const uint8_t *)&p, sizeof(p));
}

static void bounceInit() {
    static bool done = false;
    if (done) return;
    done = true;
    static uint8_t txMore[128];
    Serial1.addMemoryForWrite(txMore, sizeof(txMore));   // a status packet never blocks the loop
    zH0 = plateZ(H0_DEG);
    T1 = 2.0f * LAUNCH_V / (LAUNCH_UP_G * G_MM);
    T2 = 2.0f * LAUNCH_V / (LAUNCH_DN_G * G_MM);
    launchZ1 = bellZ(LAUNCH_UP_G * G_MM, T1, T1);
    launchV1 = LAUNCH_UP_G * G_MM * T1 / 2.0f;
    launchTop = launchZ(T1 + T2);
    CAL_MM = launchTop;
#ifndef BNC_STROKES
    Serial.printf("BNC: rhythm %.1f Hz, %.1f mm\n", VIB_HZ, VIB_MM);
#endif
    Serial.printf("BNC: bounce at %.0f deg, launch %.0f mm/s (%.1f mm up), apex target %.0f mm, e %.2f\n",
                  H0_DEG, LAUNCH_V, launchTop, H_TARGET_MM, E_EST);
}

// One bounce session: from the arms at fromDeg with the tilt share[4] (deg an
// arm, as flatPlateArms), until another pattern is chosen (allowExit) or
// SESSION_MAX_S. Leaves the plate at H0_DEG, the ball centred, and its tilt in
// share[4]; returns H0_DEG.
float runBounceSession(float fromDeg, float share[4], bool allowExit) {
    bounceInit();
    // a fresh plan and plate motion; what was learned (height scale, launch
    // tilt, steady push) carries over
    baseMode = B_HOLD; baseHold = 0; nStrokes = nTilts = 0;
    vibT0 = vibStopT = 1e9f;
    steerFromX = steerFromY = steerToX = steerToY = 0; steerT0 = -10;
    fOn = false; nXY = 0; nMean = 0; lastAirT = lastSteerT = lastReport = 0;
    for (int i = 0; i < 4; i++) pidShare[i] = pidHold[i] = share[i];
    bool riseWithPid = allowExit || fromDeg >= H0_DEG - 0.1f;   // the ball is on and centred (from the balancing loop or a restart)
    bool exitWanted = false;

    stepperWrapper *st[4] = {&stepper_1, &stepper_2, &stepper_3, &stepper_4};
    const int sign[4] = {-1, 1, -1, 1};   // up is negative steps on M0/M2 (as setArms)
    // RISE uses its own height: from the stop (0 deg) to H0
    State state = S_RISE;
    float tState = 0;
    uint32_t t0 = micros(), next = 0;
    uint32_t seenPackets = ballPackets;
    float lastFound = -100.0f, centreOkSince = -1.0f, restSince = -1.0f;
    float zcSum = 0; int zcN = 0;
    float calSum[2] = {0, 0}; int calN[2] = {0, 0};
    float pidRaw[4] = {0, 0, 0, 0};
    uint32_t lastPid = 0;
    bool pidOn = false;
    float lastStatus = -1;
    float pidFrom = -100;   // the PID's tilt eases in from here after a bounce
    // initArms() has lifted the arms to ARM_MIN_DEG: rise from there (rising
    // from 0 jumped them back down into the stops). PARK lowers smoothly to 0,
    // where START found them, so a reboot zeroes them at the same place.
    float riseFrom = fromDeg;

    auto enter = [&](State s, float t) {
        state = s; tState = t;
        Serial.printf("BNC: %s at %.2f s\n", STATE_NAME[s], t);
    };

    while (true) {
        checkSerial();
        uint32_t us = micros() - t0;
        if (us < next) continue;
        next += 1000;
        float t = us * 1e-6f;

        // ---- pattern change from the Pi ----
        if (pendingPatternFlag) {
            if (pendingPattern == PATTERN_BOUNCE || !allowExit) {
                pendingPatternFlag = false;
                sendPatternChange(PATTERN_BOUNCE);
            } else exitWanted = true;   // main.cpp switches once this returns
        }
        if (t - lastStatus >= STATUS_EVERY_S) { lastStatus = t; sendStatus(state, t); }

        // ---- a new frame ----
        bool fresh = ballPackets != seenPackets;
        seenPackets = ballPackets;
        bool found = ballData.is_found;
        if (fresh && found) lastFound = t;
        if (fresh && found && state == S_BOUNCE && fOn) {
            float tMeas = t - ballExtra[0] - BNC_LATENCY_S;
#ifndef BNC_STROKES
            float hAbove = (ballExtra[2] - zcRef) * zScale - plateZ_(tMeas);
            addXY(tMeas, ballData.x, ballData.y, hAbove);
            // in the air: well above the height's noise (one frame's height is
            // +-5 mm), which a ball bouncing at ~40 mm passes every hop
            if (hAbove > 15.0f || tMeas < tLaunch + 0.5f) lastAirT = t;
            apexWin = max(apexWin, hAbove);
            countHops(tMeas, hAbove);
        }
        if (false) {
            float tMeas = 0;
#endif
            fAdvance(t);
            fUpdate(tMeas, (ballExtra[2] - zcRef) * zScale, ballExtra[1] * zScale);
            addXY(tMeas, ballData.x, ballData.y, (ballExtra[2] - zcRef) * zScale - plateBase(tMeas));
            plan(t);
        }

        // ---- state machine ----
        float r = sqrtf(sq(ballData.x) + sq(ballData.y));
        switch (state) {
        case S_RISE:
            if (t - tState >= RISE_S) { riseWithPid = true; baseMode = B_HOLD; baseHold = 0; enter(S_CENTRE, t); centreOkSince = -1; zcN = 0; }
            break;
        case S_CENTRE: {
            bool ok = found && t - lastFound < 0.1f && r < CENTRE_TOL_MM;
            if (!ok) { centreOkSince = -1; zcN = 0; zcSum = 0; }
            else if (centreOkSince < 0) centreOkSince = t;
            if (ok && fresh && t - centreOkSince > CENTRE_OK_S - 0.5f) { zcSum += ballExtra[2]; zcN++; }
            if (exitWanted || t > SESSION_MAX_S) {
                if (t - tState > 0.6f) {    // the PID has eased back in after LOWER
                    for (int i = 0; i < 4; i++) share[i] = pidShare[i];
                    Serial.printf("BNC: session ends at %.1f s (%s)\n", t, exitWanted ? "pattern change" : "restart");
                    return H0_DEG;
                }
                break;
            }
            if (t - lastFound > PARK_AFTER_S && t - tState > PARK_AFTER_S) {
                for (int i = 0; i < 4; i++) pidHold[i] = 0;   // down onto the stops level
                enter(S_PARK, t);
                break;
            }
            if (!calibrated && t - tState >= CENTRE_MIN_S && centreOkSince >= 0 && t - centreOkSince >= CENTRE_OK_S) {
                calSum[0] = calSum[1] = 0; calN[0] = calN[1] = 0;
                baseMode = B_RAMP; rampFrom = 0; rampTo = CAL_MM; rampT0 = t; rampDur = CAL_RAMP_S;
                enter(S_CALIB, t);
                break;
            }
            // launch: centred long enough; the PID's tilt is held as it is (pidHold)
            if (t - tState >= CENTRE_MIN_S && centreOkSince >= 0 && t - centreOkSince >= CENTRE_OK_S && zcN > 5) {
                for (int i = 0; i < 4; i++) pidHold[i] = pidShare[i];
                zcRef = zcSum / zcN;
                baseMode = B_LAUNCH; tLaunch = t + 0.25f;   // after the launch tilt has eased in
                nStrokes = nTilts = 0; nXY = 0; planned = false; nPlanned = 0;
                haveLaunchV = false;
                lastMarkTI = tLaunch + T1 + T2;
#ifndef BNC_STROKES
                vibT0 = tLaunch + T1 + T2 + 0.02f; vibStopT = 1e9f;
                glT0 = vibT0; glC0 = 0; glWhole = 0; glDur = 1; glF0 = glF1 = VIB_HZ; glTarget = H_BASE_MM;
                nMean = 0; lastAirT = t; lastSteerT = 0; nXY = 0;
#endif
                // the launch tilt: a raised-cosine pulse peaking at the end of the
                // push, back to ~0 by the first landing
                tilts[nTilts++] = {tLaunch + T1, 0.5f, launchTiltX, launchTiltY};
#ifdef BNC_STROKES
                // the steady steering starts from what the integral has learned (the steady push)
                {
                    float kv = (1 + E_EST) * 1200.0f;
                    steerTo(t, constrain(atanf(-(intX / INT_S) / RETURN_S / kv), -MAX_STEER_RAD, MAX_STEER_RAD),
                               constrain(atanf(-(intY / INT_S) / RETURN_S / kv), -MAX_STEER_RAD, MAX_STEER_RAD), 0.3f);
                }
#else
                // the launch is level: a tilt carried over from the last launch (the
                // integral, wound up while a ball flew off) threw the ball off the
                // plate. The steering starts from 0 once the ball is bouncing.
                intX = intY = 0;
                steerTo(t, 0, 0, 0.3f);
#endif
                hCmd = H_TARGET_MM; flightMax = 0;
                fStart(t);
                launches++; hopsReset(); stopReason = 0;
                Serial.printf("BNC: launch %d at %.2f s (ball %.1f, %.1f mm, ref %.1f mm, steer %.2f, %.2f deg)\n",
                              launches, t, ballData.x, ballData.y, zcRef, steerToX * 180 / PI, steerToY * 180 / PI);
                enter(S_BOUNCE, t);
                restSince = -1;
            }
            break;
        }
        case S_BOUNCE: {
#ifndef BNC_STROKES
            // ---- the requested bounce height ----
            {
                float hWant = constrain((float)bounceHeight, BNC_H_MIN, BNC_H_MAX);
                if (t > tLaunch + H_GLIDE_AFTER_S && fabsf(hWant - glTarget) > 0.1f) {
                    glideTo(t, hWant);
                    Serial.printf("BNC: height -> %.0f mm (%.2f Hz) over %.1f s\n", hWant, glF1, glDur);
                }
            }
            // ---- the rhythm: steering only, every VS_EVERY_S ----
            if (t - lastSteerT >= VS_EVERY_S && t > tLaunch + T1 + T2 + 0.15f && nXY > 0) {
                lastSteerT = t;
                const float P = 1.0f / vibHz(t);
                float tNow = xyT[nXY - 1], n = 0, sx = 0, sy = 0;
                for (int i = 0; i < nXY; i++) if (xyT[i] > tNow - P) { sx += xyX[i]; sy += xyY[i]; n++; }
                if (n >= 4) {
                    float mx = sx / n, my = sy / n;
                    // speed from the mean 0.1 s ago
                    if (nMean == NMEAN) { for (int i = 1; i < NMEAN; i++) { meanT[i-1] = meanT[i]; meanX[i-1] = meanX[i]; meanY[i-1] = meanY[i]; } nMean--; }
                    meanT[nMean] = tNow; meanX[nMean] = mx; meanY[nMean] = my; nMean++;
                    float vx = 0, vy = 0;
                    for (int i = 0; i < nMean - 1; i++) if (tNow - meanT[i] <= 0.12f && tNow - meanT[i] >= 0.08f) {
                        vx = (mx - meanX[i]) / (tNow - meanT[i]); vy = (my - meanY[i]) / (tNow - meanT[i]); break;
                    }
                    float q = min(1.0f, vibHz(t) / VIB_HZ), qi = q * q * q;
                    intX = constrain(intX + mx * qi * VS_EVERY_S, -MAX_INT_MM * INT_S, MAX_INT_MM * INT_S);
                    intY = constrain(intY + my * qi * VS_EVERY_S, -MAX_INT_MM * INT_S, MAX_INT_MM * INT_S);
                    // longer flights see and push the ball later: softer gains above
                    // H_BASE_MM. The integral is scaled as it is summed, so the
                    // steady tilt it has found stays when the height changes
                    float kp = VS_KP * q * q, kd = VS_KD * q;
                    float tx = constrain(-(kp * mx + kd * vx + VS_KI * intX), -VS_MAX, VS_MAX);
                    float ty = constrain(-(kp * my + kd * vy + VS_KI * intY), -VS_MAX, VS_MAX);
                    steerTo(t, tx, ty, VS_EVERY_S);
                    if (t - lastReport >= 0.5f) {
                        lastReport = t;
                        Serial.printf("BNC: rhythm: ball %.0f, %.0f mm, %.0f, %.0f mm/s, apex %.0f mm -> tilt %.1f, %.1f deg\n",
                                      mx, my, vx, vy, apexWin, tx * 180 / PI, ty * 180 / PI);
                        apexWin = 0;
                    }
                }
            }
            bool restingV = t - tLaunch > 1.2f && t - lastAirT > 0.6f;
            if (restingV) { if (restSince < 0) restSince = t - REST_S - 0.01f; } else restSince = -1;
#else
            fAdvance(t);
            if (((int)(t * 1000)) % 2 == 0) plan(t);
            if (planned && t > plannedTI + 0.01f) {
                planned = false;
                nPlanned++;
                // ---- steering, once a hop: from the flight that just ended ----
                {
                    float from = lastMarkTI;   // the impact (or the launch's push) that started this flight
                    float ax_, bx_, cx_, ay_, by_, cy_;
                    if (fitFlight(xyX, from + 0.01f, plannedTI, ax_, bx_, cx_) &&
                        fitFlight(xyY, from + 0.01f, plannedTI, ay_, by_, cy_)) {
                        camCx = constrain(camCx + CAM_C_GAIN * (cx_ - camCx), -CAM_C_MAX, CAM_C_MAX);
                        camCy = constrain(camCy + CAM_C_GAIN * (cy_ - camCy), -CAM_C_MAX, CAM_C_MAX);
                        // a: where it landed (h ~ 0 there), b: its sideways speed, both free of the camera's tilt
                        float vx = bx_, vy = by_;
                        float T = 2.0f * sqrtf(2.0f * hCmd / G_MM);           // next flight
                        float kv = (1 + E_EST) * plannedVrel;                 // speed change per rad of tilt
                        intX = constrain(intX + ax_ * T, -MAX_INT_MM * INT_S, MAX_INT_MM * INT_S);
                        intY = constrain(intY + ay_ * T, -MAX_INT_MM * INT_S, MAX_INT_MM * INT_S);
                        // the impact that just happened had the tilt now held: its push is in the ball now
                        float nvx = vx + kv * tanf(steerToX), nvy = vy + kv * tanf(steerToY);
                        float nx = ax_ + nvx * T, ny = ay_ + nvy * T;           // where it lands next
                        float wantX = -(nx + intX / INT_S) / RETURN_S, wantY = -(ny + intY / INT_S) / RETURN_S;
                        float sx = constrain(atanf(STEER_GAIN * (wantX - nvx) / kv), -MAX_STEER_RAD, MAX_STEER_RAD);
                        float sy = constrain(atanf(STEER_GAIN * (wantY - nvy) / kv), -MAX_STEER_RAD, MAX_STEER_RAD);
                        steerTo(t, sx, sy);
                        Serial.printf("BNC: steer: landed %.0f, %.0f mm, flew %.0f, %.0f mm/s, cam %.2f, %.2f -> tilt %.1f, %.1f deg\n",
                                      ax_, ay_, vx, vy, camCx, camCy, sx * 180 / PI, sy * 180 / PI);
                    }
                }
                lastMarkTI = plannedTI;
                // the real plate may give back less than E_EST says: correct the commanded
                // apex from the first hop on
                if (APEX_GAIN > 0 && nPlanned > 1 && flightMax > 0.25f * H_TARGET_MM) {
                    hCmd += APEX_GAIN * (H_TARGET_MM - flightMax);
                    hCmd = constrain(hCmd, 0.5f * H_TARGET_MM, 2.0f * H_TARGET_MM);
                }
                Serial.printf("BNC: hop %d apex %.0f mm, ball %.0f, %.0f mm, cmd %.0f\n", nPlanned, flightMax,
                              ballData.x, ballData.y, hCmd);
                flightMax = 0;
            }
            flightMax = max(flightMax, f.h - plateBase(f.t));
            prunePlan(t);
            bool resting = f.h - plateZ_(f.t) < 0.5f && fabsf(f.v - plateV(f.t)) < 50.0f;
            if (resting) { if (restSince < 0) restSince = t; } else restSince = -1;
#endif
            const char *why = nullptr;
            if (restSince >= 0 && t - restSince > REST_S && t - tLaunch > 1.0f) why = "resting";
            if (t - lastFound > LOST_S) why = "lost";
            if (found && r > STRAY_MM) why = "strayed";
            if (t > SESSION_MAX_S) why = "clock restart";   // the float clock gets too coarse for DT
            if (exitWanted) why = "pattern change";
            if (why) {
                stopReason = why[0] == 'r' ? 1 : why[0] == 'l' ? 2 : why[0] == 's' ? 3 : why[0] == 'c' ? 5 : 4;
                Serial.printf("BNC: stop (%s) after %d hops\n", why, hops);
                float b = plateBase(t);
                if (haveLaunchV) {
                    launchTiltX = constrain(launchTiltX - LAUNCH_TILT_GAIN * launchVx / LAUNCH_V, -MAX_LAUNCH_TILT, MAX_LAUNCH_TILT);
                    launchTiltY = constrain(launchTiltY - LAUNCH_TILT_GAIN * launchVy / LAUNCH_V, -MAX_LAUNCH_TILT, MAX_LAUNCH_TILT);
                    Serial.printf("BNC: launch threw the ball at %.0f, %.0f mm/s: launch tilt now %.2f, %.2f deg\n",
                                  launchVx, launchVy, launchTiltX * 180 / PI, launchTiltY * 180 / PI);
                }
                steerTo(t, 0, 0, 0.5f);
                vibStopT = t;   // the rhythm fades out over VIB_RAMP_S
                // a stroke or tilt already under way finishes (clearing them made
                // the plate jump by up to the stroke height); nothing new is planned
                fOn = false;
                baseMode = B_RAMP; rampFrom = b; rampTo = 0; rampT0 = t; rampDur = max(0.6f, fabsf(b) / LOWER_MM_S);
                enter(S_LOWER, t);
            }
            break;
        }
        case S_CALIB: {
            // up CAL_MM (ramp), hold, down (ramp), hold; the ball rests and the PID keeps it centred
            float tc = t - tState;
            const float up = CAL_RAMP_S, hold1 = up + CAL_HOLD_S, down = hold1 + CAL_RAMP_S, hold2 = down + CAL_HOLD_S;
            if (tc >= hold1 && rampTo != 0) { rampFrom = CAL_MM; rampTo = 0; rampT0 = t; }
            int k = (tc > up + 0.3f && tc < hold1) ? 1 : (tc > down + 0.3f && tc < hold2) ? 0 : -1;
            if (k >= 0 && fresh && found) { calSum[k] += ballExtra[2]; calN[k]++; }
            // the ball moved or is gone (a single missed frame is no reason): back down, centre, retry
            if (exitWanted || t - lastFound > 0.2f || (found && r > 20.0f)) {
                Serial.printf("BNC: calibration aborted (%s, ball %.0f, %.0f mm)\n", exitWanted ? "pattern change" : found ? "ball moved" : "ball lost", ballData.x, ballData.y);
                float b = plateBase(t);
                baseMode = B_RAMP; rampFrom = b; rampTo = 0; rampT0 = t; rampDur = max(0.6f, b / LOWER_MM_S);
                enter(S_LOWER, t);
                break;
            }
            if (tc >= hold2) {
                if (calN[0] > 10 && calN[1] > 10) {
                    float dz = calSum[1] / calN[1] - calSum[0] / calN[0];
                    if (dz > 5.0f) zScale = constrain(CAL_MM / dz, 0.6f, 1.6f);
                    calibrated = true;
                    Serial.printf("BNC: height scale %.3f (camera %.1f mm for %.0f mm of plate)\n", zScale, dz, CAL_MM);
                }
                baseMode = B_HOLD; baseHold = 0;
                enter(S_CENTRE, t); centreOkSince = -1; zcN = 0; zcSum = 0;
            }
            break;
        }
        case S_LOWER:
            if (t - tState >= rampDur + 0.3f) {
                baseMode = B_HOLD; baseHold = 0; enter(S_CENTRE, t); centreOkSince = -1; zcN = 0;
                pidFrom = t;   // the ball has had the lowering to settle: the PID eases in from here
            }
            break;
        case S_PARK:
            // a ball (or another pattern: the balancing loop starts from H0)
            if ((exitWanted || (found && t - lastFound < 0.05f)) && t - tState > 2.0f) {
                riseFrom = 0.0f; riseWithPid = false; enter(S_RISE, t);
            }
            break;
        }

        // ---- centring PID (CENTRE, and easing in while lowering) ----
        float env = 0;
        if (state == S_CENTRE) env = cosRamp(0, 1, (t - pidFrom) / 0.5f);
        if (state == S_CALIB) env = 1;
        if (state == S_RISE) env = riseWithPid ? 1.0f : cosRamp(0, 1, (t - tState - 0.5f) / 0.5f);
        // the PID runs like in the balancing loop (it handles a missed frame or a
        // lost ball itself; zeroing its output then jerked the plate); after a
        // pause it restarts its filters but keeps its integral
        if (env > 0) {
            if (us - lastPid >= 5000) {
                lastPid = us;
                if (!pidOn) {
                    resetPIDFilters();
                    pidOn = true;
                    for (int i = 0; i < 4; i++) pidRaw[i] = pidHold[i];
                }
                if (found || t - lastFound < 0.3f || estopActive) {
                    computeMotorAngles(0.0f, 0.0f, motorAngles, false);   // PID only; (e-stop: eases to level)
                    for (int i = 0; i < 4; i++) pidRaw[i] = -motorAngles[i];
                }
            }
        } else pidOn = false;
        // blended from the held tilt, and at most PID_SLEW deg/s an arm for 1 s
        // after a bounce (the PID meeting a ball that still hops must not snap the
        // plate); otherwise as fast as the balancing loop (30 deg/s throughout
        // lagged it into an oscillation)
        const float PID_SLEW = (t - pidFrom < 1.0f) ? 30.0f : 200.0f;
        for (int i = 0; i < 4; i++) {
            float want = pidRaw[i] * env + pidHold[i] * (1.0f - env);
            float d = 0.1f * (want - pidShare[i]);
            pidShare[i] += constrain(d, -PID_SLEW * DT, PID_SLEW * DT);
        }

        // ---- arms ----
        float a[4], a2[4];
        if (state == S_RISE || state == S_PARK) {
            float from = (state == S_RISE) ? riseFrom : H0_DEG, to = (state == S_RISE) ? H0_DEG : 0.0f;
            float h1 = cosRamp(from, to, (t - tState) / RISE_S), h2 = cosRamp(from, to, (t + DT - tState) / RISE_S);
            float m[4];
            for (int i = 0; i < 4; i++) m[i] = pidShare[i];
            flatPlateArms(h1, m, a);
            flatPlateArms(h2, m, a2);
        } else {
            armsAt(t, a);
            armsAt(t + DT, a2);
        }
        for (int i = 0; i < 4; i++) track(*st[i], sign[i], a[i], (a2[i] - a[i]) / DT);
    }
}

// the bounce-only firmware (-DBOUNCE_MODE): sessions forever, from the arms
// initArms() left at ARM_MIN_DEG
void runBounce() {
    float share[4] = {0, 0, 0, 0}, h = ARM_MIN_DEG;
    while (true) h = runBounceSession(h, share, false);
}
