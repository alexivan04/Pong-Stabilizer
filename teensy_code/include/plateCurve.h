#ifndef PLATE_CURVE_H
#define PLATE_CURVE_H

// Plate centre height (mm, from the camera) against the common arm angle (deg
// above the low stop), from the CAD model (digital_twin/experiments/bounce.py,
// plate_curve). The height is not linear in the arm angle: 2.3 mm/deg low down,
// 1.4 near the top.
static const float CURVE_DEG[] = {4, 7, 10, 13, 16, 19, 22, 25, 28, 31, 34, 37, 40};
static const float CURVE_MM[]  = {207.4, 214.3, 221.1, 227.9, 234.5, 241.0, 247.2,
                                  253.2, 258.9, 264.3, 269.3, 273.9, 278.2};
static const int   CURVE_N     = 13;

static inline float curveInterp(float x, const float *xs, const float *ys, int n) {
    if (x <= xs[0]) return ys[0] + (ys[1] - ys[0]) * (x - xs[0]) / (xs[1] - xs[0]);
    for (int i = 1; i < n; i++)
        if (x <= xs[i]) return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
    return ys[n - 1] + (ys[n - 1] - ys[n - 2]) * (x - xs[n - 1]) / (xs[n - 1] - xs[n - 2]);
}
static inline float plateZ(float deg)   { return curveInterp(deg, CURVE_DEG, CURVE_MM, CURVE_N); }
static inline float plateDeg(float z)   { return curveInterp(z, CURVE_MM, CURVE_DEG, CURVE_N); }
static inline float plateMmPerDeg(float deg) { return plateZ(deg + 0.5f) - plateZ(deg - 0.5f); }

// Arm angles for a plate at height deg h with each arm's tilt share m[i] (deg, +
// = up, as computeMotorAngles mixes them), as corner heights on a flat plate.
// Mixed in degrees instead, opposite corners would not average to the same
// height (up to ~3 mm of bend asked for at a pattern start, and more at larger
// tilts); with metal arms the four legs then push on the plate.
static inline void flatPlateArms(float h, const float m[4], float out[4]) {
    float zc = plateZ(h), k = plateMmPerDeg(h);
    for (int i = 0; i < 4; i++) out[i] = plateDeg(zc + k * m[i]);
}

#endif
