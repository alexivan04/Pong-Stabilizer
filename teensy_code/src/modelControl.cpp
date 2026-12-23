#include "modelControl.h"
#include "controlGains.h"

volatile uint8_t controlMode = CTRL_PID;
float ctlPreview[2][CTL_PREVIEW_MAX];
bool  ctlPreviewOk = false;
AxisModel ctlAxis[2];

int   ctlPreviewN()  { return MPC_N; }
float ctlPreviewDt() { return MPC_DT; }
float ctlURate()     { return CTL_U_RATE; }
float ctlUNorm()     { return CTL_U_NORM; }

static const int HIST = 16;
static const int DELAY_TICKS = (int)(CTL_MEAS_DELAY / CTL_TS + 0.5f);   // 7
static_assert(MPC_N <= CTL_PREVIEW_MAX, "preview too short for the MPC horizon");

void ctlReset(AxisModel &m, float x) {
    m.x = x;
    m.v = 0;
    for (int i = 0; i < HIST; i++) m.hist[i] = x;
    m.valid = true;
}

// x' = v, v' = -b p + d, p' = (q - p) / tau, q = last tick's command
void ctlPredict(AxisModel &m, float uApplied) {
    const float T = CTL_TS;
    float acc = -CTL_B * m.p + m.d;
    m.x += T * m.v + 0.5f * T * T * acc;
    m.v += T * acc;
    float a = expf(-T / CTL_TAU);
    m.p = a * m.p + (1.0f - a) * m.q;
    m.q = uApplied;
    m.head = (m.head + 1) % HIST;
    m.hist[m.head] = m.x;
}

// The frame shows the ball DELAY_TICKS ago: the innovation is taken against the
// estimate of then, and the correction carried to now (and to the stored ticks
// since then, which later frames are compared with) through the free motion.
void ctlMeasure(AxisModel &m, float z) {
    int back = DELAY_TICKS < HIST ? DELAY_TICKS : HIST - 1;
    float y = z - m.hist[(m.head - back + HIST) % HIST];
    float dx = KF_L[0] * y, dv = KF_L[1] * y, dd = KF_L[2] * y;
    for (int k = 0; k <= back; k++) {
        float t = k * CTL_TS;
        m.hist[(m.head - back + k + HIST) % HIST] += dx + t * dv + 0.5f * t * t * dd;
    }
    float t = back * CTL_TS;
    m.x += dx + t * dv + 0.5f * t * t * dd;
    m.v += dv + t * dd;
    m.d += dd;
    m.d = constrain(m.d, -CTL_B * 6.0f, CTL_B * 6.0f);   // at most a 6 deg level error
}

float ctlLQR(const AxisModel &m, float r, float rd, float rdd) {
    float pRef = (m.d - rdd) / CTL_B;   // the tilt that gives the ball the target's acceleration
    float e[4] = {m.x - r, m.v - rd, m.p - pRef, m.q - pRef};
    float u = pRef;
    for (int i = 0; i < 4; i++) u -= LQR_K[i] * e[i];
    return u;
}

// min over U (MPC_N commands, MPC_DT apart) of
//   sum |X_j - Xref_j|^2_Q + |U_j - pRef_j|^2 R + |U_j - U_{j-1}|^2 S,  |U_j| <= CTL_U_MAX
// with X = SX x0 + SU U + SD d. The cost's Hessian H is fixed (controlGains.h);
// the unconstrained optimum is -H^-1 g, and when that breaks the limit, projected
// gradient steps (FISTA) from it.
float ctlMPC(const AxisModel &m, int axis, float r0) {
    const int N = MPC_N;
    static float ref[3 * MPC_N], uref[MPC_N], w[3 * MPC_N], g[MPC_N], U[MPC_N], Y[MPC_N], Uo[MPC_N];
    float rr[MPC_N + 2];
    rr[0] = r0;
    for (int j = 1; j <= N; j++) rr[j] = ctlPreviewOk ? ctlPreview[axis][j - 1] : r0;
    rr[N + 1] = 2 * rr[N] - rr[N - 1];
    for (int j = 1; j <= N; j++) {
        float rd  = (rr[j + 1] - rr[j - 1]) / (2 * MPC_DT);
        float rdd = (rr[j + 1] - 2 * rr[j] + rr[j - 1]) / (MPC_DT * MPC_DT);
        float pRef = (m.d - rdd) / CTL_B;
        ref[3 * (j - 1)] = rr[j];
        ref[3 * (j - 1) + 1] = rd;
        ref[3 * (j - 1) + 2] = pRef;
        uref[j - 1] = pRef;
    }
    const float x0[3] = {m.x, m.v, m.p};
    for (int i = 0; i < 3 * N; i++)
        w[i] = MPC_SX[3 * i] * x0[0] + MPC_SX[3 * i + 1] * x0[1] + MPC_SX[3 * i + 2] * x0[2] + MPC_SD[i] * m.d - ref[i];
    for (int i = 0; i < N; i++) {
        float s = 0;
        const float *row = &MPC_M1[i * 3 * N];
        for (int k = 0; k < 3 * N; k++) s += row[k] * w[k];
        g[i] = s - MPC_R * uref[i];
    }
    g[0] -= MPC_S * m.q;
    bool clipped = false;
    for (int i = 0; i < N; i++) {
        float s = 0;
        const float *row = &MPC_HINV[i * N];
        for (int k = 0; k < N; k++) s -= row[k] * g[k];
        if (s > CTL_U_MAX) { s = CTL_U_MAX; clipped = true; }
        if (s < -CTL_U_MAX) { s = -CTL_U_MAX; clipped = true; }
        U[i] = s;
    }
    if (clipped) {
        for (int i = 0; i < N; i++) Y[i] = Uo[i] = U[i];
        float tk = 1.0f;
        for (int it = 0; it < 25; it++) {
            for (int i = 0; i < N; i++) {
                float s = g[i];
                const float *row = &MPC_H[i * N];
                for (int k = 0; k < N; k++) s += row[k] * Y[k];
                U[i] = constrain(Y[i] - s / MPC_LIP, -CTL_U_MAX, CTL_U_MAX);
            }
            float tn = 0.5f * (1.0f + sqrtf(1.0f + 4.0f * tk * tk));
            for (int i = 0; i < N; i++) {
                Y[i] = U[i] + (tk - 1.0f) / tn * (U[i] - Uo[i]);
                Uo[i] = U[i];
            }
            tk = tn;
        }
    }
    return U[0];
}
