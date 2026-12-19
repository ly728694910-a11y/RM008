#include "vmc.h"
#include <math.h>

#define L1 112.5f   // O -> A
#define L2 220.0f   // A -> P
#define L4 112.5f   // B -> C
#define L5 150.0f   // O -> B (L3 = L2 = 220 mm)
#define VMC_DT_S 0.004f
#define VMC_PITCH_GATE 0.0087266f  // 0.5 deg, RM_008(1) roll-integral gate
#define VMC_ROLL_OFFSET_MAX 30.0f
#define VMC_WHEEL_X_MAX 30.0f

// RM_008(1) VMC_InitParams and app_control.c wheel term 0.8 * 0.066 * 25.
VmcParams g_vmc_params = {
    .kp_y = 0.9f, .kd_y = 0.09f,
    .kp_x = 1.8f, .kd_x = 0.18f,
    .gravity_n = 27.0f,
    .kp_roll = 50.0f, .kd_roll = 10.0f, .ki_roll_mm = 700.0f,
    .kp_split = 1.0f,
    .wheel_x_gain = 1.32f,
    .torque_limit_nm = 9.6f,
};
volatile VmcState g_vmc;

static float Limit(float x, float lim)
{
    return fmaxf(-lim, fminf(lim, x));
}

void VMC_Reset(void)
{
    g_vmc = (VmcState){0};
}

int VMC_Forward(float a, float b, float *px, float *py, float J[2][2])
{
    float ax = L1 * cosf(a), ay = L1 * sinf(a);
    float cx = L5 + L4 * cosf(b), cy = L4 * sinf(b);
    float dx = cx - ax, dy = cy - ay, d2 = dx * dx + dy * dy;
    if (!(d2 > 1.0f && d2 < 4.0f * L2 * L2))
        return 0;
    // Lower intersection of |P-A| = |P-C| = 220 mm (+Y down).
    float h = sqrtf(L2 * L2 / d2 - 0.25f);
    float x = 0.5f * (ax + cx) - dy * h;
    float y = 0.5f * (ay + cy) + dx * h;
    float t1 = atan2f(y - ay, x - ax);  // direction A -> P
    float t2 = atan2f(y - cy, x - cx);  // direction C -> P
    float s = sinf(t2 - t1);
    if (!(fabsf(s) > 0.05f))
        return 0;
    // From A' + L2*t1'*n1 = C' + L3*t2'*n2 projected on u2, n = (-sin, cos).
    float ka = L1 * sinf(t2 - a) / s;
    float kb = L4 * sinf(t2 - b) / s;
    J[0][0] = -L1 * sinf(a) + ka * sinf(t1);
    J[1][0] =  L1 * cosf(a) - ka * cosf(t1);
    J[0][1] = -kb * sinf(t1);
    J[1][1] =  kb * cosf(t1);
    *px = x;
    *py = y;
    return isfinite(x) && isfinite(y);
}

int VMC_Update(const VmcInput *in)
{
    const VmcParams *p = &g_vmc_params;
    VmcState s = g_vmc;
    float J[2][2][2];
    for (unsigned i = 0; i < 2; ++i) {
        const VmcLeg *l = &in->leg[i];
        if (!VMC_Forward(l->alpha, l->beta, &s.x[i], &s.y[i], J[i]))
            return 0;
        s.xdot[i] = J[i][0][0] * l->alpha_rate + J[i][0][1] * l->beta_rate;
        s.ydot[i] = J[i][1][0] * l->alpha_rate + J[i][1][1] * l->beta_rate;
    }

    // RM_008(1) VMC_Update: integrate roll only while pitched beyond 0.5 deg.
    if (fabsf(in->pitch_rad) > VMC_PITCH_GATE)
        s.roll_offset_mm += in->roll_rad * p->ki_roll_mm * VMC_DT_S;
    s.roll_offset_mm = Limit(s.roll_offset_mm, VMC_ROLL_OFFSET_MAX);
    s.split_n = p->kp_split * (s.x[VMC_RIGHT] - s.x[VMC_LEFT]);
    float roll_f = p->kp_roll * in->roll_rad + p->kd_roll * in->roll_rate_rad_s;
    float shift = Limit(p->wheel_x_gain * in->wheel_rad_s, VMC_WHEEL_X_MAX);

    for (unsigned i = 0; i < 2; ++i) {
        float sgn = i == VMC_RIGHT ? 1.0f : -1.0f;
        s.target_y[i] = in->target_y_mm + sgn * s.roll_offset_mm;
        s.target_x[i] = in->target_x_mm + shift;
        s.fy[i] = p->kp_y * (s.target_y[i] - s.y[i]) - p->kd_y * s.ydot[i] +
                  p->gravity_n + sgn * roll_f;
        s.fx[i] = p->kp_x * (s.target_x[i] - s.x[i]) - p->kd_x * s.xdot[i] -
                  sgn * s.split_n;
        // tau = J^T F, N*mm -> N*m.
        float ta = (J[i][0][0] * s.fx[i] + J[i][1][0] * s.fy[i]) * 0.001f;
        float tb = (J[i][0][1] * s.fx[i] + J[i][1][1] * s.fy[i]) * 0.001f;
        if (!isfinite(ta) || !isfinite(tb))
            return 0;
        s.tau_alpha[i] = Limit(ta, p->torque_limit_nm);
        s.tau_beta[i] = Limit(tb, p->torque_limit_nm);
    }
    g_vmc = s;
    return 1;
}
