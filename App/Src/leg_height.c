#include "leg_height.h"
#include <math.h>

volatile LegHeight g_height;
// LeftLegStartup.m: alpha=-2.657, beta=-0.363. Positive Y points down.
static const float foot_x0 = 73.246011f, foot_y0 = HEIGHT_MIN_Y_MM;
static const float arm = 112.5f, link_len = 220.0f, base = 150.0f;
static const float dt_s = 0.004f; // MotorCtrl_Task, 4 ms
static float last_filt_remote;
static float prev_dy;

void Height_Reset(uint8_t knob)
{
    last_filt_remote = 0.0f;
    prev_dy = 0.0f;
    g_height = (LegHeight){
        .knob = knob,
        .knob_filtered = (float)knob,
        .target_y_mm = foot_y0,
        .command_y_mm = foot_y0,
        .command_x_mm = foot_x0,
        .measured_y_mm = foot_y0,
    };
}

// Intersect equal-radius circles, selecting the foot below the hip axes (+Y down).
static float FootY(float alpha, float beta)
{
    float ay = arm * sinf(alpha), cy = arm * sinf(beta);
    float dx = base + arm * (cosf(beta) - cosf(alpha)), dy = cy - ay;
    float d2 = dx * dx + dy * dy;
    if (!(d2 > 0.0f && d2 < 4.0f * link_len * link_len && dx > 0.0f))
        return NAN;
    return (ay + cy) * 0.5f + dx * sqrtf(link_len * link_len / d2 - 0.25f);
}

// Transition foot X smoothly from folded startup (73.25 mm) to centered 75 mm at 120 mm.
static float FootX(float y)
{
    float s = (y - foot_y0) / (HEIGHT_START_MM - foot_y0);
    s = fmaxf(0.0f, fminf(1.0f, s));
    return foot_x0 + s * (HEIGHT_TARGET_X_MM - foot_x0);
}

// The two cranks use opposite IK branches (+1 for alpha, -1 for beta).
static float Crank(float x, float y, float branch)
{
    float d2 = x * x + y * y;
    float c = (d2 + arm * arm - link_len * link_len) / (2.0f * arm * sqrtf(d2));
    if (!(fabsf(c) < 1.0f))
        return NAN;
    return atan2f(y, x) + branch * acosf(c);
}

static int SolveDelta(float y, float *da, float *db)
{
    float x = FootX(y);
    float a0 = Crank(foot_x0, foot_y0, 1.0f);
    float b0 = Crank(foot_x0 - base, foot_y0, -1.0f);
    float a = Crank(x, y, 1.0f);
    float b = Crank(x - base, y, -1.0f);
    *da = (a - a0) * 57.2957795f;
    *db = (b - b0) * 57.2957795f;
    return isfinite(*da) && isfinite(*db);
}

// RM_008(1) pot low-pass + 0.5x target-increment feedforward + 0.85/0.15 smoothing.
static void SmoothKnob(uint8_t knob, float *kf_out, float *remote_out)
{
    float kf = g_height.knob_filtered + 0.02f * ((float)knob - g_height.knob_filtered);
    float filt_remote = kf <= (float)HEIGHT_KNOB_ZERO ? 0.0f :
        HEIGHT_TRAVEL_MM * (kf - (float)HEIGHT_KNOB_ZERO) / (float)(255U - HEIGHT_KNOB_ZERO);
    filt_remote = fmaxf(0.0f, fminf(HEIGHT_TRAVEL_MM, filt_remote));
    float diff = filt_remote - last_filt_remote;
    last_filt_remote = filt_remote;
    float dynamic_remote = filt_remote + 0.5f * diff;
    float remote = g_height.remote_mm * 0.85f + dynamic_remote * 0.15f;
    *kf_out = kf;
    *remote_out = fmaxf(0.0f, fminf(HEIGHT_TRAVEL_MM, remote));
}

int Height_Track(uint8_t knob, float la, float lb, float ra, float rb)
{
    float ly = FootY(la, lb), ry = FootY(ra, rb);
    if (!isfinite(ly) || !isfinite(ry))
        return 0;
    float kf, remote;
    SmoothKnob(knob, &kf, &remote);
    float y = HEIGHT_START_MM + remote;
    g_height = (LegHeight){
        .knob = knob,
        .knob_filtered = kf,
        .remote_mm = remote,
        .target_y_mm = y,
        .command_y_mm = y,
        .command_x_mm = HEIGHT_TARGET_X_MM,
        .measured_y_mm = 0.5f * (ly + ry),
    };
    return 1;
}

int Height_Update(uint8_t knob, float la, float lb, float ra, float rb)
{
    float ly = FootY(la, lb), ry = FootY(ra, rb);
    if (!isfinite(ly) || !isfinite(ry))
        return 0;

    float kf, remote;
    SmoothKnob(knob, &kf, &remote);

    float target_y = HEIGHT_START_MM + remote;
    float prev_y = g_height.command_y_mm;
    float prev_da = g_height.delta_deg[0];
    float prev_db = g_height.delta_deg[1];

    // Limit vertical speed and acceleration/reversal (deceleration is uncapped to avoid overshoot).
    float desired_dy = target_y - prev_y;
    float max_ddy = HEIGHT_MAX_ACCEL_MM_S2 * dt_s * dt_s;
    int same_dir = (prev_dy * desired_dy) > 0.0f;
    float lim_dy = fminf(HEIGHT_MAX_RATE_MM_S * dt_s, (same_dir ? fabsf(prev_dy) : 0.0f) + max_ddy);
    float dy = fmaxf(-lim_dy, fminf(lim_dy, desired_dy));

    float y = fmaxf(foot_y0, fminf(HEIGHT_MAX_Y_MM, prev_y + dy));
    float da = 0.0f, db = 0.0f;
    if (!SolveDelta(y, &da, &db))
        return 0;

    // Cap joint angular rate near the folded startup region where |d(angle)/dy| is large.
    float max_ddeg = fmaxf(fabsf(da - prev_da), fabsf(db - prev_db));
    float cap_ddeg = HEIGHT_MAX_JOINT_DPS * dt_s;
    if (max_ddeg > cap_ddeg) {
        dy *= cap_ddeg / max_ddeg;
        y = fmaxf(foot_y0, fminf(HEIGHT_MAX_Y_MM, prev_y + dy));
        if (!SolveDelta(y, &da, &db))
            return 0;
    }

    prev_dy = y - prev_y;
    g_height = (LegHeight){
        .knob = knob,
        .knob_filtered = kf,
        .remote_mm = remote,
        .target_y_mm = target_y,
        .command_y_mm = y,
        .command_x_mm = FootX(y),
        .measured_y_mm = 0.5f * (ly + ry),
        .delta_deg = {da, db},
        .rate_dps = {(da - prev_da) / dt_s, (db - prev_db) / dt_s},
    };
    return 1;
}
