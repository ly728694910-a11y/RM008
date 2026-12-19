#ifndef VMC_H
#define VMC_H
#include <stdint.h>

// Five-bar virtual model control, adapted from RM_008(1) Algorithm/vmc.c.
// Frame: +X forward, +Y down, mm. alpha at O=(0,0), beta at B=(150,0).
// Generalized torques are positive when they increase alpha/beta.
// Motor torque = joint_dir * generalized torque (same as MG6012_SetTorque).

// 1: lever-3 balance drives the legs with VMC torque (0xA1).
// 0: previous position/speed loop (0xA2).
#ifndef BALANCE_JOINT_VMC
#define BALANCE_JOINT_VMC 1
#endif

enum { VMC_LEFT = 0, VMC_RIGHT = 1 };

typedef struct {
    float kp_y, kd_y;        // N/mm, N/(mm/s)
    float kp_x, kd_x;        // N/mm, N/(mm/s)
    float gravity_n;         // per-leg +Y feedforward, N
    float kp_roll, kd_roll;  // N/rad, N/(rad/s); +roll raises right-leg Fy
    float ki_roll_mm;        // roll integral to height split, mm/(rad*s), |offset| <= 30 mm
    float kp_split;          // anti-split coupling on x_right - x_left, N/mm
    float wheel_x_gain;      // foot X shift per wheel rad/s, mm/(rad/s), |shift| <= 30 mm
    float torque_limit_nm;   // per joint
} VmcParams;

typedef struct {
    float alpha, beta;            // rad
    float alpha_rate, beta_rate;  // rad/s
} VmcLeg;

typedef struct {
    VmcLeg leg[2];
    float target_x_mm, target_y_mm;
    float wheel_rad_s;            // mean wheel speed, forward positive
    float roll_rad, roll_rate_rad_s, pitch_rad;
} VmcInput;

typedef struct {
    float x[2], y[2], xdot[2], ydot[2];  // mm, mm/s
    float target_x[2], target_y[2];      // mm
    float fx[2], fy[2];                  // N
    float tau_alpha[2], tau_beta[2];     // generalized, N*m, limited
    float roll_offset_mm, split_n;
} VmcState;

extern VmcParams g_vmc_params;   // tunable from the debugger
extern volatile VmcState g_vmc;

void VMC_Reset(void);
// Foot position and Jacobian J[row=x,y][col=alpha,beta] in mm/rad. 0 if unreachable or near singular.
int VMC_Forward(float alpha, float beta, float *x, float *y, float J[2][2]);
// One 4 ms step. Returns 0 (state unchanged) on invalid geometry or non-finite output.
int VMC_Update(const VmcInput *in);

#endif
