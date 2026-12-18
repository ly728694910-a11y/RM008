#ifndef DATA_ALIGN_H
#define DATA_ALIGN_H

#include "app_imu.h"
#include "bsp_imu.h"

#define ALIGN_JOINT_US 5000U
#define ALIGN_WHEEL_US 5000U
#define ALIGN_HOLD_US 10000U

enum { ALIGN_J1, ALIGN_J2, ALIGN_J3, ALIGN_J5, ALIGN_LEFT, ALIGN_RIGHT };
typedef enum { ALIGN_MISSING, ALIGN_FRESH, ALIGN_HELD, ALIGN_EXPIRED } AlignState;
typedef struct {
    ImuData imu;
    FeedbackStamp motors[IMU_MOTOR_COUNT];
    uint32_t age_us[IMU_MOTOR_COUNT];
    AlignState state[IMU_MOTOR_COUNT];
} AlignSnapshot;

static inline AlignState Align_Classify(const ImuBlock *b, unsigned i, uint32_t *age)
{
    const FeedbackStamp *m = &b->motors[i];
    *age = UINT32_MAX;
    if (!m->received) return ALIGN_MISSING;
    if (b->tick - m->ms >= 4294967U) return ALIGN_EXPIRED;
    *age = b->rx_us - m->us;
    if (*age > ALIGN_HOLD_US) return ALIGN_EXPIRED;
    return *age > (i < ALIGN_LEFT ? ALIGN_JOINT_US : ALIGN_WHEEL_US)
           ? ALIGN_HELD : ALIGN_FRESH;
}

// Task context only. False before first attitude frame or for missing/expired
// motors. Check IMU freshness separately before applying any control output.
int DataAlign_Read(AlignSnapshot *out);

#endif
