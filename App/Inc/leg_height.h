#ifndef LEG_HEIGHT_H
#define LEG_HEIGHT_H
#include <stdint.h>

// Left knob (pot_l: 0..255), active only in lever-3 balance mode.
// Aligned to RM_008(1): stand up from folded pose (73.25, 83.76) mm to
// startHeight = 120 mm (x = 75 mm), then map pot_l -> 0..150 mm (120..270 mm).
#define HEIGHT_KNOB_ZERO      5U
#define HEIGHT_MIN_Y_MM       83.762865f
#define HEIGHT_START_MM       120.0f
#define HEIGHT_TRAVEL_MM      150.0f
#define HEIGHT_TARGET_X_MM    75.0f
#define HEIGHT_MAX_Y_MM       (HEIGHT_START_MM + HEIGHT_TRAVEL_MM)
#define HEIGHT_MAX_RATE_MM_S  80.0f
#define HEIGHT_MAX_ACCEL_MM_S2 400.0f
#define HEIGHT_MAX_JOINT_DPS  30.0f   // output shaft deg/s (240 deg/s rotor)

typedef struct {
    uint8_t knob;
    float knob_filtered;   // low-pass filtered pot_l (0..255)
    float remote_mm;       // RM_008(1) smoothed knob increment (0..150 mm)
    float target_y_mm;     // desired foot Y: startHeight + remote_mm (120..270 mm)
    float command_y_mm;    // rate-limited commanded foot Y (83.76..270 mm)
    float command_x_mm;    // foot X for command_y_mm (73.25 -> 75 mm during stand-up)
    float measured_y_mm;   // FK average foot Y (mm), 83.76 mm at folded startup
    float delta_deg[2];    // alpha, beta relative to folded startup pose (deg)
    float rate_dps[2];     // output shaft feedforward speed for alpha, beta (deg/s)
} LegHeight;

extern volatile LegHeight g_height;
void Height_Reset(uint8_t knob);
int Height_Update(uint8_t knob, float left_alpha, float left_beta,
                  float right_alpha, float right_beta);
// VMC (RM_008(1) style): target = 120 mm + smoothed knob, x = 75 mm, no stand-up ramp.
// Updates knob smoothing and FK height only.
int Height_Track(uint8_t knob, float left_alpha, float left_beta,
                 float right_alpha, float right_beta);
#endif
