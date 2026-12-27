/* Faithful port of the original Sesame firmware's pose/gait API.
 *
 * ORIGINAL (Arduino/Wire): https://github.com/dorianborian/sesame-robot
 *   firmware/movement-sequences.h
 *
 * Logical channel order from the original (ServoName enum):
 *   R1=0, R2=1, L1=2, L2=3, R4=4, R3=5, L3=6, L4=7
 *
 * On OUR hardware the physical PCA9685 channels are different
 * (servos plugged in backwards): see docs/wiring.md. The translation
 * from logical→physical is handled inside the setServoAngle() shim in
 * main.c — pose/gait code uses logical channels and literal angles
 * identical to the original.
 */

#ifndef SESAME_SEQUENCES_H
#define SESAME_SEQUENCES_H

#include <stdint.h>
#include <stdbool.h>

enum SesameServo {
    SERVO_R1 = 0,
    SERVO_R2 = 1,
    SERVO_L1 = 2,
    SERVO_L2 = 3,
    SERVO_R4 = 4,
    SERVO_R3 = 5,
    SERVO_L3 = 6,
    SERVO_L4 = 7,
    SESAME_SERVO_COUNT = 8,
};

/* Low-level hooks the host provides. setServoAngle writes a logical
 * channel (0..7) to an angle in degrees (0..180); delayWithFace sleeps
 * for ms and services any face animation / background work. */
void setServoAngle(uint8_t logical_ch, int angle);
void delayWithFace(uint32_t ms);

/* The current motion. The original used a String; here it's an index
 * into a static table so WALK/TURN loops can bail out mid-cycle when
 * /stop or /pose/<other> fires. Implementation: an int set by the
 * HTTP handler, read by the sequence loops (volatile). */
extern volatile int g_current_motion;   /* enum SesameMotion */
extern volatile int g_frame_delay_ms;   /* gait step pacing */

enum SesameMotion {
    MOTION_IDLE = 0,
    MOTION_REST,
    MOTION_STAND,
    MOTION_WAVE,
    MOTION_DANCE,
    MOTION_SWIM,
    MOTION_POINT,
    MOTION_PUSHUP,
    MOTION_BOW,
    MOTION_CUTE,
    MOTION_FREAKY,
    MOTION_WORM,
    MOTION_SHAKE,
    MOTION_SHRUG,
    MOTION_DEAD,
    MOTION_CRAB,
    MOTION_WALK,
    MOTION_WALK_BACK,
    MOTION_TURN_LEFT,
    MOTION_TURN_RIGHT,
    MOTION_COUNT,
};

/* Human-readable names, parallel to enum SesameMotion. */
extern const char *const sesame_motion_names[MOTION_COUNT];

int sesame_motion_from_name(const char *name);  /* -1 on miss */

/* Run the given pose or gait to completion (or until cancelled by a
 * new g_current_motion). Returns when finished or interrupted.
 *
 * WALK / WALK_BACK / TURN_* loop until g_current_motion changes.
 * Poses run once and return. */
void sesame_run_motion(int motion);

#endif
