/* Direct port of the original Sesame firmware's movement-sequences.h.
 * Keep the shape of each sequence as close to the original as possible so
 * side-by-side diffs are easy. Only translation: setServoAngle lives in
 * main.c and remaps logical→physical channels before writing.
 */

#include "sequences.h"

#include <string.h>
#include <stdio.h>

volatile int g_current_motion = MOTION_IDLE;
volatile int g_frame_delay_ms = 90;  /* WALK/TURN step delay — stock value */

const char *const sesame_motion_names[MOTION_COUNT] = {
    [MOTION_IDLE]       = "idle",
    [MOTION_REST]       = "rest",
    [MOTION_STAND]      = "stand",
    [MOTION_WAVE]       = "wave",
    [MOTION_DANCE]      = "dance",
    [MOTION_SWIM]       = "swim",
    [MOTION_POINT]      = "point",
    [MOTION_PUSHUP]     = "pushup",
    [MOTION_BOW]        = "bow",
    [MOTION_CUTE]       = "cute",
    [MOTION_FREAKY]     = "freaky",
    [MOTION_WORM]       = "worm",
    [MOTION_SHAKE]      = "shake",
    [MOTION_SHRUG]      = "shrug",
    [MOTION_DEAD]       = "dead",
    [MOTION_CRAB]       = "crab",
    [MOTION_WALK]       = "forward",
    [MOTION_WALK_BACK]  = "backward",
    [MOTION_TURN_LEFT]  = "left",
    [MOTION_TURN_RIGHT] = "right",
};

int sesame_motion_from_name(const char *name)
{
    if (!name) return -1;
    for (int i = 0; i < MOTION_COUNT; i++) {
        if (strcasecmp(sesame_motion_names[i], name) == 0) return i;
    }
    return -1;
}

/* pressingCheck in the original: a cheap "is this still what the
 * operator wants" probe between motion frames, used to break out of
 * WALK/TURN early. Here it's just "is g_current_motion still == me?". */
static bool pressing_check(int me, int frame_delay_ms)
{
    delayWithFace(frame_delay_ms);
    return g_current_motion == me;
}

/* ====== POSES ============================================================ */

static void runRestPose(void)
{
    for (int i = 0; i < SESAME_SERVO_COUNT; i++) setServoAngle(i, 90);
}

/* face arg from original kept for parity with the pose helpers that
 * call runStandPose(0) (don't trigger the face animation twice). */
static void runStandPose(int face)
{
    (void)face;
    setServoAngle(SERVO_R1, 135);
    setServoAngle(SERVO_R2, 45);
    setServoAngle(SERVO_L1, 45);
    setServoAngle(SERVO_L2, 135);
    setServoAngle(SERVO_R4, 0);
    setServoAngle(SERVO_R3, 180);
    setServoAngle(SERVO_L3, 0);
    setServoAngle(SERVO_L4, 180);
}

static void runWavePose(void)
{
    runStandPose(0);
    delayWithFace(200);
    setServoAngle(SERVO_R4, 80); setServoAngle(SERVO_L3, 180);
    setServoAngle(SERVO_L2, 90); setServoAngle(SERVO_R1, 100);
    delayWithFace(200);
    setServoAngle(SERVO_L3, 180);
    delayWithFace(300);
    for (int i = 0; i < 4; i++) {
        setServoAngle(SERVO_L3, 180); delayWithFace(300);
        setServoAngle(SERVO_L3, 100); delayWithFace(300);
    }
    runStandPose(1);
}

static void runDancePose(void)
{
    setServoAngle(SERVO_R1, 90); setServoAngle(SERVO_R2, 90);
    setServoAngle(SERVO_L1, 90); setServoAngle(SERVO_L2, 90);
    setServoAngle(SERVO_R4, 160); setServoAngle(SERVO_R3, 160);
    setServoAngle(SERVO_L3, 10);  setServoAngle(SERVO_L4, 10);
    delayWithFace(300);
    for (int i = 0; i < 5; i++) {
        setServoAngle(SERVO_R4, 115); setServoAngle(SERVO_R3, 115);
        setServoAngle(SERVO_L3, 10);  setServoAngle(SERVO_L4, 10);
        delayWithFace(300);
        setServoAngle(SERVO_R4, 160); setServoAngle(SERVO_R3, 160);
        setServoAngle(SERVO_L3, 65);  setServoAngle(SERVO_L4, 65);
        delayWithFace(300);
    }
    runStandPose(1);
}

static void runSwimPose(void)
{
    for (int i = 0; i < SESAME_SERVO_COUNT; i++) setServoAngle(i, 90);
    for (int i = 0; i < 4; i++) {
        setServoAngle(SERVO_R1, 135); setServoAngle(SERVO_R2, 45);
        setServoAngle(SERVO_L1, 45);  setServoAngle(SERVO_L2, 135);
        delayWithFace(400);
        setServoAngle(SERVO_R1, 90); setServoAngle(SERVO_R2, 90);
        setServoAngle(SERVO_L1, 90); setServoAngle(SERVO_L2, 90);
        delayWithFace(400);
    }
    runStandPose(1);
}

static void runPointPose(void)
{
    setServoAngle(SERVO_L2, 90);  setServoAngle(SERVO_R1, 135);
    setServoAngle(SERVO_R2, 100); setServoAngle(SERVO_L4, 180);
    setServoAngle(SERVO_L1, 25);  setServoAngle(SERVO_L3, 145);
    setServoAngle(SERVO_R4, 80);  setServoAngle(SERVO_R3, 170);
    delayWithFace(2000);
    runStandPose(1);
}

static void runPushupPose(void)
{
    runStandPose(0);
    delayWithFace(200);
    setServoAngle(SERVO_L1, 0);
    setServoAngle(SERVO_R1, 180);
    setServoAngle(SERVO_L3, 90);
    setServoAngle(SERVO_R3, 90);
    delayWithFace(500);
    for (int i = 0; i < 4; i++) {
        setServoAngle(SERVO_L3, 0);
        setServoAngle(SERVO_R3, 180);
        delayWithFace(600);
        setServoAngle(SERVO_L3, 90);
        setServoAngle(SERVO_R3, 90);
        delayWithFace(500);
    }
    runStandPose(1);
}

static void runBowPose(void)
{
    runStandPose(0);
    delayWithFace(200);
    setServoAngle(SERVO_L1, 0);
    setServoAngle(SERVO_R1, 180);
    setServoAngle(SERVO_L3, 0);
    setServoAngle(SERVO_R3, 180);
    setServoAngle(SERVO_L2, 180);
    setServoAngle(SERVO_R2, 0);
    setServoAngle(SERVO_R4, 0);
    setServoAngle(SERVO_L4, 180);
    delayWithFace(600);
    setServoAngle(SERVO_L3, 90);
    setServoAngle(SERVO_R3, 90);
    delayWithFace(3000);
    runStandPose(1);
}

static void runCutePose(void)
{
    runStandPose(0);
    delayWithFace(200);
    setServoAngle(SERVO_L2, 160);
    setServoAngle(SERVO_R2, 20);
    setServoAngle(SERVO_R4, 180);
    setServoAngle(SERVO_L4, 0);

    setServoAngle(SERVO_L1, 0);
    setServoAngle(SERVO_R1, 180);
    setServoAngle(SERVO_L3, 180);
    setServoAngle(SERVO_R3, 0);
    delayWithFace(200);
    for (int i = 0; i < 5; i++) {
        setServoAngle(SERVO_R4, 180);
        setServoAngle(SERVO_L4, 45);
        delayWithFace(300);
        setServoAngle(SERVO_R4, 135);
        setServoAngle(SERVO_L4, 0);
        delayWithFace(300);
    }
    runStandPose(1);
}

static void runFreakyPose(void)
{
    runStandPose(0);
    delayWithFace(200);
    setServoAngle(SERVO_L1, 0);
    setServoAngle(SERVO_R1, 180);
    setServoAngle(SERVO_L2, 180);
    setServoAngle(SERVO_R2, 0);
    setServoAngle(SERVO_R4, 90);
    setServoAngle(SERVO_R3, 0);
    delayWithFace(200);
    for (int i = 0; i < 3; i++) {
        setServoAngle(SERVO_R3, 25);
        delayWithFace(400);
        setServoAngle(SERVO_R3, 0);
        delayWithFace(400);
    }
    runStandPose(1);
}

static void runWormPose(void)
{
    runStandPose(0);
    delayWithFace(200);
    setServoAngle(SERVO_R1, 180); setServoAngle(SERVO_R2, 0);
    setServoAngle(SERVO_L1, 0);   setServoAngle(SERVO_L2, 180);
    setServoAngle(SERVO_R4, 90);  setServoAngle(SERVO_R3, 90);
    setServoAngle(SERVO_L3, 90);  setServoAngle(SERVO_L4, 90);
    delayWithFace(200);
    for (int i = 0; i < 5; i++) {
        setServoAngle(SERVO_R3, 45);  setServoAngle(SERVO_L3, 135);
        setServoAngle(SERVO_R4, 45);  setServoAngle(SERVO_L4, 135);
        delayWithFace(300);
        setServoAngle(SERVO_R3, 135); setServoAngle(SERVO_L3, 45);
        setServoAngle(SERVO_R4, 135); setServoAngle(SERVO_L4, 45);
        delayWithFace(300);
    }
    runStandPose(1);
}

static void runShakePose(void)
{
    runStandPose(0);
    delayWithFace(200);
    setServoAngle(SERVO_R1, 135); setServoAngle(SERVO_L1, 45);
    setServoAngle(SERVO_L3, 90);  setServoAngle(SERVO_R3, 90);
    setServoAngle(SERVO_L2, 90);  setServoAngle(SERVO_R2, 90);
    delayWithFace(200);
    for (int i = 0; i < 5; i++) {
        setServoAngle(SERVO_R4, 45); setServoAngle(SERVO_L4, 135);
        delayWithFace(300);
        setServoAngle(SERVO_R4, 0);  setServoAngle(SERVO_L4, 180);
        delayWithFace(300);
    }
    runStandPose(1);
}

static void runShrugPose(void)
{
    runStandPose(0);
    delayWithFace(200);
    setServoAngle(SERVO_R3, 90);  setServoAngle(SERVO_R4, 90);
    setServoAngle(SERVO_L3, 90);  setServoAngle(SERVO_L4, 90);
    delayWithFace(1000);
    setServoAngle(SERVO_R3, 0);   setServoAngle(SERVO_R4, 180);
    setServoAngle(SERVO_L3, 180); setServoAngle(SERVO_L4, 0);
    delayWithFace(1500);
    runStandPose(1);
}

static void runDeadPose(void)
{
    runStandPose(0);
    delayWithFace(200);
    setServoAngle(SERVO_R3, 90); setServoAngle(SERVO_R4, 90);
    setServoAngle(SERVO_L3, 90); setServoAngle(SERVO_L4, 90);
    /* Stock pose leaves the robot laying — no return to STAND. */
}

static void runCrabPose(void)
{
    runStandPose(0);
    delayWithFace(200);
    setServoAngle(SERVO_R1, 90); setServoAngle(SERVO_R2, 90);
    setServoAngle(SERVO_L1, 90); setServoAngle(SERVO_L2, 90);
    setServoAngle(SERVO_R4, 0);  setServoAngle(SERVO_R3, 180);
    setServoAngle(SERVO_L3, 45); setServoAngle(SERVO_L4, 135);
    for (int i = 0; i < 5; i++) {
        setServoAngle(SERVO_R4, 45);  setServoAngle(SERVO_R3, 135);
        setServoAngle(SERVO_L3, 0);   setServoAngle(SERVO_L4, 180);
        delayWithFace(300);
        setServoAngle(SERVO_R4, 0);   setServoAngle(SERVO_R3, 180);
        setServoAngle(SERVO_L3, 45);  setServoAngle(SERVO_L4, 135);
        delayWithFace(300);
    }
    runStandPose(1);
}

/* ====== GAITS ============================================================ */

static void runWalkPose(void)
{
    const int me = MOTION_WALK;
    const int fd = g_frame_delay_ms;

    if (!pressing_check(me, fd)) return;
    setServoAngle(SERVO_R3, 143); setServoAngle(SERVO_L4, 148);
    if (!pressing_check(me, fd)) return;

    while (g_current_motion == me) {
        setServoAngle(SERVO_R1, 170); setServoAngle(SERVO_L2, 106);
        setServoAngle(SERVO_L1, 78);  setServoAngle(SERVO_R2, 18);
        if (!pressing_check(me, fd)) return;

        setServoAngle(SERVO_R3, 171); setServoAngle(SERVO_L4, 176);
        setServoAngle(SERVO_L3, 38);  setServoAngle(SERVO_R4, 42);
        if (!pressing_check(me, fd)) return;

        setServoAngle(SERVO_L1, 10);  setServoAngle(SERVO_R2, 76);
        setServoAngle(SERVO_R1, 102); setServoAngle(SERVO_L2, 164);
        if (!pressing_check(me, fd)) return;

        setServoAngle(SERVO_L3, 10);  setServoAngle(SERVO_R4, 14);
        setServoAngle(SERVO_R3, 143); setServoAngle(SERVO_L4, 148);
        if (!pressing_check(me, fd)) return;
    }
    runStandPose(1);
}

static void runWalkBackward(void)
{
    const int me = MOTION_WALK_BACK;
    const int fd = g_frame_delay_ms;

    if (!pressing_check(me, fd)) return;
    setServoAngle(SERVO_R3, 143); setServoAngle(SERVO_L4, 148);
    if (!pressing_check(me, fd)) return;

    while (g_current_motion == me) {
        setServoAngle(SERVO_R1, 102); setServoAngle(SERVO_L2, 164);
        setServoAngle(SERVO_L1, 10);  setServoAngle(SERVO_R2, 76);
        if (!pressing_check(me, fd)) return;

        setServoAngle(SERVO_R3, 171); setServoAngle(SERVO_L4, 176);
        setServoAngle(SERVO_L3, 38);  setServoAngle(SERVO_R4, 42);
        if (!pressing_check(me, fd)) return;

        setServoAngle(SERVO_L1, 78);  setServoAngle(SERVO_R2, 18);
        setServoAngle(SERVO_R1, 170); setServoAngle(SERVO_L2, 106);
        if (!pressing_check(me, fd)) return;

        setServoAngle(SERVO_L3, 10);  setServoAngle(SERVO_R4, 14);
        setServoAngle(SERVO_R3, 143); setServoAngle(SERVO_L4, 148);
        if (!pressing_check(me, fd)) return;
    }
    runStandPose(1);
}

static void runTurnLeft(void)
{
    const int me = MOTION_TURN_LEFT;
    const int fd = g_frame_delay_ms;

    if (!pressing_check(me, fd)) return;
    setServoAngle(SERVO_R3, 143); setServoAngle(SERVO_L4, 148);
    if (!pressing_check(me, fd)) return;

    while (g_current_motion == me) {
        setServoAngle(SERVO_R1, 166); setServoAngle(SERVO_L2, 160);
        setServoAngle(SERVO_L1, 12);  setServoAngle(SERVO_R2, 18);
        if (!pressing_check(me, fd)) return;

        setServoAngle(SERVO_R3, 171); setServoAngle(SERVO_L4, 176);
        setServoAngle(SERVO_L3, 38);  setServoAngle(SERVO_R4, 42);
        if (!pressing_check(me, fd)) return;

        setServoAngle(SERVO_L1, 78);  setServoAngle(SERVO_R2, 76);
        setServoAngle(SERVO_R1, 102); setServoAngle(SERVO_L2, 106);
        if (!pressing_check(me, fd)) return;

        setServoAngle(SERVO_L3, 10);  setServoAngle(SERVO_R4, 14);
        setServoAngle(SERVO_R3, 143); setServoAngle(SERVO_L4, 148);
        if (!pressing_check(me, fd)) return;
    }
    runStandPose(1);
}

static void runTurnRight(void)
{
    const int me = MOTION_TURN_RIGHT;
    const int fd = g_frame_delay_ms;

    if (!pressing_check(me, fd)) return;
    setServoAngle(SERVO_R3, 143); setServoAngle(SERVO_L4, 148);
    if (!pressing_check(me, fd)) return;

    while (g_current_motion == me) {
        setServoAngle(SERVO_R1, 102); setServoAngle(SERVO_L2, 106);
        setServoAngle(SERVO_L1, 78);  setServoAngle(SERVO_R2, 76);
        if (!pressing_check(me, fd)) return;

        setServoAngle(SERVO_R3, 171); setServoAngle(SERVO_L4, 176);
        setServoAngle(SERVO_L3, 38);  setServoAngle(SERVO_R4, 42);
        if (!pressing_check(me, fd)) return;

        setServoAngle(SERVO_L1, 10);  setServoAngle(SERVO_R2, 18);
        setServoAngle(SERVO_R1, 170); setServoAngle(SERVO_L2, 164);
        if (!pressing_check(me, fd)) return;

        setServoAngle(SERVO_L3, 10);  setServoAngle(SERVO_R4, 14);
        setServoAngle(SERVO_R3, 143); setServoAngle(SERVO_L4, 148);
        if (!pressing_check(me, fd)) return;
    }
    runStandPose(1);
}

/* ====== DISPATCH ========================================================= */

void sesame_run_motion(int motion)
{
    switch (motion) {
    case MOTION_REST:       runRestPose();     break;
    case MOTION_STAND:      runStandPose(1);   break;
    case MOTION_WAVE:       runWavePose();     break;
    case MOTION_DANCE:      runDancePose();    break;
    case MOTION_SWIM:       runSwimPose();     break;
    case MOTION_POINT:      runPointPose();    break;
    case MOTION_PUSHUP:     runPushupPose();   break;
    case MOTION_BOW:        runBowPose();      break;
    case MOTION_CUTE:       runCutePose();     break;
    case MOTION_FREAKY:     runFreakyPose();   break;
    case MOTION_WORM:       runWormPose();     break;
    case MOTION_SHAKE:      runShakePose();    break;
    case MOTION_SHRUG:      runShrugPose();    break;
    case MOTION_DEAD:       runDeadPose();     break;
    case MOTION_CRAB:       runCrabPose();     break;
    case MOTION_WALK:       runWalkPose();     break;
    case MOTION_WALK_BACK:  runWalkBackward(); break;
    case MOTION_TURN_LEFT:  runTurnLeft();     break;
    case MOTION_TURN_RIGHT: runTurnRight();    break;
    default: break;
    }
}
