#include "joint_arm.h"
#include "motor_control.h"
#include <math.h>
#include <string.h>

#define PI_F            3.14159265f
#define TWO_PI_F        6.28318531f
#define DEG             (PI_F / 180.0f)
#define ARM_ID_MAX      8.0f    /* A, d-axis current that burns regen energy */
#define ARM_WN_MOVE     20.0f   /* rad/s */
#define ARM_WN_HOLD     30.0f
#define ARM_ZETA        0.9f
#define ARM_KP_MAX      150.0f  /* A/rad */
#define ARM_KD_MAX      12.0f   /* A/(rad/s): one encoder count (0.305 deg/s at 36:1) < 70 mA */
#ifndef ARM_KD_COUNT_A
#define ARM_KD_COUNT_A  0.07f   /* A per encoder count of the 2 ms speed window, any gear */
#endif
#define ARM_SLOW_WC     50.0f   /* rad/s: corner of the slow speed (the rest of Kd) */
/* Low gear, the rotor alone (in the gear backlash): the most Kp, Kd and the
 * raw-speed part of Kd may give it, as gain * KT / J_rotor. The UE9017 100-6
 * values (ARM_KP_MAX, ARM_KD_MAX, the count limit), quiet on the bench. */
#define ARM_ROTOR_KP_W  167.0f  /* rad/s: sqrt(Kp KT / J_rotor) */
#define ARM_ROTOR_KD_BW 2220.0f /* rad/s: Kd KT / J_rotor */
#define ARM_ROTOR_BW    410.0f  /* rad/s: Kd_raw KT / J_rotor */
#define ARM_PRELOAD_LO  1.0f    /* A of load on the gear: below, no slow damping */
#define ARM_PRELOAD_HI  2.0f    /* A: full slow damping */
#define ARM_QUIET_WC    100.0f  /* rad/s: holding still, the corrections are low-passed here */
#define ARM_QUIET_ERR   (1.0f * DEG)  /* beyond: pushed, full bandwidth again */
#define ARM_QUIET_OMEGA (5.0f * DEG)  /* (entered below half of both) */
#define ARM_HOLD_TI     0.5f    /* s: integral time of the lock while holding */
/* Care for the gear and the motor shaft, always on (no setting turns it
 * off): no reference accelerates faster than this, about a fifth of what
 * gravity does to the arm, or brakes more than a quarter harder (catching
 * up a stop begun late), so a move loads the shaft little more than holding
 * the weight still does. Over ARM_SOFT_STEPS (0.3 s) on top: the torque
 * swells and fades, it never steps. */
#define ARM_SOFT_ACC    (200.0f * DEG) /* rad/s^2 */
#define ARM_SOFT_SCALE  1073741824.0f  /* 2^30: the plan's steps as integers (their sum never drifts) */
#define ARM_MOVE_GIVE   3.0f    /* A: the most a move pushes over the model's current, at least (a jam) */
#define ARM_BRAKE_SLEW  150.0f  /* A/s: the STOP brake's current leaves that of the move this fast */
#define ARM_BRAKE_GAIN  1.3f    /* of the gravity amplitude, plus */
#define ARM_BRAKE_OVER  2.0f    /* A: the most it brakes with, */
#define ARM_BRAKE_RUN   (20.0f * DEG) /* unless the arm still gains this much speed (heavier than it knows) */
#define ARM_JERK_TIME   0.03f   /* s: the planner's own acceleration takes this long to change fully */
#define ARM_SNAP        (0.05f * DEG) /* rad: a stop this short of its target ends on it */
#define ARM_PASS_OMEGA  (3.0f * DEG)  /* rad/s: faster over the target is no stop there */
#define ARM_IN_PLACE    (1.5f * ARM_HOLD_DB)  /* arrived (low gear): what is left is not visible */
#define ARM_HOLD_TI_IN  0.1f    /* s: from the reference's end to arrival (pulls through the gear's stiction) */
#define ARM_HOLD_DB     (0.1f * DEG) /* no integration inside: rests there (0.05 deg hunted at 1 Hz on stiction) */
#define ARM_LOCK_FREE   1.5f    /* A of lock a hold may keep for good (friction), */
#define ARM_LOCK_FREE_G 0.25f   /* plus this much of the gravity amplitude (model error, learned drift) */
#define ARM_LOCK_STEPS  ((uint16_t)(3.0f * (float)ARM_RATE_HZ)) /* more, this long, not back: an obstacle */
#define ARM_LOCK_SPENT_ERR (0.5f * DEG) /* then Kp e + lock is capped at free + Kp times this */
#define ARM_V0_TAU      0.2f    /* s: the idle bus follows the supply while the arm is still */
#define ARM_LEARN_ID_MAX 0.5f   /* A of Id beyond which the online learning takes no samples */
/* rad/s^2: the learning samples below this, not at constant speed alone.
 * Averaged over 0.3 s, a move of 90 deg at 120 deg/s has no constant speed:
 * it taught nothing. learn_update takes out what goes with the
 * acceleration (the inertia's error). */
#define ARM_LEARN_ACC   (0.75f * ARM_SOFT_ACC)
#define ARM_KP_MIN      8.0f
#define ARM_KD_MIN      0.8f
#define ARM_FRICTION_V  (2.0f * DEG)
#define ARM_LAG_FREEZE  (3.0f * DEG)
#define ARM_LAG_STOP    (5.0f * DEG)
#define ARM_LAG_FAULT   (15.0f * DEG)
#define ARM_LAG_FAULT_STEPS     600U   /* 300 ms */
#define ARM_OVERSPEED_MARGIN    (60.0f * DEG)
#define ARM_OVERSPEED_STEPS     100U   /* 50 ms */
#define ARM_STILL_OMEGA         (2.0f * DEG)
#define ARM_STILL_STEPS         60U    /* 30 ms */
#define ARM_STILL_COUNTS        3.0f   /* encoder counts it may move in them, */
#define ARM_STILL_DRIFT         (0.01f * DEG) /* or this (fine counts of a high gear) */
#define ARM_ARRIVAL_TIMEOUT     600U   /* 300 ms after the reference stops */
#define ARM_CAL_SPEED           (60.0f * DEG)
#define ARM_CAL_RETURN_SPEED    (90.0f * DEG)
#define ARM_CAL_SETTLE_STEPS    800U   /* 400 ms */
#define ARM_CAL_MIN_SAMPLES     2000U  /* per direction */
#define ARM_CAL_FRICTION_MARGIN 0.3f   /* A, friction allowance before the fit */
#define ARM_KT_EFFICIENCY       0.85f  /* nominal gear efficiency before calibration */
#define ARM_BRAKE_KB_MIN        6.0f   /* A/(rad/s) */
#define ARM_BRAKE_STILL_STEPS   1000U  /* 500 ms */
#define ARM_BRAKE_MAX_STEPS     60000U /* 30 s */
#define ARM_SAVE_MOVES          10U
#define ARM_REGEN_BUS_MARGIN    0.3f   /* V above the idle bus before more d-axis burn */
#define ARM_REGEN_CRUISE        0.7f   /* descent speed share of the burn limit */
#define ARM_DUMP_DOUBT_V        2.0f   /* V above the idle bus: the dump load does not take what it is handed */
#define ARM_DUMP_DOUBT_STEPS    3U     /* 1.5 ms */
#define ARM_DUMP_FLAT_V         1.0f   /* V above the idle bus: still flat */
#define ARM_DUMP_SEEN_W         5.0f   /* W of regen handed to it, at least, */
#define ARM_DUMP_SEEN_S         0.1f   /* for this long with the bus flat: it is there */
#define ARM_ID_FALL             2.0f   /* A/s: the bus loop's Id fades this fast moving, */
#define ARM_ID_FALL_QUIET       40.0f  /* and this fast once the arm is still */
#define ARM_DEC_DOWN_MIN        (50.0f * DEG)
/* Backlash measurement (ARMBL) */
#define ARM_BL_SPEED      (1.0f * DEG)  /* rad/s at the output, each stroke */
#define ARM_BL_SETTLE     2000U         /* steps (1 s) at rest before the first stroke */
#define ARM_BL_DECIM      40U           /* steps per 20 ms mean (when to turn) */
#define ARM_BL_DX         (0.025f * DEG) /* stored samples: one per this much rotor travel */
#define ARM_BL_KP_GAIN    0.5f          /* of the hold Kp (the hold Kd in full) */
#define ARM_BL_SPAN       (25.0f * DEG) /* a stroke this long found no tooth flank */
#define ARM_BL_MID        (0.3f * DEG)  /* the friction: the current within this of the bottom */
#define ARM_BL_TURN_RUN   (0.25f * DEG) /* turn after this much travel over the turning current (not a knock) */
#define ARM_BL_NEAR       (2.0f * DEG)  /* farther from the bottom: go there first */
#define ARM_BL_G_MIN      2.0f          /* A of gravity amplitude, at least */
#define ARM_BL_LIFT_DEG   2.5f          /* each stroke lifts the load about this far past the flank */
#define ARM_BL_LIFT_MIN   0.3f          /* A */
#define ARM_BL_LIFT_MAX   1.0f          /* A */
#define ARM_BL_WARMUP     2U            /* strokes before the first pair: seek, then a first full one */
#define ARM_BL_FREE_GUESS 0.4f          /* A: the rotor's own friction, until measured */
#define ARM_BL_OUTER      0.5f          /* of each side's largest mean: the line starts there */
#define ARM_BL_EDGE       (0.4f * DEG)  /* left out next to each turn (the rotor sticks there a while) */
#define ARM_BL_THR_DEG    0.6f          /* a mean over G sin(this) is on a flank, */
#define ARM_BL_THR_MIN    0.08f         /* A, within these */
#define ARM_BL_THR_MAX    0.3f
#define ARM_BL_OVERLAP    (0.5f * DEG)  /* a pair shares at least this much */
#define ARM_BL_FIT_MIN    10.0f         /* points on each flank line */
#define ARM_BL_SLOPE_LO   0.6f          /* the line's slope is the load's, G: within these */
#define ARM_BL_SLOPE_HI   1.6f
#define ARM_BL_WORK       4U            /* analysis samples per step (48 overran the 50 us ISR on the bench) */
#define ARM_BL_MIN_VALID  4U            /* clean pairs for a result */
#define ARM_BL_FAST       (30.0f * DEG) /* rad/s: faster is a runaway */

/* ------------------------------------------------------------ math */

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static float signf(float x) { return x > 0.0f ? 1.0f : (x < 0.0f ? -1.0f : 0.0f); }

/* The bottom nearest phi (a whole turn, within the move limit): a
 * backlash measurement never swings the load round to 0 first. */
static float nearest_bottom(float phi)
{
    float limit = (float)(ARM_TARGET_LIMIT_MDEG / 360000L);
    return clampf(roundf(phi / TWO_PI_F), -limit, limit) * TWO_PI_F;
}

static float wrap_pi(float x)
{
    float turns = x / TWO_PI_F;
    int32_t n = (int32_t)(turns + (turns >= 0.0f ? 0.5f : -0.5f));
    return x - (float)n * TWO_PI_F;
}

/* |error| < 4e-6 over the full circle; cheap enough for the 2 kHz ISR. */
static float fsin(float x)
{
    x = wrap_pi(x);
    if (x > 0.5f * PI_F) { x = PI_F - x; }
    else if (x < -0.5f * PI_F) { x = -PI_F - x; }
    float x2 = x * x;
    return x * (1.0f + x2 * (-1.0f / 6.0f + x2 * (1.0f / 120.0f +
        x2 * (-1.0f / 5040.0f + x2 * (1.0f / 362880.0f)))));
}
static float fcos(float x) { return fsin(x + 0.5f * PI_F); }

static int32_t to_mdeg(float rad)
{
    float v = rad * (180000.0f / PI_F);
    if (v > 2.0e9f) { v = 2.0e9f; }
    if (v < -2.0e9f) { v = -2.0e9f; }
    return (int32_t)(v + (v >= 0.0f ? 0.5f : -0.5f));
}

/* ------------------------------------------------------------ model */

static float load_moment(int32_t grams, int32_t millimeters)
{
    return ARM_BEAM_MASS_KG * ARM_BEAM_COM_M +
        ((float)grams / 1000.0f) * ((float)millimeters / 1000.0f);
}

static float load_inertia(const arm_t *a, int32_t grams, int32_t millimeters)
{
    float m = (float)grams / 1000.0f, d = (float)millimeters / 1000.0f;
    float gear = (float)a->motor.gear;
    return ARM_BEAM_J_KGM2 + m * d * d + a->motor.rotor_j * gear * gear;
}

static float datasheet_kt(const arm_t *a) { return a->motor.kt_motor * (float)a->motor.gear; }

/* A: the |Id, Iq| ceiling: ARMCFG's, at most the motor's (arm_motor_t.i_max;
 * motor_control's soft trip sits 5 A above it). */
static float i_limit(const arm_t *a, const arm_config_t *c)
{
    float i = (float)c->cur / 1000.0f;
    return a->motor.i_max > 0.0f && i > a->motor.i_max ? a->motor.i_max : i;
}

/* The dump load (ARMCFG dump, a resistor or bulb on the supply). It is
 * handed regen at once (the windings burn less), but the speed limits count
 * on it only once the bus has stayed flat while it took some: until then the
 * arm moves as if there were none. Counted on blindly, a load that is not
 * there (unplugged, smaller) let a descent from the top gain more speed than
 * the windings alone could ever take back: the bus rose only when the
 * braking began, too late, and the arm ran away. Seen again each start of
 * arm control and for each new value. A bus that rises while it is handed
 * regen: not there, handed nothing more (until then). */
static float dump_hand_w(const arm_t *a) { return a->dump_doubt ? 0.0f : (float)a->live.dump; }
static float dump_plan_w(const arm_t *a) { return a->dump_ok_plan ? (float)a->live.dump : 0.0f; }
static void dump_reset(arm_t *a)
{
    a->dump_ok = a->dump_ok_plan = a->dump_doubt = false;
    a->bus_high_steps = 0U;
    a->dump_seen = 0.0f;
}
/* live = config (a move starts); a new dump value is seen anew. */
static void take_config(arm_t *a)
{
    if (a->config.dump != a->live.dump) { dump_reset(a); }
    a->live = a->config;
}

float joint_arm_current_limit(const arm_t *a) { return i_limit(a, &a->live); }
void joint_arm_set_current_max(arm_t *a, float amps) { if (!a->running) { a->motor.i_max = amps; } }

static float set_kt(const arm_set_t *s)
{
    float g = sqrtf(s->base.gs * s->base.gs + s->base.gc * s->base.gc);
    return g > 1e-3f ? ARM_GRAVITY * load_moment(s->load_g, s->load_mm) / g : 0.0f;
}

static float gravity_amplitude(const arm_model_t *m)
{
    return sqrtf(m->gs * m->gs + m->gc * m->gc);
}

/* One encoder count in the 2 ms speed window is 6x coarser at the output
 * of a 6:1 gear than of a 36:1 gear. The damping on the raw speed must keep
 * that count below 70 mA, or the motor rattles in the gear backlash (inside
 * it the rotor alone is ~70x lighter than the arm, and a high Kd on it
 * oscillates against the speed window's delay): 12 A/(rad/s) at 36:1, about
 * 2.2 at 6:1 (less on a light rotor, kd_limit). The rest of Kd acts on the speed low-passed at 50 rad/s: full
 * damping of the arm's own swing (~17 rad/s), but a spring at the rotor's
 * own frequency. That is fine while the gear is pressed to one side (the
 * rotor moves with the arm), but inside the backlash the rotor alone rings
 * on it (46 Hz on the UE9017 100-6, held at the bottom). So the slow part
 * fades out below 2 A of load on the gear (gravity + inertia + friction):
 * near the bottom and the top, at rest. */
static float count_omega(const arm_t *a)
{
    float gear = a->motor.gear ? (float)a->motor.gear : 36.0f;
    return TWO_PI_F / (16384.0f * gear * 0.002f);
}

/* A of the rotor alone per output rad/s^2 (J_rotor / KT); 0: unknown. */
static float rotor_ja(const arm_t *a)
{
    float kt = datasheet_kt(a), gear = (float)a->motor.gear;
    return kt > 0.0f ? a->motor.rotor_j * gear * gear / kt : 0.0f;
}

/* Low gear: hanging at the bottom the gear carries no load, and the rotor
 * moves alone in the backlash, on Kp and Kd alone. With ~1.5 ms of loop
 * delay it must get no more than the UE9017 100-6 rotor does (ARM_ROTOR_*).
 * The UE6815 86-6 rotor is 3.3x lighter per A. With the 100-6 gains it
 * rang at 85-110 Hz, +-10 A, through the whole calibration; with only the
 * raw damping cut, at 50 Hz, +-10 A, until the overspeed trip, the rotor
 * swinging +-5 deg at the output in ~10 deg of free play while the arm
 * stayed (bench, J-Link; both reproduced in test_light_rotor_soft_gear).
 * So its gains are 3.3x lower: Kp 46 A/rad, Kd 3.6 and 0.67 A/(rad/s) on
 * the raw speed. The 100-6 is unchanged. A high gear (36:1) is exempt on
 * purpose: its raw Kd stays 12 (the rule would give the 86-36 4), quiet on
 * the bench with heavy loads. */
static float kp_max(const arm_t *a)
{
    float k = rotor_ja(a) * ARM_ROTOR_KP_W * ARM_ROTOR_KP_W;
    return k > 0.0f && k < ARM_KP_MAX ? (k > ARM_KP_MIN ? k : ARM_KP_MIN) : ARM_KP_MAX;
}

static float kd_max(const arm_t *a)
{
    float k = rotor_ja(a) * ARM_ROTOR_KD_BW;
    return k > 0.0f && k < ARM_KD_MAX ? (k > ARM_KD_MIN ? k : ARM_KD_MIN) : ARM_KD_MAX;
}

static float kd_limit(const arm_t *a)
{
    float k = ARM_KD_COUNT_A / count_omega(a);
    if (k >= ARM_KD_MAX) { return ARM_KD_MAX; }
    float r = rotor_ja(a) * ARM_ROTOR_BW, top = kd_max(a);
    if (r > 0.0f && r < k) { k = r; }
    return k < top ? k : top;
}

/* "Still" must ride out a single-count flicker: 1.83 deg/s at 6:1. */
static float still_omega(const arm_t *a, float floor)
{
    float c = 1.5f * count_omega(a);
    return c > floor ? c : floor;
}

static void gains(const arm_t *a, bool hold, float *kp, float *kd)
{
    float wn = hold ? ARM_WN_HOLD : ARM_WN_MOVE;
    float j = a->model.j > 1e-4f ? a->model.j : 1e-4f;
    *kp = clampf(j * wn * wn, ARM_KP_MIN, kp_max(a));
    *kd = clampf(j * 2.0f * ARM_ZETA * wn, ARM_KD_MIN, kd_max(a));
}

static void slow_speed(arm_t *a)
{
    a->omega_slow += (a->omega - a->omega_slow) * (ARM_SLOW_WC * ARM_DT);
}

/* How far the gear is pressed to one side by load_a (0..1); always 0 for a
 * gear that takes the full Kd on the raw speed (36:1). */
static float gear_share(const arm_t *a, float kd, float load_a)
{
    if (kd_limit(a) >= kd) { return 0.0f; }
    return clampf((fabsf(load_a) - ARM_PRELOAD_LO) / (ARM_PRELOAD_HI - ARM_PRELOAD_LO), 0.0f, 1.0f);
}

/* -Kd * speed, split between the raw and the slow speed (kd_limit); the
 * slow part only as far as the gear carries load_a. */
static float damping_raw(const arm_t *a, float kd, float v_ref)
{
    float kd_raw = kd_limit(a);
    return (kd_raw < kd ? kd_raw : kd) * (v_ref - a->omega);
}

static float damping_slow(const arm_t *a, float kd, float v_ref, float load_a)
{
    float kd_raw = kd_limit(a);
    if (kd_raw >= kd) { return 0.0f; }
    return gear_share(a, kd, load_a) * (kd - kd_raw) * (v_ref - a->omega_slow);
}

static float damping(const arm_t *a, float kd, float v_ref, float load_a)
{
    return damping_raw(a, kd, v_ref) + damping_slow(a, kd, v_ref, load_a);
}

static bool same_load(const arm_set_t *s, int32_t grams, int32_t millimeters)
{
    return s->flags != 0U && s->load_g == grams && s->load_mm == millimeters;
}

/* Calibrated set with the most moves: the reference for a predicted load. */
static int reference_set(const arm_t *a)
{
    int best = -1;
    for (int i = 0; i < (int)ARM_SET_COUNT; ++i) {
        if ((a->sets[i].flags & ARM_SET_CALIBRATED) && set_kt(&a->sets[i]) > 0.0f &&
            (best < 0 || a->sets[i].moves > a->sets[best].moves)) { best = i; }
    }
    return best;
}

/* Empty slot, else the least used predicted set; a calibration may also
 * replace the least used calibrated set. -1: nothing may be replaced. */
static int free_slot(const arm_t *a, int keep, bool replace_calibrated)
{
    int pick = -1;
    for (int i = 0; i < (int)ARM_SET_COUNT; ++i) {
        if (a->sets[i].flags == 0U) { return i; }
    }
    for (int pass = 0; pass < (replace_calibrated ? 2 : 1) && pick < 0; ++pass) {
        for (int i = 0; i < (int)ARM_SET_COUNT; ++i) {
            if (i == keep || (pass == 0 && (a->sets[i].flags & ARM_SET_CALIBRATED))) { continue; }
            if (pick < 0 || a->sets[i].moves < a->sets[pick].moves) { pick = i; }
        }
    }
    return pick < 0 && replace_calibrated ? 0 : pick;
}

static void select_set(arm_t *a)
{
    a->active = -1;
    a->model_ready = false;
    for (int i = 0; i < (int)ARM_SET_COUNT; ++i) {
        if (same_load(&a->sets[i], a->load_g, a->load_mm)) {
            a->active = (int8_t)i;
            a->model = a->sets[i].model;
            a->model_ready = true;
            return;
        }
    }
    int ref = reference_set(a);
    if (ref < 0) { return; }
    float kt = set_kt(&a->sets[ref]);
    arm_model_t m = a->sets[ref].model;
    m.gs = ARM_GRAVITY * load_moment(a->load_g, a->load_mm) / kt;
    m.gc = 0.0f;
    m.j = load_inertia(a, a->load_g, a->load_mm) / kt;
    a->model = m;
    a->model_ready = true;
    int slot = free_slot(a, ref, false);
    if (slot < 0) { return; } /* all sets calibrated: predict, do not store */
    a->sets[slot] = (arm_set_t){a->load_g, a->load_mm, m, m, 0U, ARM_SET_PREDICTED};
    a->active = (int8_t)slot;
    a->model_ready = true;
}

static bool arm_ok(const arm_t *a) { return a->model_ready && a->zero_valid && a->motor.gear; }

static float angle_of(const arm_t *a, int64_t counts)
{
    int64_t d = counts - a->down_counts;
    if (d > 100000000LL) { d = 100000000LL; }
    if (d < -100000000LL) { d = -100000000LL; }
    return (float)d / a->counts_per_rad;
}

/* ------------------------------------------------------------ public setup */

void joint_arm_init(arm_t *a)
{
    memset(a, 0, sizeof(*a));
    a->config = a->live = (arm_config_t)ARM_CONFIG_DEFAULT;
    a->active = -1;
    a->bl.result_mdeg = a->bl.spread_mdeg = -1;
}

void joint_arm_set_motor(arm_t *a, const arm_motor_t *motor)
{
    if (a->running || a->braking) { return; }
    if (a->stored_motor && a->stored_motor != motor->type) {
        memset(a->sets, 0, sizeof(a->sets));
        a->zero_valid = a->zero_stored = false;
    }
    a->stored_motor = motor->type;
    a->motor = *motor;
    a->counts_per_rad = 16384.0f * (float)motor->gear / TWO_PI_F;
    if (a->state == ARM_CAL_FAILED) { a->state = ARM_OFF; }
    select_set(a);
}

bool joint_arm_set_load(arm_t *a, int32_t grams, int32_t millimeters)
{
    if (a->running || grams < 0 || grams > ARM_LOAD_G_MAX ||
        millimeters < 0 || millimeters > ARM_LOAD_MM_MAX) { return false; }
    a->load_g = grams;
    a->load_mm = millimeters;
    if (a->motor.gear) { select_set(a); }
    a->save_pending = true;
    return true;
}

bool joint_arm_set_config(arm_t *a, const arm_config_t *config)
{
    if (!arm_config_valid(config) || (a->running && a->state == ARM_CALIBRATING)) { return false; }
    a->config = *config;
    if (!a->running) { take_config(a); } /* else from the next move on */
    a->save_pending = true;
    return true;
}

void joint_arm_forget(arm_t *a)
{
    if (a->active < 0) { return; }
    arm_set_t *s = &a->sets[a->active];
    s->model = s->base;
    s->moves = 0U;
    if (!a->running || a->state != ARM_CALIBRATING) { a->model = s->model; }
    a->save_pending = true;
}

void joint_arm_observe(arm_t *a, int64_t position_counts, float omega)
{
    if (a->running || !a->motor.gear) { return; }
    a->phi = angle_of(a, position_counts);
    a->omega = omega;
}

void joint_arm_invalidate_zero(arm_t *a)
{
    if (a->zero_valid || a->zero_stored) { a->save_pending = true; }
    a->zero_valid = a->zero_stored = false;
}

void joint_arm_restore_zero(arm_t *a, bool position_restored)
{
    a->zero_valid = a->zero_stored && position_restored;
}

void joint_arm_report(const arm_t *a, arm_report_t *r)
{
    r->load_g = a->load_g;
    r->load_mm = a->load_mm;
    r->model = a->model;
    r->model_ready = a->model_ready;
    r->kt = joint_arm_kt(a);
    r->down_counts = a->down_counts;
    r->zero_valid = a->zero_valid;
    r->config = a->config;
    r->i_max = a->motor.i_max > 0.0f ? a->motor.i_max : (float)ARM_CUR_LIMIT_MA / 1000.0f;
}

float joint_arm_kt(const arm_t *a)
{
    return a->active >= 0 && (a->sets[a->active].flags & ARM_SET_CALIBRATED) ?
        set_kt(&a->sets[a->active]) : 0.0f;
}

int32_t joint_arm_angle_mdeg(const arm_t *a, int64_t counts)
{
    if (!a->zero_valid || !a->motor.gear) { return 0; }
    int64_t span = 16384LL * a->motor.gear;
    int64_t d = (counts - a->down_counts) * 360000LL;
    d = d >= 0 ? (d + span / 2) / span : -((-d + span / 2) / span);
    return d > 2000000000LL ? 2000000000 : (d < -2000000000LL ? -2000000000 : (int32_t)d);
}

/* ------------------------------------------------------------ requests */

/* Worst |Ig| along [from, to] for Ig = G sin(phi + e). */
static float worst_gravity(const arm_model_t *m, float from, float to)
{
    float g = gravity_amplitude(m);
    float e = atan2f(m->gc, m->gs);
    float lo = (from < to ? from : to) + e, hi = (from < to ? to : from) + e;
    /* A peak of |sin| sits at pi/2 + k pi. */
    float k = ceilf((lo - 0.5f * PI_F) / PI_F);
    if (0.5f * PI_F + k * PI_F <= hi) { return g; }
    float s1 = fabsf(sinf(lo)), s2 = fabsf(sinf(hi));
    return g * (s1 > s2 ? s1 : s2);
}

/* A move from..to leaves room for ARM_SOFT_ACC at the worst angle. */
static bool model_fits(const arm_model_t *m, float current, float from, float to)
{
    float available = current - worst_gravity(m, from, to) - (m->fp > m->fn ? m->fp : m->fn);
    return available > 0.0f && available / (m->j > 1e-4f ? m->j : 1e-4f) >= ARM_SOFT_ACC;
}

/* The calibration decides, with 15 % to spare; what was learned since has to
 * fit the limit itself: 2 % more gravity learned on the way up refused the
 * way back down. */
static bool move_fits(const arm_t *a, float from, float to)
{
    float limit = i_limit(a, &a->config);
    const arm_model_t *base = a->active >= 0 ? &a->sets[a->active].base : &a->model;
    return model_fits(base, 0.85f * limit, from, to) && model_fits(&a->model, limit, from, to);
}

int joint_arm_request(arm_t *a, arm_request_t request, int32_t target_mdeg)
{
    if (!a->motor.gear) { return ARM_ERR_NOT_CAL; }
    if (a->stop_wanted) { return ARM_ERR_BUSY; } /* a failed calibration is being lowered */
    if (a->running && a->state == ARM_CALIBRATING && request != ARM_REQ_CAL) { return ARM_ERR_BUSY; }
    if (request == ARM_REQ_CAL) {
        /* The legs pass horizontal at constant speed: gravity plus friction
         * must fit the current limit, or the arm stalls under the load. */
        float g = a->model_ready ? gravity_amplitude(&a->model) :
            ARM_GRAVITY * load_moment(a->load_g, a->load_mm) / (datasheet_kt(a) * ARM_KT_EFFICIENCY);
        if (g + ARM_CAL_FRICTION_MARGIN > 0.85f * i_limit(a, &a->config)) { return ARM_ERR_CURRENT; }
        a->cal_from_rest = !a->running && !a->braking;
        a->request = request;
        return ARM_OK;
    }
    if (request == ARM_REQ_SWING) { return ARM_ERR_RANGE; } /* joint_arm_swing */
    if (!arm_ok(a)) { return ARM_ERR_NOT_CAL; }
    if (request == ARM_REQ_BACKLASH) {
        /* Past the flank the load must take a clear current to lift. */
        if (gravity_amplitude(&a->model) < ARM_BL_G_MIN) { return ARM_ERR_LOAD; }
        float from = a->running ? a->p_ref : a->phi;
        if (!move_fits(a, from, nearest_bottom(from))) { return ARM_ERR_CURRENT; }
    }
    if (request == ARM_REQ_MOVE) {
        if (target_mdeg < -ARM_TARGET_LIMIT_MDEG || target_mdeg > ARM_TARGET_LIMIT_MDEG) {
            return ARM_ERR_RANGE;
        }
        float target = (float)target_mdeg * (PI_F / 180000.0f);
        if (!move_fits(a, a->running ? a->p_ref : a->phi, target)) { return ARM_ERR_CURRENT; }
        a->request_target = target;
    }
    a->request = request;
    return ARM_OK;
}

int joint_arm_swing(arm_t *a, int32_t a_mdeg, int32_t b_mdeg)
{
    if (!a->motor.gear) { return ARM_ERR_NOT_CAL; }
    if (a->stop_wanted || (a->running && a->state == ARM_CALIBRATING)) { return ARM_ERR_BUSY; }
    if (!arm_ok(a)) { return ARM_ERR_NOT_CAL; }
    if (a_mdeg < -ARM_TARGET_LIMIT_MDEG || a_mdeg > ARM_TARGET_LIMIT_MDEG ||
        b_mdeg < -ARM_TARGET_LIMIT_MDEG || b_mdeg > ARM_TARGET_LIMIT_MDEG ||
        (a_mdeg > b_mdeg ? a_mdeg - b_mdeg : b_mdeg - a_mdeg) < 1000) { return ARM_ERR_RANGE; }
    float ta = (float)a_mdeg * (PI_F / 180000.0f), tb = (float)b_mdeg * (PI_F / 180000.0f);
    if (!move_fits(a, a->running ? a->p_ref : a->phi, ta) || !move_fits(a, ta, tb)) { return ARM_ERR_CURRENT; }
    a->request_target = ta;
    a->request_target_b = tb;
    a->request = ARM_REQ_SWING;
    return ARM_OK;
}

static void reference_reset(arm_t *a, float p);

/* What the log entry and the learning of the move collect. */
static void clear_record(arm_t *a)
{
    a->move_start = a->phi;
    a->peak_omega = 0.0f;
    memset(a->learn_rx, 0, sizeof(a->learn_rx));
    memset(a->learn_xx, 0, sizeof(a->learn_xx));
    memset(a->learn_xa, 0, sizeof(a->learn_xa));
    a->learn_n = 0U;
}

static void start_move(arm_t *a, float target)
{
    if (a->state != ARM_MOVING || !a->traj_active) {
        /* From standstill: start the reference at the arm, no error step. */
        if (!a->traj_active) { reference_reset(a, a->phi); }
        clear_record(a);
    }
    a->target = target;
    a->stopping = false;
    a->move_dir = signf(target - a->p_ref);
    a->overshoot = 0.0f;
    a->traj_active = a->plan_active = true;
    a->arrived = false;
    a->still_steps = 0U;
    a->lag_steps = 0U;
}

static void begin_calibration(arm_t *a, const arm_input_t *in)
{
    /* The arm hangs at rest when the bridge starts: take that as down. A
     * stored zero is not trusted then: after a repair or a remount (the
     * rotor turned with the gear apart, the arm went back on another way)
     * it can be anywhere, and the sweep's gravity feed-forward pulled the
     * wrong way (2026-12-14, UE9017 100-36 with 15 lb: 174 deg off, a stall
     * at 14.5 A). The fit finds the true bottom from the sweep either way.
     * Started with the bridge on (the arm holding, or SPEED / POSITION
     * running; motor_control_arm_request clears the flag) the arm may stand
     * anywhere: the stored zero stays. */
    if (!a->zero_valid || a->cal_from_rest) {
        a->down_counts = in->position_counts;
        a->phi = 0.0f;
    }
    a->cal_from_rest = false;
    float kt = datasheet_kt(a) * ARM_KT_EFFICIENCY;
    a->cal_gnom = ARM_GRAVITY * load_moment(a->load_g, a->load_mm) / kt;
    a->cal_jnom = load_inertia(a, a->load_g, a->load_mm) / kt;
    if (!a->model_ready) { a->model = (arm_model_t){a->cal_gnom, 0.0f, 0.0f, 0.0f, 0.0f, a->cal_jnom}; }
    a->state = ARM_CALIBRATING;
    a->fail = ARM_FAIL_NONE;
    a->stop_wanted = false;
    take_config(a);
    a->progress = 0U;
    a->cal_phase = 0U;
    a->cal_since = a->steps;
    a->cal_start = a->phi;
    reference_reset(a, a->phi);
    a->target = a->phi;
    a->arrived = true;
    memset(a->ata, 0, sizeof(a->ata));
    memset(a->atb, 0, sizeof(a->atb));
    a->cal_npos = a->cal_nneg = a->cal_clipped = 0U;
    a->lag_steps = a->fast_steps = 0U;
}

static void record_arrival(arm_t *a);
static void learn_update(arm_t *a);
static void bl_clear_result(arm_bl_t *b);
static void begin_backlash(arm_t *a);

static void apply_request(arm_t *a, const arm_input_t *in)
{
    arm_request_t r = a->request;
    a->request = ARM_REQ_NONE;
    a->swinging = false;
    /* Any command ends a backlash measurement (and one still waiting). */
    if (a->state == ARM_BACKLASH || a->bl.pending) {
        a->bl.fail = ARM_BL_FAIL_ABORT;
        a->bl.pending = false;
        if (a->state == ARM_BACKLASH) {
            /* the probe has no trajectory: hold from here */
            a->state = ARM_HOLDING;
            a->target = a->phi;
            reference_reset(a, a->phi);
            a->arrived = true;
        }
    }
    /* Still arriving (low gear, not in place yet): that move is done; keep
     * its log entry and what it taught before the next one starts. */
    if (a->state == ARM_HOLDING && !a->arrived && !a->traj_active) {
        a->arrived = true;
        record_arrival(a);
        learn_update(a);
    }
    if (r == ARM_REQ_BACKLASH) {
        bl_clear_result(&a->bl);
        a->bl.home = nearest_bottom(a->phi);
        if (a->state == ARM_HOLDING && !a->traj_active && fabsf(a->phi - a->bl.home) <= ARM_BL_NEAR) {
            begin_backlash(a);
        } else {
            take_config(a);
            start_move(a, a->bl.home);
            a->state = ARM_MOVING;
            a->bl.pending = true;
        }
    } else if (r == ARM_REQ_CAL) {
        begin_calibration(a, in);
    } else if (r == ARM_REQ_MOVE || r == ARM_REQ_SWING) {
        take_config(a);
        a->swinging = r == ARM_REQ_SWING;
        a->swing_a = a->request_target;
        a->swing_b = a->request_target_b;
        start_move(a, a->request_target);
        a->state = ARM_MOVING;
    } else if (r == ARM_REQ_HOLD) {
        if (a->traj_active) {
            /* Brake the plan from where it is with the deceleration it
             * really uses (soft, descent and regeneration limits), then
             * hold there. */
            float dec = a->dec_brake > 0.0f ? a->dec_brake : (float)a->live.dec * DEG;
            start_move(a, a->plan_p + a->plan_v * fabsf(a->plan_v) / (2.0f * dec));
            a->state = ARM_MOVING;
        } else {
            /* Hold here. A lock built against a push would throw the arm
             * back to the old place once the push ends: drop it. */
            if (fabsf(a->p_ref - a->phi) > ARM_HOLD_DB) { a->i_hold = 0.0f; }
            a->lock_steps = 0U;
            a->target = a->phi;
            reference_reset(a, a->phi);
            a->state = ARM_HOLDING;
            a->arrived = true;
        }
    }
}

/* ------------------------------------------------------------ enter / leave */

void joint_arm_enter(arm_t *a, const arm_input_t *in)
{
    a->running = true;
    a->braking = false;
    a->phi = angle_of(a, in->position_counts);
    a->omega = a->omega_slow = in->omega;
    a->v_ref_slow = 0.0f;
    a->ipd_out = a->quiet = a->i_hold = 0.0f;
    a->quiet_on = false;
    a->lock_steps = 0U;
    a->target = a->phi;
    reference_reset(a, a->phi);
    a->arrived = true;
    a->lag_steps = a->fast_steps = 0U;
    a->v0 = in->bus_v;
    a->id_volt = 0.0f;
    dump_reset(a);
    a->stop_wanted = false;
    a->swinging = false;
    a->live = a->config;
    if (a->model_ready) { a->model = a->active >= 0 ? a->sets[a->active].model : a->model; }
    a->state = arm_ok(a) ? ARM_HOLDING : ARM_OFF;
}

void joint_arm_leave(arm_t *a, bool aborted)
{
    if (a->state == ARM_BACKLASH || a->bl.pending) {
        a->bl.fail = ARM_BL_FAIL_ABORT;
        a->bl.pending = false;
    }
    if (a->state == ARM_CALIBRATING) {
        a->state = ARM_CAL_FAILED;
        a->fail = ARM_FAIL_ABORT;
        a->progress = 0U;
        select_set(a); /* drop the nominal calibration model */
    } else if (a->state != ARM_CAL_FAILED) {
        a->state = ARM_OFF;
    } else {
        select_set(a); /* a failed fit held the arm with the calibration model */
    }
    (void)aborted;
    a->running = false;
    a->stop_wanted = false;
    a->swinging = false;
    a->traj_active = false;
    a->request = ARM_REQ_NONE;
    a->cal_from_rest = false;
    a->brake_iq = a->iq; /* a brake that follows starts from here */
    a->iq = a->id = 0.0f;
}

/* ------------------------------------------------------------ trajectory */

/* Online profile: full speed, then brake so the reference reaches the
 * target exactly at zero speed. Re-plans every step. The acceleration is at
 * most ARM_SOFT_ACC, far below what the current limit and gravity would
 * allow: the motor's torque then follows the weight, and the rotor crosses
 * the gear's backlash only where the weight itself changes side. */
/* S-curve stop distance from speed, accelerating a_al toward the target
 * now: the acceleration ramps (jerk jk) to -dec, stays there, and ends with
 * the tail (dec to zero over ARM_JERK_TIME). */
static float s_curve_stop(float speed, float a_al, float dec, float jk)
{
    float v3 = 0.5f * dec * ARM_JERK_TIME;                    /* the tail starts here */
    float s3 = dec * ARM_JERK_TIME * ARM_JERK_TIME / 6.0f;
    float t1 = a_al > -dec ? (a_al + dec) / jk : 0.0f;
    float v1 = speed + a_al * t1 - 0.5f * jk * t1 * t1;
    float s1 = speed * t1 + 0.5f * a_al * t1 * t1 - jk * t1 * t1 * t1 / 6.0f;
    if (v1 < 0.0f) { v1 = 0.0f; }
    float r = v1 / (v3 > 1e-6f ? v3 : 1e-6f);
    float sd = s1 + (r > 1.0f ? (v1 * v1 - v3 * v3) / (2.0f * dec) + s3 : s3 * r * sqrtf(r));
    return sd > 0.0f ? sd : 0.0f;
}

/* The plan stands on its target. The hop there (at most ARM_SNAP) is no
 * motion to average: as a step it was one kick of acceleration. */
static void plan_end(arm_t *a, float from)
{
    a->soft_snap += a->target - from;
    a->plan_p = a->target;
    a->plan_v = a->plan_a = 0.0f;
    a->plan_active = false;
}

static void trajectory(arm_t *a, float vmax, float vdown, float acc, float dec, float dec_down,
                       float brake_av)
{
    const float dt = ARM_DT;
    a->plan_step = 0.0f;
    if (!a->plan_active) { a->plan_v = 0.0f; a->plan_a = 0.0f; return; }
    float p = a->plan_p, v = a->plan_v, d = a->target - p, dist = fabsf(d);
    float dir = d >= 0.0f ? 1.0f : -1.0f, speed = fabsf(v);
    if (dist < 2e-4f && speed < dec * ARM_DT * 2.0f) {
        plan_end(a, p);
        return;
    }
    /* Moving down (gravity accelerating the arm) uses the descent limits. */
    float heading = speed > 1e-4f ? signf(v) : dir;
    bool down = fsin(p) * heading < -0.05f;
    float vlim = down && vdown < vmax ? vdown : vmax;
    /* Braking, gravity not counted: no more regeneration than the windings
     * burn at this speed (brake_av / speed). It grows as the speed falls, so
     * a stop planned with the value at the start can always be followed. */
    float dec_up = dec, dec_up_vmax = dec;
    if (brake_av > 0.0f) {
        float d = brake_av / (speed > 1e-3f ? speed : 1e-3f);
        float dv = brake_av / (vmax > 1e-3f ? vmax : 1e-3f);
        if (d < ARM_DEC_DOWN_MIN) { d = ARM_DEC_DOWN_MIN; }
        if (dv < ARM_DEC_DOWN_MIN) { dv = ARM_DEC_DOWN_MIN; }
        if (d < dec_up) { dec_up = d; }
        if (dv < dec_up_vmax) { dec_up_vmax = dv; }
    }
    dec = down && dec_down < dec_up ? dec_down : dec_up;
    /* The plan's own acceleration changes over ARM_JERK_TIME, and every stop
     * ends with the deceleration ramping to zero over it (the tail). Past
     * the top the limits may drop while the plan still accelerates at the
     * old one: easing that off at the new, smaller jerk overran the speed
     * limit and the stop. The jerk scales with what the acceleration is now
     * too. */
    float a_al = a->plan_a * dir; /* acceleration toward the target */
    float most_a = acc > dec ? acc : dec;
    if (fabsf(a_al) > most_a) { most_a = fabsf(a_al); }
    const float jk = most_a / ARM_JERK_TIME;
    float stop_dist = s_curve_stop(speed, a_al, dec, jk);
    /* Over the top into a descent: reach the top no faster than the descent
     * allows, and slow enough to stop at a target just past it with the
     * descent's deceleration (the planning below only sees this side). */
    if (!down && heading == dir && (vdown < vmax || dec_down < dec)) {
        float k = heading > 0.0f ? ceilf((p - PI_F - 0.1f) / TWO_PI_F) : floorf((p - PI_F + 0.1f) / TWO_PI_F);
        float to_top = (PI_F + TWO_PI_F * k - p) * heading; /* >= -0.1 rad: just past it counts */
        if (to_top < dist - 1e-3f) {
            float before = to_top > 0.0f ? to_top : 0.0f;
            float vt2 = 2.0f * dec_down * (dist - before);
            if (vt2 > vdown * vdown) { vt2 = vdown * vdown; }
            float d_climb = dec_down < dec_up_vmax ? dec_down : dec_up_vmax;
            float v_top = sqrtf(vt2 + 2.0f * d_climb * before);
            if (vlim > v_top) { vlim = v_top; }
        }
    }
    /* ARMHOLD plans its stop point with this. */
    a->dec_brake = speed > 1e-3f && stop_dist > 1e-6f ? speed * speed / (2.0f * stop_dist) : dec;
    float acc_al;
    bool braking_to_target = false;
    if (v * dir <= 0.0f && speed > 1e-4f) {
        /* Moving away: stop first, with all the soft braking if a lower
         * ARMCFG dec sent meanwhile would carry it out of +-360 deg. */
        bool out = fabsf(p + v * speed / (2.0f * dec)) > (float)ARM_TARGET_LIMIT_MDEG * 0.001f * DEG;
        acc_al = out && dec < ARM_SOFT_ACC ? ARM_SOFT_ACC : dec;
    } else if (a->stopping || stop_dist >= dist - speed * dt) {
        /* Once braking, keep braking: the allowed deceleration grows as the
         * speed falls (and past the bottom), so re-testing would flip back
         * to accelerating every few steps. The need stays below it. */
        a->stopping = true;
        float rest = dist > 1e-6f ? dist : 1e-6f;
        /* The constant deceleration D that, followed by its tail (D ramping
         * to zero over T), ends on the target from here:
         * v^2 / (2 D) + D T^2 / 24 = s. Inside the tail (no such D) and at
         * its start: a = 2 v^2 / (3 s), the ramp to zero itself. */
        const float t = ARM_JERK_TIME;
        float need = 2.0f * speed * speed / (3.0f * rest);
        float disc = rest * rest - t * t * speed * speed / 12.0f;
        if (disc > 0.0f) {
            float dd = (rest - sqrtf(disc)) * 12.0f / (t * t);
            if (dd < need) { need = dd; }
        }
        float most = 1.25f * dec;
        acc_al = -(need < most ? need : most);
        braking_to_target = true;
    } else {
        /* Toward the speed limit; the acceleration fades out on the way
         * (sqrt(2 jerk dv)), never past it (no chatter). */
        float dv = vlim - speed, want = fabsf(dv) / dt;
        float fade = sqrtf(2.0f * jk * fabsf(dv));
        if (fade < want) { want = fade; }
        acc_al = dv < 0.0f ? -(want < dec ? want : dec) : (want < acc ? want : acc);
    }
    /* Easing off (toward zero) may go twice as fast as building up: a stop
     * that began late reaches the tail braking harder than planned and must
     * not run out of speed before the target, and a fade to the speed limit
     * must not overshoot it (then turn back). */
    float lo = a_al > 0.0f ? 2.0f * jk : jk, hi = a_al < 0.0f ? 2.0f * jk : jk;
    acc_al = clampf(acc_al, a_al - lo * dt, a_al + hi * dt);
    float acc_cmd = dir * acc_al;
    float v_new = v + acc_cmd * dt;
    if (braking_to_target && v_new * dir <= 0.0f) {
        v_new = 0.0f;
        /* Out of speed a hair short (the S-curve's rate limit): there. */
        if (dist < ARM_SNAP) {
            plan_end(a, p);
            return;
        }
    }
    a->plan_step = 0.5f * (v + v_new) * dt;
    a->plan_p = p + a->plan_step;
    a->plan_v = v_new;
    a->plan_a = acc_cmd;
    if ((a->target - a->plan_p) * dir < 0.0f && braking_to_target) {
        /* Past it at speed (a new target nearer than it can stop, or the
         * limits dropped): stop gently beyond it and come back. Ending here
         * took the speed away at once (650 deg/s^2 at 120 deg/s). */
        if (fabsf(v_new) > ARM_PASS_OMEGA) { a->stopping = false; return; }
        plan_end(a, p);
        a->plan_step = 0.0f;
    }
}

/* The reference starts again at p, standing still. */
static void reference_reset(arm_t *a, float p)
{
    a->p_ref = a->plan_p = p;
    a->v_ref = a->a_ref = a->plan_v = a->plan_a = 0.0f;
    a->traj_active = a->plan_active = false;
    a->soft_sum = a->soft_lag = 0;
    a->soft_n = a->soft_left = 0U;
    a->soft_snap = 0.0f;
    a->soft_clock = 0.0f;
}

/* One step of the planner and of its moving average over ARM_SOFT_STEPS:
 * whatever the plan does (a start, a stop, a new target mid-move, turning
 * round), the acceleration the arm gets changes over 0.3 s, and the speed
 * and the acceleration never exceed the plan's. It ends exactly on the
 * target. scale < 1: the governor slows the time of all of it. */
static void reference(arm_t *a, float vmax, float vdown, float acc, float dec, float dec_down,
                      float brake_av, float scale)
{
    if (!a->traj_active) { a->v_ref = 0.0f; a->a_ref = 0.0f; return; }
    a->soft_clock += scale;
    if (a->soft_clock < 1.0f) {
        if (scale <= 0.0f) { a->a_ref = 0.0f; }
        return;
    }
    a->soft_clock -= 1.0f;
    trajectory(a, vmax, vdown, acc, dec, dec_down, brake_av);
    const float n = (float)ARM_SOFT_STEPS;
    int32_t step = (int32_t)(a->plan_step * ARM_SOFT_SCALE);
    int32_t old = a->soft_n < ARM_SOFT_STEPS ? 0 : a->soft[a->soft_i];
    if (a->soft_n < ARM_SOFT_STEPS) { ++a->soft_n; }
    a->soft[a->soft_i] = step;
    a->soft_i = (uint16_t)((a->soft_i + 1U) % ARM_SOFT_STEPS);
    a->soft_sum += step - old;
    a->soft_lag += (int64_t)step * (int64_t)ARM_SOFT_STEPS - a->soft_sum;
    if (step) { a->soft_left = ARM_SOFT_STEPS; } else if (a->soft_left) { --a->soft_left; }
    if (!a->plan_active && a->soft_left == 0U) {
        reference_reset(a, a->target);
        return;
    }
    a->soft_snap *= 1.0f - 20.0f * ARM_DT; /* gone (0.3 %) when the average stands */
    a->p_ref = a->plan_p - a->soft_snap - (float)a->soft_lag / (n * ARM_SOFT_SCALE);
    a->v_ref = (float)a->soft_sum / (n * ARM_DT * ARM_SOFT_SCALE);
    a->a_ref = (float)(step - old) / (n * ARM_DT * ARM_DT * ARM_SOFT_SCALE);
}

/* ------------------------------------------------------------ regen */

/* Braking turns the arm's energy into motor current. The supply cannot sink
 * it, so a d-axis current (no torque) burns the computed regenerative power
 * in the windings; a slow bus-voltage loop adds to it. */
static float regen_id(arm_t *a, float iq, float omega, float bus_v)
{
    float wm = omega * (float)a->motor.gear;
    float p = -a->motor.kt_motor * iq * wm;
    float id = 0.0f;
    /* A dump load on the supply takes its ARMCFG share first. */
    float hand = dump_hand_w(a);
    float burn = 1.3f * p - 0.3f - hand;
    bool flat = false; /* the bus at the idle level while the dump load is handed regen */
    if (p > 0.3f && burn > 0.0f && a->motor.r_phase > 0.0f) {
        float need = burn / (1.5f * a->motor.r_phase) - iq * iq;
        if (need > 0.0f) { id = sqrtf(need); }
    }
    if (bus_v > 1.0f) {
        if (a->v0 < 1.0f) { a->v0 = bus_v; } /* idle bus when arm control started */
        /* A still arm sends nothing back (the windings burn far more than
         * it could generate), so the bus is the supply: follow it. Or a
         * supply drifting up, or a low sample at enter, reads as regen and
         * burns up to 8 A of Id while standing still. */
        if (fabsf(a->omega_slow) < ARM_QUIET_OMEGA) { a->v0 += (bus_v - a->v0) * (ARM_DT / ARM_V0_TAU); }
        float over = bus_v - (a->v0 + ARM_REGEN_BUS_MARGIN);
        /* The dump load handed regen: the bus stays flat (it is there) or
         * rises (it is not, or smaller). */
        if (a->live.dump > 0U && !a->dump_doubt) {
            if (bus_v > a->v0 + ARM_DUMP_DOUBT_V) {
                if (++a->bus_high_steps >= ARM_DUMP_DOUBT_STEPS) {
                    a->dump_doubt = true;
                    a->dump_ok = false;
                    a->dump_seen = 0.0f;
                }
            } else {
                a->bus_high_steps = 0U;
                flat = bus_v < a->v0 + ARM_DUMP_FLAT_V;
            }
        }
        /* A still arm generates nothing: the bus is back (37 V supply: at
         * V0 when a descent ends), but 3-4 A of Id faded over 2 s more, and
         * the arm at the bottom moved with it (0.05-0.3 deg after arrival). */
        float fall = fabsf(a->omega_slow) < ARM_QUIET_OMEGA ? ARM_ID_FALL_QUIET : ARM_ID_FALL;
        a->id_volt = over > 0.0f ? a->id_volt + over * 20.0f * ARM_DT :
            a->id_volt - fall * ARM_DT;
        a->id_volt = clampf(a->id_volt, 0.0f, ARM_ID_MAX);
    }
    id += a->id_volt;
    float itot = i_limit(a, &a->live);
    float room = itot * itot - iq * iq;
    float cap = room > 0.0f ? sqrtf(room) : 0.0f;
    if (cap > ARM_ID_MAX) { cap = ARM_ID_MAX; }
    if (id > cap) { id = cap; }
    /* What reaches the bus: the motor's power less what the windings burn. */
    float to_bus = p - 1.5f * a->motor.r_phase * (iq * iq + id * id);
    if (flat && !a->dump_ok && to_bus >= ARM_DUMP_SEEN_W) {
        a->dump_seen += ARM_DT;
        if (a->dump_seen >= ARM_DUMP_SEEN_S) { a->dump_ok = true; }
    }
    /* A stop under way keeps the limits it was planned with. */
    if (!a->stopping) { a->dump_ok_plan = a->dump_ok; }
    return -id;
}

/* Nothing may flow back into the supply. Going down, the motor generates
 * kt * I * w and the windings burn at most 1.5 R Imax^2 (regen_id, with its
 * 1.3 margin). The descent cruises at 70 % of that speed, so braking to a
 * target on the way down fits in the rest. Worst angle (horizontal); the
 * friction that helps the motor hold the arm back is counted. */
/* What the windings can burn sets the limits: vdown and dec_down while
 * gravity drives the arm down, and *brake_av / speed as the deceleration
 * anywhere else (gravity's help not counted, Iq possibly near zero). */
static void regen_limits(const arm_t *a, float *vdown, float *dec_down, float *brake_av)
{
    float imax = i_limit(a, &a->live);
    float dump = dump_plan_w(a); /* W a dump load on the supply takes on top (seen) */
    const arm_model_t *m = &a->model;
    float gmax = sqrtf(m->gs * m->gs + m->gc * m->gc);
    float kw = a->motor.kt_motor * (float)a->motor.gear; /* W per A per output rad/s */
    float j = m->j > 1e-4f ? m->j : 1e-4f;
    if (kw <= 0.0f) { return; }
    /* Id stops at ARM_ID_MAX: the room is Iq^2 + Id^2, not Imax^2. */
    float i2 = imax * imax;
    float i2_brake = i2 < ARM_ID_MAX * ARM_ID_MAX ? i2 : ARM_ID_MAX * ARM_ID_MAX;
    *brake_av = ((1.5f * a->motor.r_phase * i2_brake + 0.3f) / 1.3f + dump) / (kw * j);
    float room = gmax * gmax + ARM_ID_MAX * ARM_ID_MAX;
    if (room < i2) { i2 = room; }
    float pcap = (1.5f * a->motor.r_phase * i2 + 0.3f) / 1.3f + dump;
    float g = gmax - (m->fp < m->fn ? m->fp : m->fn);
    if (g < 0.05f) { return; }
    float v = ARM_REGEN_CRUISE * pcap / (kw * g);
    if (*vdown > v) { *vdown = v; }
    float d = (pcap / (kw * *vdown) - g) / j;
    if (d < ARM_DEC_DOWN_MIN) { d = ARM_DEC_DOWN_MIN; }
    if (*dec_down > d) { *dec_down = d; }
}

/* Last resort above V0 + 8 V (the d-axis current holds the bus near
 * V0 + 0.3 V): reduce the regenerative torque itself, none 6 V on. Kept
 * under the 55 V trip (none left at 53.5 V while the idle bus is under
 * 50.5 V; above 52 V the cut cannot finish before the trip) but never at
 * the idle bus: a
 * 47 V supply started it at 45 V, a third of the braking torque gone at
 * rest (and the calibration fit off by 10 %). There, from V0 + 2 V (an
 * electronic load taking regen from 48 V holds the bus below that). */
static float soften_regen(const arm_t *a, float iq, float omega, float bus_v)
{
    float start = fmaxf(fminf(a->v0 + 8.0f, 45.0f), a->v0 + 2.0f);
    float end = fmaxf(fminf(start + 6.0f, 53.5f), start + 1.0f);
    if (a->v0 < 1.0f || bus_v <= start || iq * omega >= 0.0f) { return iq; }
    return iq * clampf(1.0f - (bus_v - start) / (end - start), 0.0f, 1.0f);
}

/* ------------------------------------------------------------ calibration */

static bool solve4(float m[4][4], float b[4], float x[4])
{
    float A[4][5];
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) { A[r][c] = m[r < c ? r : c][r < c ? c : r]; }
        A[r][4] = b[r];
    }
    for (int col = 0; col < 4; ++col) {
        int pivot = col;
        for (int r = col + 1; r < 4; ++r) { if (fabsf(A[r][col]) > fabsf(A[pivot][col])) { pivot = r; } }
        if (fabsf(A[pivot][col]) < 1e-6f) { return false; }
        if (pivot != col) {
            for (int c = 0; c < 5; ++c) { float t = A[col][c]; A[col][c] = A[pivot][c]; A[pivot][c] = t; }
        }
        for (int r = 0; r < 4; ++r) {
            if (r == col) { continue; }
            float f = A[r][col] / A[col][col];
            for (int c = col; c < 5; ++c) { A[r][c] -= f * A[col][c]; }
        }
    }
    for (int r = 0; r < 4; ++r) { x[r] = A[r][4] / A[r][r]; }
    return true;
}

/* A failed fit keeps holding the arm where it is with the model it used and
 * asks the foreground for the damping brake (as STOP); a fault stops the
 * controller at once (the brake follows from the fault). */
static void cal_fail(arm_t *a, arm_fail_t why, bool stop)
{
    a->state = ARM_CAL_FAILED;
    a->fail = why;
    a->progress = 0U;
    a->cal_phase = 0U;
    reference_reset(a, a->p_ref);
    if (stop) {
        a->running = false;
        select_set(a);
    } else {
        a->stop_wanted = true;
    }
}

/* Fit I = gs sin + gc cos + fp [w>0] - fn [w<0] over both constant-speed legs. */
static void cal_finish_fit(arm_t *a)
{
    float x[4];
    if (a->cal_npos < ARM_CAL_MIN_SAMPLES || a->cal_nneg < ARM_CAL_MIN_SAMPLES ||
        !solve4(a->ata, a->atb, x)) {
        cal_fail(a, a->cal_clipped > ARM_CAL_MIN_SAMPLES ? ARM_FAIL_CURRENT : ARM_FAIL_DATA, false);
        return;
    }
    float g = sqrtf(x[0] * x[0] + x[1] * x[1]);
    if (!(g > 0.05f)) { cal_fail(a, ARM_FAIL_DATA, false); return; }
    float kt = ARM_GRAVITY * load_moment(a->load_g, a->load_mm) / g;
    float ratio = kt / datasheet_kt(a);
    if (!(ratio >= 0.5f && ratio <= 1.2f)) { cal_fail(a, ARM_FAIL_MISMATCH, false); return; }
    /* Gs sin + Gc cos = G sin(phi + e): the true bottom is at phi = -e. */
    float e = atan2f(x[1], x[0]);
    float shift = e * a->counts_per_rad;
    a->down_counts -= (int64_t)(shift + (shift >= 0.0f ? 0.5f : -0.5f));
    a->zero_valid = a->zero_stored = true;
    a->phi += e; a->p_ref += e; a->target += e; a->cal_start += e;
    float fmax = 0.5f * g + 1.0f;
    arm_model_t m = {g, 0.0f, clampf(x[2], 0.0f, fmax), clampf(-x[3], 0.0f, fmax), 0.0f,
                     load_inertia(a, a->load_g, a->load_mm) / kt};
    int slot = -1;
    for (int i = 0; i < (int)ARM_SET_COUNT; ++i) {
        if (same_load(&a->sets[i], a->load_g, a->load_mm)) { slot = i; break; }
    }
    if (slot < 0) { slot = free_slot(a, -1, true); }
    a->sets[slot] = (arm_set_t){a->load_g, a->load_mm, m, m, 0U, ARM_SET_CALIBRATED};
    /* A predicted copy of the same load elsewhere would shadow this one. */
    for (int i = 0; i < (int)ARM_SET_COUNT; ++i) {
        if (i != slot && a->sets[i].load_g == a->load_g && a->sets[i].load_mm == a->load_mm) {
            memset(&a->sets[i], 0, sizeof(a->sets[i]));
        }
    }
    a->active = (int8_t)slot;
    a->model = m;
    a->model_ready = true;
    a->save_pending = true;
}

static void cal_collect(arm_t *a, float i_total, bool clipped, float s, float c)
{
    if (!a->traj_active || fabsf(a->a_ref) > 1e-3f ||
        fabsf(a->v_ref) < 0.98f * ARM_CAL_SPEED || fabsf(a->p_ref - a->phi) > ARM_LAG_FREEZE) { return; }
    if (clipped) { ++a->cal_clipped; return; }
    float x[4] = {s, c, a->v_ref > 0.0f ? 1.0f : 0.0f, a->v_ref < 0.0f ? 1.0f : 0.0f};
    for (int r = 0; r < 4; ++r) {
        for (int k = r; k < 4; ++k) { a->ata[r][k] += x[r] * x[k]; }
        a->atb[r] += x[r] * i_total;
    }
    if (a->v_ref > 0.0f) { ++a->cal_npos; } else { ++a->cal_nneg; }
}

static void cal_sequence(arm_t *a)
{
    uint32_t age = a->steps - a->cal_since;
    switch (a->cal_phase) {
    case 0: /* settle at the start */
        a->progress = (uint8_t)(age * 5U / ARM_CAL_SETTLE_STEPS);
        if (age >= ARM_CAL_SETTLE_STEPS) {
            a->cal_phase = 1U;
            a->cal_since = a->steps;
            start_move(a, a->cal_start + TWO_PI_F);
        }
        break;
    case 1: /* one turn forward */
    case 2: /* and back */
        a->progress = (uint8_t)(5.0f + 40.0f * clampf(fabsf(a->p_ref - (a->cal_phase == 1U ?
            a->cal_start : a->cal_start + TWO_PI_F)) / TWO_PI_F, 0.0f, 1.0f) +
            (a->cal_phase == 2U ? 40.0f : 0.0f));
        if (!a->traj_active && a->arrived) {
            if (a->cal_phase == 1U) {
                a->cal_phase = 2U;
                a->cal_since = a->steps;
                start_move(a, a->cal_start);
            } else {
                cal_finish_fit(a);
                if (a->state == ARM_CALIBRATING) {
                    a->cal_phase = 3U;
                    a->cal_since = a->steps;
                    start_move(a, 0.0f);
                }
            }
        }
        break;
    case 3: /* back to the bottom with the fitted model */
        a->progress = 90U;
        if (!a->traj_active && a->arrived) {
            a->progress = 100U;
            a->cal_phase = 0U;
            a->state = ARM_HOLDING;
            a->save_pending = true;
        }
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------ learning */

static void learn_bound(float *value, float base, float lo_scale, float hi_scale, float floor_abs)
{
    float lo = base * lo_scale - floor_abs, hi = base * hi_scale + floor_abs;
    *value = clampf(*value, lo, hi);
}

static void learn_update(arm_t *a)
{
    if (a->active < 0 || a->state == ARM_CALIBRATING) { return; }
    arm_set_t *s = &a->sets[a->active];
    arm_model_t *m = &a->model;
    float *p[6] = {&m->gs, &m->gc, &m->fp, &m->fn, &m->b, &m->j};
    float g = gravity_amplitude(&s->base);
    const float min_xx[6] = {100.0f, 100.0f, 200.0f, 200.0f, 5.0f, 1000.0f};
    for (int i = 0; i < 5; ++i) { /* not the inertia (learn_collect) */
        float rx = a->learn_rx[i], xx = a->learn_xx[i];
        /* Only what does not go with the acceleration: an inertia 10 % off
         * otherwise read as weight and friction, and after 100 moves the
         * UE9017 100-6 arrived worse than before it learned. */
        if (a->learn_xx[5] > 1.0f) {
            float k = a->learn_xa[i] / a->learn_xx[5];
            rx -= k * a->learn_rx[5];
            xx -= k * a->learn_xa[i];
        }
        if (xx < min_xx[i]) { continue; }
        float delta = 0.5f * rx / xx;
        float scale = fabsf(*p[i]);
        float cap = 0.05f * (scale > 0.0f ? scale : 0.0f);
        float floor_cap = i == 5 ? 2e-4f : (i == 4 ? 0.005f : 0.01f);
        if (cap < floor_cap) { cap = floor_cap; }
        *p[i] += clampf(delta, -cap, cap);
    }
    learn_bound(&m->gs, s->base.gs, 0.5f, 2.0f, 0.0f);
    m->gc = clampf(m->gc, -0.1f * g, 0.1f * g);
    learn_bound(&m->fp, s->base.fp, 0.5f, 2.0f, 0.05f);
    learn_bound(&m->fn, s->base.fn, 0.5f, 2.0f, 0.05f);
    m->fp = clampf(m->fp, 0.0f, 0.5f * g + 1.0f);
    m->fn = clampf(m->fn, 0.0f, 0.5f * g + 1.0f);
    m->b = clampf(m->b, 0.0f, 1.0f);
    learn_bound(&m->j, s->base.j, 0.5f, 2.0f, 0.0f);
    s->model = *m;
    ++s->moves;
    if (++a->moves_since_save >= ARM_SAVE_MOVES) { a->save_pending = true; }
}

static void learn_collect(arm_t *a, float residual, float s, float c, float fr)
{
    if (a->state != ARM_MOVING || !a->traj_active || fabsf(a->p_ref - a->phi) > 2.0f * DEG) { return; }
    /* Not while Id burns regenerated energy: the motor then makes more
     * torque per A of Iq (UE9017 100-6: ~6 % per A of Id, bench), and fast
     * descents, the only fast moves that cruise, read as a lighter arm
     * (G 6.0 -> 4.8 A in 20 moves: holds arrived short and crept). Low
     * gear only: a 36:1 needs its descents to tell gravity from friction. */
    if (kd_limit(a) < ARM_KD_MAX && fabsf(a->id) > ARM_LEARN_ID_MAX) { return; }
    if (fabsf(a->a_ref) <= ARM_LEARN_ACC && fabsf(a->v_ref) > 15.0f * DEG) {
        float x[5] = {s, c, fr > 0.0f ? 1.0f : 0.0f, fr < 0.0f ? -1.0f : 0.0f, a->v_ref};
        for (int i = 0; i < 5; ++i) {
            a->learn_rx[i] += residual * x[i];
            a->learn_xx[i] += x[i] * x[i];
            a->learn_xa[i] += x[i] * a->a_ref;
        }
        a->learn_rx[5] += residual * a->a_ref;
        a->learn_xx[5] += a->a_ref * a->a_ref;
    }
    /* No inertia from moves: the gear friction's growth with the load (not
     * modelled) read as 5-7 % more or less inertia every move (up / down),
     * and with full-current starts and gravity braking that is 0.25 deg of
     * lag at the end of a rise to 90 deg. The calibrated inertia stays. */
    ++a->learn_n;
}

static void record_arrival(arm_t *a)
{
    a->last_error_mdeg = to_mdeg(a->phi - a->target);
    a->last_settle_ms = (a->steps - a->traj_end_step) * 1000U / ARM_RATE_HZ;
    if (a->state != ARM_HOLDING) { return; }
    arm_log_t *l = &a->log[a->log_head];
    *l = (arm_log_t){to_mdeg(a->move_start), to_mdeg(a->target), a->last_error_mdeg,
                     to_mdeg(a->overshoot > 0.0f ? a->overshoot : 0.0f), a->load_g, a->load_mm,
                     (uint16_t)clampf(a->peak_omega / DEG + 0.5f, 0.0f, 65535.0f),
                     (uint16_t)(a->last_settle_ms > 65535U ? 65535U : a->last_settle_ms)};
    a->log_head = (uint8_t)((a->log_head + 1U) % ARM_LOG_SIZE);
    if (a->log_count < ARM_LOG_SIZE) { ++a->log_count; }
}

/* ------------------------------------------------------------ backlash */

/* ARMBL. At the bottom the gear carries no load: a PD on a reference that
 * creeps at 1 deg/s drives the rotor, with no feed-forward, so its current
 * is what the motion takes. Each stroke runs across the play and on until
 * the load is lifted about 2.5 deg: its current (20 ms means, along the
 * stroke) a lift above what it took passing the bottom (the rotor's
 * friction: the play is around the bottom), for 0.25 deg of travel (a
 * knock on meeting the flank is not a lift).
 * Inside the play the rotor needs only that friction (the 100-36 on the
 * bench: 0.3 A moving, 0.5 A to break loose, so it sticks and slips); on a
 * flank the load's weight adds G sin(angle past the flank). Out and back at
 * one rotor angle the friction changes sign and the weight does not: the
 * mean of the two currents is zero inside the play and the weight beyond
 * it. A line through each side's means (a on x: the angle is exact, the
 * current noisy) meets zero at that side's flank; the backlash is the
 * distance between the two. Each stroke after the first full one makes a
 * pair with the one before. The load must follow the rotor back down: the
 * gear's friction holds it up the last bit (asin(friction / G)), so each
 * line takes only the outer half of its side's means; one held up all the
 * way halves the slope, and the slope check drops that pair: a bare arm
 * its friction holds anywhere within a few degrees gives no value, never a
 * wrong one. Full damping and 1 deg/s: at a quarter of the hold gains or
 * 2 deg/s the load swung on the soft loop and the means were 0.5 deg off. */
enum { BL_SETTLE = 0, BL_STROKE = 1, BL_ANALYZE = 2 };
enum { BL_P_MAX = 0, BL_P_FIT, BL_P_DONE, BL_P_BAD };
enum { BL_BAD_OVERLAP = 1, BL_BAD_PLUS, BL_BAD_MINUS, BL_BAD_SLOPE, BL_BAD_RANGE };

static void bl_clear_result(arm_bl_t *b)
{
    memset(b->strokes, 0, sizeof(b->strokes));
    b->done = b->valid = 0U;
    b->stroke = 0U; /* the progress on the way to the bottom: 0, not the last run's */
    b->result_mdeg = b->spread_mdeg = -1;
    b->fail = ARM_BL_FAIL_NONE;
}

/* The probe's current limit: the rotor's friction (or the calibrated
 * friction, an upper bound for it, while that is not known yet) plus twice
 * the lift, within the motor's limit. */
static void bl_set_cap(arm_t *a)
{
    arm_bl_t *b = &a->bl;
    float f = fmaxf(b->free_ref, fmaxf(fabsf(a->model.fp), fabsf(a->model.fn)));
    float cap = f + 2.0f * b->i_lift + 0.5f, top = i_limit(a, &a->live);
    b->i_cap = cap < top ? cap : top;
}

static void bl_begin_stroke(arm_t *a)
{
    arm_bl_t *b = &a->bl;
    b->phase = BL_STROKE;
    b->cur = (uint8_t)(b->stroke & 1U);
    b->sdir[b->cur] = b->dir;
    b->n[b->cur] = 0U;
    b->x_start = (float)b->dir * a->phi;
    b->acc_x = b->acc_y = 0.0f;
    b->acc_n = 0U;
    b->sp_x = b->x_start;
    b->sp_y = b->sp_n = 0.0f;
    b->f_sum = 0.0f;
    b->f_n = 0U;
    b->above = false;
    bl_set_cap(a);
}

static void begin_backlash(arm_t *a)
{
    arm_bl_t *b = &a->bl;
    b->pending = false;
    float g = gravity_amplitude(&a->model);
    b->i_lift = clampf(g * sinf(ARM_BL_LIFT_DEG * DEG), ARM_BL_LIFT_MIN, ARM_BL_LIFT_MAX);
    b->free_ref = ARM_BL_FREE_GUESS;
    b->dir = a->phi > b->home + ARM_BL_MID ? -1 : 1; /* across the bottom first */
    b->stroke = 0U;
    b->phase = BL_SETTLE;
    b->since = a->steps;
    bl_set_cap(a);
    a->state = ARM_BACKLASH;
    a->p_ref = a->target = a->phi;
    a->v_ref = a->a_ref = 0.0f;
    a->v_ref_slow = 0.0f;
    a->traj_active = false;
    a->i_hold = 0.0f;
    a->lag_steps = a->fast_steps = 0U;
}

/* The pair: the stroke just ended (cur) and the one before. Out of the
 * angles both covered, less the turns' edges. */
static void bl_begin_pair(arm_t *a)
{
    arm_bl_t *b = &a->bl;
    const uint8_t c = b->cur, p = (uint8_t)(c ^ 1U);
    const float pd = (float)b->sdir[p];
    b->pass = BL_P_MAX;
    b->k = 0U;
    b->j = b->n[p] > 0U ? (uint16_t)(b->n[p] - 1U) : 0U;
    b->amax = b->amin = 0.0f;
    b->sm_n = b->sm_i = 0U;
    b->sm_sum = 0.0f;
    memset(b->fp, 0, sizeof(b->fp));
    memset(b->fm, 0, sizeof(b->fm));
    float g = gravity_amplitude(&a->model);
    b->thr = clampf(g * sinf(ARM_BL_THR_DEG * DEG), ARM_BL_THR_MIN, ARM_BL_THR_MAX);
    if (b->n[p] < 2U || b->n[c] < 2U) { b->pass = BL_P_BAD; return; }
    /* along the last stroke: it ran from its start up to the turn, this one back */
    float lo = fmaxf(pd * b->x[p][0], pd * b->x[c][b->n[c] - 1U]);
    float hi = fminf(pd * b->x[p][b->n[p] - 1U], pd * b->x[c][0]);
    b->u_lo = lo + ARM_BL_EDGE;
    b->u_hi = hi - ARM_BL_EDGE;
    if (b->u_hi - b->u_lo < ARM_BL_OVERLAP) { b->pass = BL_P_BAD; }
}

/* The next sample of this stroke with the last one's current at its
 * angle (interpolated): their mean. False past the end; *ok false outside
 * the overlap. */
static bool bl_next_mean(arm_bl_t *b, float *x, float *m, bool *ok)
{
    const uint8_t c = b->cur, p = (uint8_t)(c ^ 1U);
    const float pd = (float)b->sdir[p];
    *ok = false;
    if (b->k >= b->n[c]) { return false; }
    *x = b->x[c][b->k];
    float yc = b->y[c][b->k];
    ++b->k;
    float u = pd * *x;
    if (u > b->u_hi || u < b->u_lo) { return true; }
    while (b->j > 0U && pd * b->x[p][b->j - 1U] > u) { --b->j; }
    if (b->j == 0U) { return true; }
    float u0 = pd * b->x[p][b->j - 1U], u1 = pd * b->x[p][b->j];
    float t = u1 > u0 ? (u - u0) / (u1 - u0) : 1.0f;
    float yp = b->y[p][b->j - 1U] + t * (b->y[p][b->j] - b->y[p][b->j - 1U]);
    *m = 0.5f * (yp + yc);
    *ok = true;
    return true;
}

/* The pair, budget samples at a time; true when done. Twice over: each
 * side's largest smoothed mean, then the lines through its outer half.
 * Smoothed over 0.33 deg to choose the points (the bench gear ripples
 * +-0.15 A every 0.3 deg, the same both ways, so it stays in the means;
 * choosing by the raw mean took the ripple's peaks near the inner end,
 * the + line came out at half the slope); the fit takes the raw means. */
static bool bl_analyze(arm_t *a, unsigned budget)
{
    arm_bl_t *b = &a->bl;
    while (budget-- > 0U && (b->pass == BL_P_MAX || b->pass == BL_P_FIT)) {
        float x = 0.0f, m = 0.0f;
        bool ok;
        if (!bl_next_mean(b, &x, &m, &ok)) {
            if (b->pass == BL_P_FIT) { b->pass = BL_P_DONE; break; }
            b->pass = BL_P_FIT;
            b->k = 0U;
            b->j = b->n[b->cur ^ 1U] > 0U ? (uint16_t)(b->n[b->cur ^ 1U] - 1U) : 0U;
            b->amax = fmaxf(b->thr, ARM_BL_OUTER * b->amax);
            b->amin = fminf(-b->thr, ARM_BL_OUTER * b->amin);
            b->sm_n = b->sm_i = 0U;
            b->sm_sum = 0.0f;
            continue;
        }
        if (!ok) { continue; }
        if (b->sm_n == ARM_BL_SMOOTH) { b->sm_sum -= b->sm_m[b->sm_i]; } else { ++b->sm_n; }
        b->sm_x[b->sm_i] = x;
        b->sm_m[b->sm_i] = m;
        b->sm_sum += m;
        b->sm_i = (uint8_t)((b->sm_i + 1U) % ARM_BL_SMOOTH);
        if (b->sm_n < ARM_BL_SMOOTH) { continue; }
        float sm = b->sm_sum / (float)ARM_BL_SMOOTH;
        if (b->pass == BL_P_MAX) {
            b->amax = fmaxf(b->amax, sm);
            b->amin = fminf(b->amin, sm);
            continue;
        }
        const uint8_t mid = (uint8_t)((b->sm_i + ARM_BL_SMOOTH / 2U) % ARM_BL_SMOOTH);
        float xr = b->sm_x[mid] - b->home, mm = b->sm_m[mid];
        float *f = sm >= b->amax ? b->fp : (sm <= b->amin ? b->fm : NULL);
        if (f != NULL) {
            f[0] += 1.0f; f[1] += xr; f[2] += mm; f[3] += xr * xr; f[4] += xr * mm; f[5] += mm * mm;
        }
    }
    return b->pass == BL_P_DONE || b->pass == BL_P_BAD;
}

/* One flank: where its line (mean current on angle) meets zero. 0, or
 * why not. */
static uint8_t bl_flank(const float *f, float g, uint8_t few, float *x0, float *res)
{
    float n = f[0];
    if (n < ARM_BL_FIT_MIN) { return few; }
    float mx = f[1] / n, ma = f[2] / n;
    float vx = f[3] / n - mx * mx, cxa = f[4] / n - mx * ma, va = f[5] / n - ma * ma;
    if (!(vx > 1e-12f)) { return few; }
    float slope = cxa / vx; /* A/rad: the load's own is G cos(lift), about G */
    if (!(slope >= ARM_BL_SLOPE_LO * g && slope <= ARM_BL_SLOPE_HI * g)) { return BL_BAD_SLOPE; }
    *x0 = mx - ma / slope;
    float r = va - cxa * slope;
    *res = r > 0.0f ? r : 0.0f;
    return 0U;
}

/* The pair just analysed into its record. */
static void bl_record(arm_t *a)
{
    arm_bl_t *b = &a->bl;
    arm_bl_stroke_t *s = &b->strokes[b->done];
    memset(s, 0, sizeof(*s));
    s->dir = b->dir;
    s->backlash_mdeg = -1;
    s->free_ma = (int16_t)clampf(b->f_ref * 1000.0f, -32000.0f, 32000.0f);
    s->leave_n = (uint16_t)fminf(b->fp[0], b->fm[0]);
    float g = gravity_amplitude(&a->model), xp = 0.0f, xm = 0.0f, rp = 0.0f, rm = 0.0f;
    uint8_t bad = b->pass == BL_P_DONE ? 0U : (uint8_t)BL_BAD_OVERLAP;
    if (bad == 0U) { bad = bl_flank(b->fp, g, BL_BAD_PLUS, &xp, &rp); }
    if (bad == 0U) { bad = bl_flank(b->fm, g, BL_BAD_MINUS, &xm, &rm); }
    s->ripple_ma = (uint16_t)clampf(sqrtf(fmaxf(rp, rm)) * 1000.0f, 0.0f, 65000.0f);
    if (bad == 0U) {
        float bl = xp - xm;
        if (bl > 0.0f && bl < ARM_BL_SPAN) { s->backlash_mdeg = to_mdeg(bl); } else { bad = BL_BAD_RANGE; }
    }
    s->bad_at = bad;
    ++b->done;
}

static void bl_finish(arm_t *a, arm_bl_fail_t fail)
{
    arm_bl_t *b = &a->bl;
    int32_t lo = 0, hi = 0;
    int64_t sum = 0;
    unsigned n = 0U;
    for (unsigned i = 0U; i < b->done; ++i) {
        int32_t v = b->strokes[i].backlash_mdeg;
        if (v < 0) { continue; }
        if (n == 0U || v < lo) { lo = v; }
        if (n == 0U || v > hi) { hi = v; }
        sum += v;
        ++n;
    }
    b->valid = (uint8_t)n;
    /* a stroke that found no flank after enough clean pairs: keep those */
    if (fail == ARM_BL_FAIL_CONTACT && n >= ARM_BL_MIN_VALID) { fail = ARM_BL_FAIL_NONE; }
    if (fail == ARM_BL_FAIL_NONE && n < ARM_BL_MIN_VALID) { fail = ARM_BL_FAIL_DATA; }
    if (fail == ARM_BL_FAIL_NONE) {
        b->result_mdeg = (int32_t)((sum + (int64_t)n / 2) / (int64_t)n);
        b->spread_mdeg = hi - lo;
    }
    b->fail = fail;
    /* Back to the bottom, and hold there. */
    take_config(a);
    a->state = ARM_HOLDING;
    a->traj_active = false;
    start_move(a, b->home);
    a->state = ARM_MOVING;
}

static void bl_next_stroke(arm_t *a)
{
    arm_bl_t *b = &a->bl;
    ++b->stroke;
    b->dir = (int8_t)-b->dir;
    bl_begin_stroke(a);
}

static void bl_step(arm_t *a, arm_output_t *out)
{
    arm_bl_t *b = &a->bl;
    /* Half the hold Kp, the full Kd: the load (0.7 Hz on the soft loop
     * with 15 lb at 600 mm) must not swing, or the current at an angle is
     * its swing, not its weight. Half the Kp still reaches a lift on the
     * 86-6 (1 A at 2.5 deg of lag) well before the 5 deg lag stop. */
    float kp, kd;
    gains(a, true, &kp, &kd);
    kp *= ARM_BL_KP_GAIN;
    slow_speed(a);
    a->v_ref = b->phase != BL_STROKE ? 0.0f : (float)b->dir * ARM_BL_SPEED;
    a->p_ref += a->v_ref * ARM_DT;
    a->v_ref_slow += (a->v_ref - a->v_ref_slow) * (ARM_SLOW_WC * ARM_DT);
    float i = kp * (a->p_ref - a->phi) + damping_raw(a, kd, a->v_ref) +
        damping_slow(a, kd, a->v_ref_slow, a->iq);
    i = clampf(i, -b->i_cap, b->i_cap);
    a->iq = i;
    a->id = 0.0f;
    out->iq = i;

    /* A runaway, or a rotor that cannot follow: a latched fault (brake). */
    a->fast_steps = fabsf(a->omega) > ARM_BL_FAST ? (uint16_t)(a->fast_steps + 1U) : 0U;
    a->lag_steps = fabsf(a->p_ref - a->phi) > ARM_LAG_STOP ? (uint16_t)(a->lag_steps + 1U) : 0U;
    if (a->fast_steps >= ARM_OVERSPEED_STEPS || a->lag_steps >= ARM_LAG_FAULT_STEPS) {
        out->fault = a->fast_steps >= ARM_OVERSPEED_STEPS ? MOTOR_FAULT_OVERSPEED : MOTOR_FAULT_STALL;
        a->running = false;
        return;
    }

    if (b->phase == BL_SETTLE) {
        if (a->steps - b->since >= ARM_BL_SETTLE) { bl_begin_stroke(a); }
    } else if (b->phase == BL_STROKE) {
        /* Stored: one sample per 0.025 deg of rotor travel (the mean
         * current over it), so a rotor held still (stuck, or pressed) is
         * one sample, not hundreds. */
        const uint8_t c = b->cur;
        float xr = (float)b->dir * a->phi;
        b->sp_y += i;
        b->sp_n += 1.0f;
        if (xr - b->sp_x >= ARM_BL_DX && b->n[c] < ARM_BL_SAMPLES) {
            float y = b->sp_y / b->sp_n;
            b->x[c][b->n[c]] = (float)b->dir * 0.5f * (b->sp_x + xr);
            b->y[c][b->n[c]] = y;
            ++b->n[c];
            if (fabsf(a->phi - b->home) <= ARM_BL_MID) { b->f_sum += (float)b->dir * y; ++b->f_n; }
            b->sp_x = xr;
            b->sp_y = b->sp_n = 0.0f;
        }
        b->acc_x += xr;
        b->acc_y += (float)b->dir * i;
        if (++b->acc_n < ARM_BL_DECIM) { return; }
        float x = b->acc_x / (float)ARM_BL_DECIM, y = b->acc_y / (float)ARM_BL_DECIM;
        b->acc_x = b->acc_y = 0.0f;
        b->acc_n = 0U;
        /* Turn on the far flank, the load lifted: past the bottom, the
         * current a lift over what it took there, for a little travel. */
        float ref = b->f_n >= 3U ? b->f_sum / (float)b->f_n : b->free_ref;
        bool past = x - (float)b->dir * b->home > ARM_BL_MID;
        if (past && y >= ref + b->i_lift) {
            if (!b->above) { b->above = true; b->above_x = x; }
        } else {
            b->above = false;
        }
        if (b->above && x - b->above_x >= ARM_BL_TURN_RUN) {
            b->f_ref = ref;
            b->free_ref = ref;
            if (b->stroke >= ARM_BL_WARMUP) {
                b->phase = BL_ANALYZE; /* the reference stops: the PD holds */
                bl_begin_pair(a);
            } else {
                bl_next_stroke(a);
            }
        } else if (x - b->x_start > ARM_BL_SPAN || b->n[c] >= ARM_BL_SAMPLES) {
            bl_finish(a, ARM_BL_FAIL_CONTACT);
        }
    } else if (bl_analyze(a, ARM_BL_WORK)) {
        bl_record(a);
        if (b->done >= ARM_BL_STROKES) {
            bl_finish(a, ARM_BL_FAIL_NONE);
        } else {
            bl_next_stroke(a);
        }
    }
}

void joint_arm_backlash_report(const arm_t *a, arm_bl_report_t *r)
{
    const arm_bl_t *b = &a->bl;
    r->result_mdeg = b->result_mdeg;
    r->spread_mdeg = b->spread_mdeg;
    r->valid = b->valid;
    r->done = b->done;
    r->fail = b->fail;
    memcpy(r->strokes, b->strokes, sizeof(r->strokes));
}

/* ------------------------------------------------------------ step */

void joint_arm_step(arm_t *a, const arm_input_t *in, arm_output_t *out)
{
    out->iq = out->id = 0.0f;
    out->fault = 0U;
    out->release = false;
    ++a->steps;
    if (!a->running) { return; }
    a->phi = angle_of(a, in->position_counts);
    a->omega = in->omega;
    if (!in->feedback_valid) {
        /* A few ms without speed (window restart): keep carrying the
         * weight, no PD; a lasting loss is an encoder fault (brake). */
        float imax = i_limit(a, &a->live);
        a->iq = clampf(a->model.gs * fsin(a->phi) + a->model.gc * fcos(a->phi) + a->i_hold, -imax, imax);
        a->id = 0.0f;
        out->iq = a->iq;
        return;
    }
    if (a->request != ARM_REQ_NONE) { apply_request(a, in); }
    if (a->bl.pending && a->state == ARM_HOLDING && a->arrived && !a->traj_active) { begin_backlash(a); }
    if (a->state == ARM_BACKLASH) {
        bl_step(a, out);
        return;
    }
    if (a->state != ARM_CALIBRATING && a->state != ARM_MOVING && a->state != ARM_HOLDING &&
        a->state != ARM_CAL_FAILED) {
        a->iq = a->id = 0.0f;
        return;
    }

    bool cal = a->state == ARM_CALIBRATING;
    if (cal) { cal_sequence(a); }
    /* A failed calibration holds the arm until the foreground brakes it down. */
    bool failed = a->state == ARM_CAL_FAILED;
    if (failed) { cal = false; }
    float vmax = (float)a->live.vmax * DEG, vdown = (float)a->live.down * DEG;
    float acc = (float)a->live.acc * DEG, dec = (float)a->live.dec * DEG;
    if (cal && a->cal_phase != 3U) {
        vmax = vdown = ARM_CAL_SPEED;
        acc = dec = ARM_SOFT_ACC;
    } else if (cal) {
        vmax = vmax < ARM_CAL_RETURN_SPEED ? vmax : ARM_CAL_RETURN_SPEED;
        vdown = vdown < vmax ? vdown : vmax;
    }
    /* The current for it is there: joint_arm_request() checked (move_fits). */
    if (acc > ARM_SOFT_ACC) { acc = ARM_SOFT_ACC; }
    if (dec > ARM_SOFT_ACC) { dec = ARM_SOFT_ACC; }
    float dec_down = dec, brake_av = 0.0f;
    /* The calibration sweep stays at its one speed (the fit needs it); the
     * return to the bottom after the fit already uses the new model. */
    if (!cal || a->cal_phase == 3U) { regen_limits(a, &vdown, &dec_down, &brake_av); }

    /* Reference governor: while the arm lags more than 3 deg, the reference
     * slows down (stops at 5 deg) instead of running away. Braking never waits. */
    bool was_active = a->traj_active;
    float lag = (a->p_ref - a->phi) * signf(a->v_ref);
    float scale = a->a_ref * a->v_ref < 0.0f ? 1.0f :
        clampf((ARM_LAG_STOP - lag) / (ARM_LAG_STOP - ARM_LAG_FREEZE), 0.0f, 1.0f);
    reference(a, vmax, vdown, acc, dec, dec_down, brake_av, scale);
    if (a->state == ARM_MOVING && a->swinging && was_active && !a->plan_active) {
        /* Swinging: the plan goes straight on to the other end, no
         * settling, with the ARMCFG sent meanwhile if the leg fits its
         * current. Averaged, it turns round in one even pull (0.75 deg
         * before the end). */
        float next = a->target == a->swing_a ? a->swing_b : a->swing_a;
        if (move_fits(a, a->target, next)) { take_config(a); }
        start_move(a, next);
        clear_record(a);
    } else if (was_active && !a->traj_active) {
        a->traj_end_step = a->steps;
        a->still_steps = 0U;
        if (a->state == ARM_MOVING) { a->state = ARM_HOLDING; }
    }

    float s = fsin(a->phi), c = fcos(a->phi);
    const arm_model_t *m = &a->model;
    float ig = m->gs * s + m->gc * c;
    float fr = clampf(a->v_ref / ARM_FRICTION_V, -1.0f, 1.0f);
    float ifr = (fr >= 0.0f ? m->fp * fr : m->fn * fr) + m->b * a->v_ref;
    float ia = m->j * a->a_ref;
    float kp, kd;
    gains(a, a->state == ARM_HOLDING || cal || failed, &kp, &kd);
    slow_speed(a);
    /* The slow damping compares like with like: the reference speed through
     * the same 20 ms low-pass. Against the raw v_ref the filter's delay was
     * an extra (Kd - Kd_raw) * 20 ms of inertia (UE9017 100-6: +1.1 A at
     * 400 deg/s^2): the arm ran 0.55 deg ahead accelerating and 0.6 deg
     * behind braking, so it reached the end short, stuck on the gear's
     * stiction and crept in afterwards. */
    a->v_ref_slow += (a->v_ref - a->v_ref_slow) * (ARM_SLOW_WC * ARM_DT);
    float d_raw = damping_raw(a, kd, a->v_ref);
    float load = ig + ifr + ia + a->i_hold; /* what presses the gear to one side */
    float ipd = kp * (a->p_ref - a->phi) + d_raw + damping_slow(a, kd, a->v_ref_slow, load);
    /* A jammed move must not wring the shaft: the PD pushed with the whole
     * current limit (40 A) until the stall trip. Moving, it adds at most
     * what an obstacle gets while holding (below); the calibration, whose
     * weight and friction are still guesses, at most the weight and 2 A. */
    float give = fmaxf(ARM_MOVE_GIVE, ARM_LOCK_FREE + ARM_LOCK_FREE_G * gravity_amplitude(m));
    if (cal) { give = fmaxf(ARM_MOVE_GIVE, a->cal_gnom + 2.0f); }
    if (a->traj_active) { ipd = clampf(ipd, -give, give); }
    /* Quiet hold (low gear, gear pressed by the load): once arrived and
     * still, the whole PD correction is low-passed at 100 rad/s. Otherwise
     * every encoder count kicks the current (~70 mA) and the kicks keep
     * ringing the rotor against the loaded gear teeth (~115 Hz on the
     * UE9017 100-6, up to 1 A): the hum after positioning. Filtering only
     * the raw-speed part is worse: Kp and the slow damping then drive that
     * mode with nothing to damp it (84 Hz, +-6 A at -90 deg, measured). A
     * push (over 1 deg, or moving) or a new move gets the full bandwidth
     * back at once. */
    float err = fabsf(a->p_ref - a->phi), spd = fabsf(a->omega_slow);
    bool settled = a->state == ARM_HOLDING && a->arrived && !a->traj_active && !cal && !failed;
    if (!settled || err > ARM_QUIET_ERR || spd > ARM_QUIET_OMEGA) { a->quiet_on = false; }
    else if (err < 0.5f * ARM_QUIET_ERR && spd < 0.5f * ARM_QUIET_OMEGA) { a->quiet_on = true; }
    a->quiet = a->quiet_on ? gear_share(a, kd, load) : 0.0f;
    a->ipd_out += (ipd - a->ipd_out) * (1.0f - a->quiet * (1.0f - ARM_QUIET_WC * ARM_DT));
    ipd = a->ipd_out;
    float imax = i_limit(a, &a->live);
    /* Lock (low gear, holding after arrival): the error beyond 0.1 deg is
     * integrated, so a lasting push is pushed back until the arm is in its
     * place again, up to the current limit (Kp alone gives way 1 deg per
     * ~1.6 N m on the UE9017 100-6). Inside 0.1 deg it rests: no hunting
     * on stiction. A correction (Kp e + lock) of more than 1.5 A + 25 % of
     * the gravity amplitude (3 A on the bare UE9017 arm; a normal hold
     * needs up to ~1.4 A with the model 15 % off) for 3 s without the arm
     * getting back is an obstacle (a table, an end stop), not a hand: the
     * lock then fades to that (0.5 s) and the whole correction stops at
     * that + Kp * 0.5 deg (~4.3 A), instead of heating the motor at the
     * current limit for good. Back in place, it has its full strength
     * again. Fades out (50 ms) once a move starts. */
    float free = ARM_LOCK_FREE + ARM_LOCK_FREE_G * gravity_amplitude(m);
    /* Arriving: the reference has ended, the arm is not in place yet. The
     * lock already works then, 5x faster: under load the gear's stiction
     * (~0.7 A at 45 deg on the UE9017 100-6) stopped the arm 0.3 deg short
     * and the slow lock pulled it in over 1-3 s after it had "arrived" (a
     * visible creep). Now it slides in in one go, and arrives only in place.
     * Already in the soft end of the stop (the plan is on the target): a
     * friction guessed 0.15 A high left the UE6815 86-6 0.17 deg past it,
     * and at rest the stiction had to be broken first. */
    bool arriving = a->state == ARM_HOLDING && !a->arrived && !a->traj_active && !cal && !failed;
    if (a->state == ARM_MOVING && a->traj_active && !a->plan_active &&
        fabsf(a->p_ref - a->phi) < ARM_QUIET_ERR) { arriving = true; }
    if ((settled || arriving) && kd_limit(a) < kd) {
        float e = a->p_ref - a->phi;
        float e_db = e > ARM_HOLD_DB ? e - ARM_HOLD_DB : (e < -ARM_HOLD_DB ? e + ARM_HOLD_DB : 0.0f);
        if (e_db == 0.0f) { a->lock_steps = 0U; }
        else if (fabsf(ipd + a->i_hold) > free && a->lock_steps < ARM_LOCK_STEPS) { ++a->lock_steps; }
        bool spent = a->lock_steps >= ARM_LOCK_STEPS;
        float total = ig + ifr + ia + ipd + a->i_hold;
        /* Unwinds 4x faster than it winds: after a push is released the
         * stored force throws the arm the other way until it is gone. */
        float ti = (arriving ? ARM_HOLD_TI_IN : ARM_HOLD_TI) * (a->i_hold * e_db < 0.0f ? 0.25f : 1.0f);
        float next = a->i_hold + kp / ti * e_db * ARM_DT;
        bool saturated = fabsf(total) >= imax && total * e_db > 0.0f;
        bool beyond = spent && fabsf(next) > free && fabsf(next) > fabsf(a->i_hold);
        if (!saturated && !beyond) { a->i_hold = clampf(next, -imax, imax); }
        if (spent && fabsf(a->i_hold) > free) {
            a->i_hold -= (a->i_hold - copysignf(free, a->i_hold)) * (2.0f * ARM_DT);
        }
    } else {
        a->i_hold -= a->i_hold * (20.0f * ARM_DT);
        a->lock_steps = 0U;
    }
    float corr = ipd + a->i_hold;
    if (a->lock_steps >= ARM_LOCK_STEPS) {
        float cap = free + kp * ARM_LOCK_SPENT_ERR;
        corr = clampf(corr, -cap, cap);
    }
    float i = ig + ifr + ia + corr;
    bool clipped = fabsf(i) > imax;
    if (cal) { cal_collect(a, i, clipped, s, c); }
    else if (!failed) { learn_collect(a, ipd, s, c, fr); }
    i = clampf(i, -imax, imax);
    i = soften_regen(a, i, a->omega, in->bus_v);

    /* Arrival: the reference has stopped; wait for the arm to be still. */
    if (a->state == ARM_MOVING || (a->state == ARM_HOLDING && !a->arrived) ||
        (cal && !a->arrived)) {
        float speed = fabsf(a->omega);
        if (speed > a->peak_omega) { a->peak_omega = speed; }
        if (!a->traj_active) {
            float o = (a->phi - a->target) * a->move_dir;
            if (o > a->overshoot) { a->overshoot = o; }
            /* The speed reads 0 below one count per 2 ms (1.8 deg/s at 6:1):
             * an arm still crawling at 1.3 deg/s read as still, arrived, and
             * went on 0.03 deg. Still: hardly a count in the whole 30 ms. */
            if (a->still_steps == 0U) { a->still_phi = a->phi; }
            bool still = speed < still_omega(a, ARM_STILL_OMEGA) &&
                fabsf(a->phi - a->still_phi) <= fmaxf(ARM_STILL_COUNTS * count_omega(a) * 0.002f, ARM_STILL_DRIFT);
            a->still_steps = still ? (uint16_t)(a->still_steps + 1U) : 0U;
            /* With the lock (low gear): still is not enough, in place too. */
            bool in_place = cal || kd_limit(a) >= kd || fabsf(a->p_ref - a->phi) <= ARM_IN_PLACE;
            if ((a->still_steps >= ARM_STILL_STEPS && in_place) ||
                a->steps - a->traj_end_step >= ARM_ARRIVAL_TIMEOUT) {
                a->arrived = true;
                record_arrival(a);
                if (!cal) { learn_update(a); }
            }
        }
    }

    /* Protection: a stuck or runaway arm becomes a latched fault (brake).
     * Stuck: 15 deg behind, or the governor has held the reference (5 deg
     * behind, the arm not catching up) for 300 ms. */
    bool stuck = fabsf(a->p_ref - a->phi) > ARM_LAG_FAULT || (was_active && scale < 0.1f);
    a->lag_steps = stuck ? (uint16_t)(a->lag_steps + 1U) : 0U;
    float vref_abs = fabsf(a->v_ref);
    float vlimit = (vmax > ARM_CAL_SPEED ? vmax : ARM_CAL_SPEED);
    if (vref_abs > vlimit) { vlimit = vref_abs; } /* still slowing from an older, higher AVMAX */
    vlimit += ARM_OVERSPEED_MARGIN;
    a->fast_steps = fabsf(a->omega) > vlimit ? (uint16_t)(a->fast_steps + 1U) : 0U;
    if (a->lag_steps >= ARM_LAG_FAULT_STEPS || a->fast_steps >= ARM_OVERSPEED_STEPS) {
        out->fault = a->fast_steps >= ARM_OVERSPEED_STEPS ? MOTOR_FAULT_OVERSPEED : MOTOR_FAULT_STALL;
        if (cal) { cal_fail(a, clipped ? ARM_FAIL_CURRENT : ARM_FAIL_STUCK, true); }
        else { a->running = false; }
    }

    a->iq = i;
    a->id = regen_id(a, i, a->omega, in->bus_v);
    out->iq = a->iq;
    out->id = a->id;
}

/* ------------------------------------------------------------ brake */

void joint_arm_brake_start(arm_t *a, const arm_input_t *in)
{
    a->braking = true;
    a->brake_steps = a->brake_still = 0U;
    a->omega_slow = in->omega;
    a->brake_omega = fabsf(in->omega);
    if (a->v0 < 1.0f) { a->v0 = in->bus_v; }
}

void joint_arm_brake_step(arm_t *a, const arm_input_t *in, arm_output_t *out)
{
    out->iq = out->id = 0.0f;
    out->fault = 0U;
    out->release = false;
    if (!a->braking) { out->release = true; return; }
    ++a->brake_steps;
    a->omega = in->omega;
    if (a->zero_valid && a->motor.gear) { a->phi = angle_of(a, in->position_counts); }
    if (!in->feedback_valid) {
        /* No speed: no damping current this step and no proof the arm is
         * still. Keep the bridge (motor_control shorts the low sides when
         * the encoder is gone) until the speed returns or the 30 s limit. */
        a->iq = a->id = 0.0f;
        a->brake_still = 0U;
        out->release = a->brake_steps >= ARM_BRAKE_MAX_STEPS;
        return;
    }
    /* Pure damping: the arm sinks slowly under gravity, no target. */
    float g = a->model_ready ? gravity_amplitude(&a->model) : 0.0f;
    /* Within the rotor caps: 3.6 on the 86-6, whose rotor shook at +-8 A in
     * the backlash with 12 (bench); its bare arm then sinks at up to ~90 deg/s. */
    float kb_top = kd_max(a);
    float kb = clampf(g / (10.0f * DEG), ARM_BRAKE_KB_MIN < kb_top ? ARM_BRAKE_KB_MIN : kb_top, kb_top);
    float imax = i_limit(a, &a->live);
    /* Load on the gear: gravity, and the braking current itself (all there
     * is when the zero or the model is not known yet): a sinking arm gets
     * the full damping, a resting one only the raw part (no ringing). */
    float load = a->model_ready && a->zero_valid ?
        fabsf(a->model.gs * fsin(a->phi) + a->model.gc * fcos(a->phi)) : 0.0f;
    slow_speed(a);
    if (kb * fabsf(a->omega_slow) > load) { load = kb * fabsf(a->omega_slow); }
    /* Easy on the shaft: from 120 deg/s the full damping took 21 A at once
     * with 10 lb (9 A hold it). Calibrated, a third more than the weight and
     * 2 A stop it in 0.3 s; if it still gains speed, all there is. */
    bool known = a->model_ready && a->active >= 0 && (a->sets[a->active].flags & ARM_SET_CALIBRATED);
    if (known && fabsf(a->omega_slow) < a->brake_omega + ARM_BRAKE_RUN) {
        imax = fminf(imax, ARM_BRAKE_GAIN * g + ARM_BRAKE_OVER);
    }
    float iq = clampf(damping(a, kb, 0.0f, load), -imax, imax);
    float room = ARM_BRAKE_SLEW * ARM_DT * (float)a->brake_steps;
    iq = clampf(iq, a->brake_iq - room, a->brake_iq + room);
    iq = soften_regen(a, iq, a->omega, in->bus_v);
    a->iq = iq;
    a->id = regen_id(a, iq, a->omega, in->bus_v);
    out->iq = a->iq;
    out->id = a->id;
    a->brake_still = fabsf(a->omega) < still_omega(a, 1.0f * DEG) ? a->brake_still + 1U : 0U;
    out->release = a->brake_still >= ARM_BRAKE_STILL_STEPS || a->brake_steps >= ARM_BRAKE_MAX_STEPS;
}

void joint_arm_brake_end(arm_t *a)
{
    a->braking = false;
    a->iq = a->id = 0.0f;
}

/* ------------------------------------------------------------ status */

void joint_arm_status(const arm_t *a, arm_status_t *s)
{
    bool ok = arm_ok(a);
    s->state = a->running || a->state == ARM_CAL_FAILED ? a->state : ARM_OFF;
    s->fail = a->fail;
    s->bridge = a->running ? ARM_BRIDGE_RUN : (a->braking ? ARM_BRIDGE_BRAKE : ARM_BRIDGE_OFF);
    s->progress = a->state == ARM_CALIBRATING ? a->progress : (ok ? 100U : 0U);
    if (a->running && (a->state == ARM_BACKLASH || a->bl.pending)) {
        /* measuring, or on the way back to the bottom to start (no stroke yet: 0) */
        s->state = ARM_BACKLASH;
        unsigned parts = a->bl.done + (a->bl.stroke < ARM_BL_WARMUP ? a->bl.stroke : ARM_BL_WARMUP);
        s->progress = (uint8_t)(100U * parts / (ARM_BL_STROKES + ARM_BL_WARMUP));
    }
    s->backlash_mdeg = a->bl.result_mdeg;
    s->backlash_spread_mdeg = a->bl.spread_mdeg;
    s->backlash_valid = a->bl.valid;
    s->backlash_fail = a->bl.fail;
    s->ok = ok;
    s->swinging = a->running && a->swinging;
    s->angle_mdeg = a->zero_valid ? to_mdeg(a->phi) : 0;
    s->target_mdeg = a->zero_valid ? to_mdeg(a->target) : 0;
    s->velocity_mdps = to_mdeg(a->omega);
    s->error_mdeg = a->last_error_mdeg;
    s->settle_ms = a->last_settle_ms;
    s->moves = a->active >= 0 ? a->sets[a->active].moves : 0U;
}

/* ------------------------------------------------------------ store image */

static bool finite_model(const arm_model_t *m)
{
    const float v[6] = {m->gs, m->gc, m->fp, m->fn, m->b, m->j};
    for (int i = 0; i < 6; ++i) { if (!isfinite(v[i]) || fabsf(v[i]) > 1000.0f) { return false; } }
    return m->j > 0.0f;
}

bool joint_arm_store_data_valid(const arm_store_data_t *d)
{
    if (!d || d->motor < 1U || d->motor > 4U || d->flags > ARM_STORE_ZERO_VALID || d->reserved ||
        !arm_config_valid(&d->config) || d->load_g < 0 || d->load_g > ARM_LOAD_G_MAX ||
        d->load_mm < 0 || d->load_mm > ARM_LOAD_MM_MAX) { return false; }
    for (unsigned i = 0; i < ARM_SET_COUNT; ++i) {
        const arm_set_t *s = &d->sets[i];
        if (!s->flags) { continue; }
        if (s->flags > (ARM_SET_CALIBRATED | ARM_SET_PREDICTED) || s->load_g < 0 ||
            s->load_g > ARM_LOAD_G_MAX || s->load_mm < 0 || s->load_mm > ARM_LOAD_MM_MAX ||
            !finite_model(&s->base) || !finite_model(&s->model)) { return false; }
    }
    return true;
}

void joint_arm_export(const arm_t *a, arm_store_data_t *d, const uint32_t uid[3])
{
    memset(d, 0, sizeof(*d));
    memcpy(d->uid, uid, sizeof(d->uid));
    d->motor = a->stored_motor ? a->stored_motor : a->motor.type;
    d->flags = a->zero_stored ? ARM_STORE_ZERO_VALID : 0U;
    d->down_counts = a->down_counts;
    d->config = a->config;
    d->load_g = a->load_g;
    d->load_mm = a->load_mm;
    memcpy(d->sets, a->sets, sizeof(d->sets));
}

bool joint_arm_import(arm_t *a, const arm_store_data_t *d, const uint32_t uid[3])
{
    if (!joint_arm_store_data_valid(d) || memcmp(d->uid, uid, sizeof(d->uid))) { return false; }
    a->stored_motor = d->motor;
    a->zero_stored = (d->flags & ARM_STORE_ZERO_VALID) != 0U;
    a->zero_valid = false; /* until the position memory confirms the coordinates */
    a->down_counts = d->down_counts;
    a->config = a->live = d->config;
    a->load_g = d->load_g;
    a->load_mm = d->load_mm;
    memcpy(a->sets, d->sets, sizeof(a->sets));
    a->active = -1;
    a->model_ready = false;
    return true;
}
