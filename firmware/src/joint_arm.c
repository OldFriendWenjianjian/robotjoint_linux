#include "joint_arm.h"
#include "motor_control.h"
#include <math.h>
#include <string.h>

#define PI_F            3.14159265f
#define TWO_PI_F        6.28318531f
#define DEG             (PI_F / 180.0f)
#define ARM_ID_MAX      8.0f    /* A, d-axis current that burns regen energy */
#define ARM_I_TOTAL_MAX 10.0f   /* A, |Id, Iq| vector, below the 15 A soft trip */
#define ARM_WN_MOVE     20.0f   /* rad/s */
#define ARM_WN_HOLD     30.0f
#define ARM_ZETA        0.9f
#define ARM_KP_MAX      150.0f  /* A/rad */
#define ARM_KD_MAX      12.0f   /* A/(rad/s): one encoder count (0.305 deg/s at 36:1) < 70 mA */
#ifndef ARM_KD_COUNT_A
#define ARM_KD_COUNT_A  0.07f   /* A per encoder count of the 2 ms speed window, any gear */
#endif
#define ARM_SLOW_WC     50.0f   /* rad/s: corner of the slow speed (the rest of Kd) */
#define ARM_PRELOAD_LO  1.0f    /* A of load on the gear: below, no slow damping */
#define ARM_PRELOAD_HI  2.0f    /* A: full slow damping */
#define ARM_QUIET_WC    100.0f  /* rad/s: holding still, the corrections are low-passed here */
#define ARM_QUIET_ERR   (1.0f * DEG)  /* beyond: pushed, full bandwidth again */
#define ARM_QUIET_OMEGA (5.0f * DEG)  /* (entered below half of both) */
#define ARM_HOLD_TI     0.5f    /* s: integral time of the lock while holding */
#define ARM_ACC_FLOOR   (200.0f * DEG) /* rad/s^2: never planned below (an overloaded arm still moves) */
#define ARM_JERK_TIME   0.03f   /* s: the acceleration takes this long to change fully */
#define ARM_SNAP        (0.05f * DEG) /* rad: a stop this short of its target ends on it */
#define ARM_KEEP_FLANK  2.0f    /* A: least motor torque on the loaded gear flank while planned */
#define ARM_IN_PLACE    (1.5f * ARM_HOLD_DB)  /* arrived (low gear): what is left is not visible */
#define ARM_HOLD_TI_IN  0.1f    /* s: from the reference's end to arrival (pulls through the gear's stiction) */
#define ARM_HOLD_DB     (0.1f * DEG) /* no integration inside: rests there (0.05 deg hunted at 1 Hz on stiction) */
#define ARM_LOCK_FREE   1.5f    /* A of lock a hold may keep for good (friction), */
#define ARM_LOCK_FREE_G 0.25f   /* plus this much of the gravity amplitude (model error, learned drift) */
#define ARM_LOCK_STEPS  ((uint16_t)(3.0f * (float)ARM_RATE_HZ)) /* more, this long, not back: an obstacle */
#define ARM_LOCK_SPENT_ERR (0.5f * DEG) /* then Kp e + lock is capped at free + Kp times this */
#define ARM_V0_TAU      0.2f    /* s: the idle bus follows the supply while the arm is still */
#define ARM_LEARN_ID_MAX 0.5f   /* A of Id beyond which the online learning takes no samples */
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
#define ARM_CAL_ACC             (600.0f * DEG)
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
#define ARM_ID_FALL             2.0f   /* A/s: the bus loop's Id fades this fast moving, */
#define ARM_ID_FALL_QUIET       40.0f  /* and this fast once the arm is still */
#define ARM_DEC_DOWN_MIN        (50.0f * DEG)

/* ------------------------------------------------------------ math */

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
static float signf(float x) { return x > 0.0f ? 1.0f : (x < 0.0f ? -1.0f : 0.0f); }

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
 * 2.2 at 6:1. The rest of Kd acts on the speed low-passed at 50 rad/s: full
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

static float kd_limit(const arm_t *a)
{
    float k = ARM_KD_COUNT_A / count_omega(a);
    return k < ARM_KD_MAX ? k : ARM_KD_MAX;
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
    *kp = clampf(j * wn * wn, ARM_KP_MIN, ARM_KP_MAX);
    *kd = clampf(j * 2.0f * ARM_ZETA * wn, ARM_KD_MIN, ARM_KD_MAX);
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
    if (!a->running) { a->live = *config; } /* else from the next move on */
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
        if (g + ARM_CAL_FRICTION_MARGIN > 0.85f * (float)a->config.cur / 1000.0f) { return ARM_ERR_CURRENT; }
        a->request = request;
        return ARM_OK;
    }
    if (!arm_ok(a)) { return ARM_ERR_NOT_CAL; }
    if (request == ARM_REQ_MOVE) {
        if (target_mdeg < -ARM_TARGET_LIMIT_MDEG || target_mdeg > ARM_TARGET_LIMIT_MDEG) {
            return ARM_ERR_RANGE;
        }
        float target = (float)target_mdeg * (PI_F / 180000.0f);
        float from = a->running ? a->p_ref : a->phi;
        float available = 0.85f * (float)a->config.cur / 1000.0f -
            worst_gravity(&a->model, from, target) -
            (a->model.fp > a->model.fn ? a->model.fp : a->model.fn);
        if (available <= 0.0f || available / (a->model.j > 1e-4f ? a->model.j : 1e-4f) <
            200.0f * DEG) { return ARM_ERR_CURRENT; }
        a->request_target = target;
    }
    a->request = request;
    return ARM_OK;
}

static void start_move(arm_t *a, float target)
{
    if (a->state != ARM_MOVING || !a->traj_active) {
        /* From standstill: start the reference at the arm, no error step. */
        if (!a->traj_active) { a->p_ref = a->phi; a->v_ref = 0.0f; }
        a->move_start = a->phi;
        a->peak_omega = 0.0f;
        memset(a->learn_rx, 0, sizeof(a->learn_rx));
        memset(a->learn_xx, 0, sizeof(a->learn_xx));
        a->learn_n = 0U;
    }
    a->target = target;
    a->stopping = false;
    a->move_dir = signf(target - a->p_ref);
    a->overshoot = 0.0f;
    a->traj_active = true;
    a->arrived = false;
    a->still_steps = 0U;
    a->lag_steps = 0U;
}

static void begin_calibration(arm_t *a, const arm_input_t *in)
{
    if (!a->zero_valid) {
        /* The arm hangs at rest when the bridge starts: take that as down. */
        a->down_counts = in->position_counts;
        a->phi = 0.0f;
    }
    float kt = datasheet_kt(a) * ARM_KT_EFFICIENCY;
    a->cal_gnom = ARM_GRAVITY * load_moment(a->load_g, a->load_mm) / kt;
    a->cal_jnom = load_inertia(a, a->load_g, a->load_mm) / kt;
    if (!a->model_ready) { a->model = (arm_model_t){a->cal_gnom, 0.0f, 0.0f, 0.0f, 0.0f, a->cal_jnom}; }
    a->state = ARM_CALIBRATING;
    a->fail = ARM_FAIL_NONE;
    a->stop_wanted = false;
    a->live = a->config;
    a->progress = 0U;
    a->cal_phase = 0U;
    a->cal_since = a->steps;
    a->cal_start = a->phi;
    a->p_ref = a->phi;
    a->v_ref = 0.0f;
    a->target = a->phi;
    a->traj_active = false;
    a->arrived = true;
    memset(a->ata, 0, sizeof(a->ata));
    memset(a->atb, 0, sizeof(a->atb));
    a->cal_npos = a->cal_nneg = a->cal_clipped = 0U;
    a->lag_steps = a->fast_steps = 0U;
}

static void record_arrival(arm_t *a);
static void learn_update(arm_t *a);

static void apply_request(arm_t *a, const arm_input_t *in)
{
    arm_request_t r = a->request;
    a->request = ARM_REQ_NONE;
    /* Still arriving (low gear, not in place yet): that move is done; keep
     * its log entry and what it taught before the next one starts. */
    if (a->state == ARM_HOLDING && !a->arrived && !a->traj_active) {
        a->arrived = true;
        record_arrival(a);
        learn_update(a);
    }
    if (r == ARM_REQ_CAL) {
        begin_calibration(a, in);
    } else if (r == ARM_REQ_MOVE) {
        a->live = a->config;
        start_move(a, a->request_target);
        a->state = ARM_MOVING;
    } else if (r == ARM_REQ_HOLD) {
        if (a->traj_active) {
            /* Brake from the current reference with the deceleration it
             * really uses (current limit, descent and regeneration limits),
             * then hold there. */
            float dec = a->dec_brake > 0.0f ? a->dec_brake : (float)a->live.dec * DEG;
            start_move(a, a->p_ref + a->v_ref * fabsf(a->v_ref) / (2.0f * dec));
            a->state = ARM_MOVING;
        } else {
            /* Hold here. A lock built against a push would throw the arm
             * back to the old place once the push ends: drop it. */
            if (fabsf(a->p_ref - a->phi) > ARM_HOLD_DB) { a->i_hold = 0.0f; }
            a->lock_steps = 0U;
            a->p_ref = a->target = a->phi;
            a->v_ref = 0.0f;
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
    a->p_ref = a->target = a->phi;
    a->v_ref = a->a_ref = 0.0f;
    a->traj_active = false;
    a->arrived = true;
    a->lag_steps = a->fast_steps = 0U;
    a->v0 = in->bus_v;
    a->id_volt = 0.0f;
    a->stop_wanted = false;
    a->live = a->config;
    if (a->model_ready) { a->model = a->active >= 0 ? a->sets[a->active].model : a->model; }
    a->state = arm_ok(a) ? ARM_HOLDING : ARM_OFF;
}

void joint_arm_leave(arm_t *a, bool aborted)
{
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
    a->traj_active = false;
    a->request = ARM_REQ_NONE;
    a->iq = a->id = 0.0f;
}

/* ------------------------------------------------------------ trajectory */

/* Gravity current at phi. */
static float grav(const arm_t *a, float phi)
{
    return a->model.gs * fsin(phi) + a->model.gc * fcos(phi);
}

/* Smallest dir * gravity between from and to: the worst point for braking
 * while moving in dir (gravity pulling along the motion). */
static float min_dir_grav(const arm_t *a, float from, float to, float dir)
{
    float amp = sqrtf(a->model.gs * a->model.gs + a->model.gc * a->model.gc);
    if (amp < 1e-6f) { return 0.0f; }
    float ph = atan2f(a->model.gc, a->model.gs); /* gravity = amp * sin(phi + ph) */
    float lo = (from < to ? from : to) + ph, hi = (from < to ? to : from) + ph;
    float m0 = dir * fsin(lo), m1 = dir * fsin(hi);
    float worst = m0 < m1 ? m0 : m1;
    float c = dir > 0.0f ? -0.5f * PI_F : 0.5f * PI_F; /* where dir * sin = -1 */
    if (c + TWO_PI_F * ceilf((lo - c) / TWO_PI_F) <= hi) { worst = -1.0f; }
    return amp * worst;
}

/* Online profile: full speed, then brake so the reference reaches the
 * target exactly at zero speed. Re-plans every step.
 * ib > 0 (moves): ib is the current limit (A). The worst-angle limits (85 %
 * of it less the full gravity: what every move used before) are the floor
 * ("soft"); above it, per angle, with 80 % of the limit (the rest for the
 * position loop):
 * - rising (gravity against the motion): accelerate with what gravity
 *   leaves here; brake with gravity, the motor still pushing
 *   >= ARM_KEEP_FLANK;
 * - descending (gravity along the motion): accelerate with gravity, the
 *   motor still holding back >= ARM_KEEP_FLANK; brake at the worst-angle
 *   rate (harder needs a large Id to burn the energy, and Id adds ~6 % of
 *   torque per A on the UE9017: it over-braked, then the arm overshot the
 *   bottom 0.15 deg catching up).
 * The motor's torque never reverses inside a rise or a descent, so the
 * rotor never crosses the gear's backlash mid-move (braking with the full
 * current did: the rotor slammed through it and rattled). ib = 0: the
 * calibration, at its given acceleration, no S-curve. */
static void trajectory(arm_t *a, float vmax, float vdown, float acc, float dec, float dec_down,
                       float brake_av, float ib, float dt)
{
    if (!a->traj_active) { a->v_ref = 0.0f; a->a_ref = 0.0f; return; }
    if (dt <= 0.0f) { a->a_ref = 0.0f; return; } /* governor holds the reference */
    float p = a->p_ref, v = a->v_ref, d = a->target - p, dist = fabsf(d);
    float dir = d >= 0.0f ? 1.0f : -1.0f, speed = fabsf(v);
    float soft = 0.0f; /* the worst-angle rate (the floor) */
    float shape = 1.0f; /* braking here vs the planned mean (rises) */
    if (ib > 0.0f) {
        float j = a->model.j > 1e-4f ? a->model.j : 1e-4f;
        float f = a->model.fp > a->model.fn ? a->model.fp : a->model.fn;
        float amp = sqrtf(a->model.gs * a->model.gs + a->model.gc * a->model.gc);
        float hard = 0.8f * ib;
        /* The worst angle: what every move used before. */
        soft = (0.85f * ib - amp - f) / j;
        if (soft < ARM_ACC_FLOOR) { soft = ARM_ACC_FLOOR; }
        float along = -dir * grav(a, p);                  /* gravity here, along the motion */
        float ahead = min_dir_grav(a, p, a->target, dir); /* least gravity against it ahead */
        float acc_cap = (hard - f + along) / j;
        if (along > 0.0f) {
            float keep = (along - f - ARM_KEEP_FLANK) / j;
            if (acc_cap > keep) { acc_cap = keep; }
        }
        float dec_cap = soft;
        if (ahead > 0.0f) {
            /* Gravity's braking changes on the way up (grows to 90 deg,
             * shrinks past it). The stop is planned with its mean from here
             * to the target (Simpson, 8 steps): v^2 = 2 * integral is the
             * fastest that can still stop there. The braking then follows
             * it point by point (shape: here vs the mean), so it never asks
             * more than gravity gives there, the motor still pushing
             * >= ARM_KEEP_FLANK. (The least ahead instead braked a 90 deg
             * rise from 30 deg on, at a third of what it could.) */
            float h = (a->target - p) * 0.125f, sum = 0.0f;
            for (int i = 0; i <= 8; ++i) {
                float c = (dir * grav(a, p + h * (float)i) - ARM_KEEP_FLANK) / j;
                if (c < soft) { c = soft; }
                sum += (i == 0 || i == 8 ? 1.0f : (i & 1 ? 4.0f : 2.0f)) * c;
            }
            float mean = sum / 24.0f, here = (dir * grav(a, p) - ARM_KEEP_FLANK) / j;
            if (here < soft) { here = soft; }
            float full = (hard + ahead) / j;              /* friction's help not counted */
            dec_cap = mean < full ? mean : full;
            shape = here / dec_cap;
            float full_here = (hard + dir * grav(a, p)) / j;
            if (shape * dec_cap > full_here) { shape = full_here / dec_cap; }
        }
        if (v * dir < 0.0f) { dec_cap = soft; }           /* moving away first: worst angle */
        if (acc_cap < soft) { acc_cap = soft; }
        if (dec_cap < soft) { dec_cap = soft; }
        if (acc > acc_cap) { acc = acc_cap; }
        if (dec > dec_cap) { dec = dec_cap; }
        if (dec_down > dec_cap) { dec_down = dec_cap; }
    }
    if (dist < 2e-4f && speed < dec * ARM_DT * 2.0f) {
        a->p_ref = a->target; a->v_ref = 0.0f; a->a_ref = 0.0f;
        a->traj_active = false;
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
    /* S-curve (moves): the acceleration changes at a bounded rate, so the
     * motor torque never steps. A step slams the rotor through the gear's
     * backlash or rings the gear (it clicks): starting from the bottom with
     * the full current, or a rise braked by gravity (the motor nearly idle)
     * taking the arm's weight back at once on arrival. Every stop ends with
     * the deceleration ramping to zero over ARM_JERK_TIME (the tail). */
    float a_al = a->a_ref * dir; /* acceleration toward the target */
    float stop_dist = speed * speed / (2.0f * dec), jk = 0.0f, v3 = 0.0f, s3 = 0.0f;
    if (ib > 0.0f) {
        jk = (acc > dec ? acc : dec) / ARM_JERK_TIME;
        v3 = 0.5f * dec * ARM_JERK_TIME;                    /* the tail starts here */
        s3 = dec * ARM_JERK_TIME * ARM_JERK_TIME / 6.0f;
        /* From the acceleration now to -dec first (t1), then dec, then the tail. */
        float t1 = a_al > -dec ? (a_al + dec) / jk : 0.0f;
        float v1 = speed + a_al * t1 - 0.5f * jk * t1 * t1;
        float s1 = speed * t1 + 0.5f * a_al * t1 * t1 - jk * t1 * t1 * t1 / 6.0f;
        if (v1 < 0.0f) { v1 = 0.0f; }
        float r = v1 / (v3 > 1e-6f ? v3 : 1e-6f);
        stop_dist = s1 + (r > 1.0f ? (v1 * v1 - v3 * v3) / (2.0f * dec) + s3 : s3 * r * sqrtf(r));
        if (stop_dist < 0.0f) { stop_dist = 0.0f; }
    }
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
    /* ARMHOLD plans its stop point with this: the same distance as above. */
    a->dec_brake = speed > 1e-3f && stop_dist > 1e-6f ? speed * speed / (2.0f * stop_dist) : dec;
    float acc_al;
    bool braking_to_target = false;
    if (v * dir <= 0.0f && speed > 1e-4f) {
        acc_al = dec;                             /* moving away: stop first */
    } else if (a->stopping || stop_dist >= dist - speed * dt) {
        /* Once braking, keep braking: the allowed deceleration grows as the
         * speed falls (and past the bottom), so re-testing would flip back
         * to accelerating every few steps. The need stays below it. */
        a->stopping = true;
        float rest = dist > 1e-6f ? dist : 1e-6f;
        float need = speed * speed / (2.0f * rest);
        if (jk > 0.0f) {
            /* The constant deceleration D that, followed by its tail (D
             * ramping to zero over T), ends on the target from here:
             * v^2 / (2 D) + D T^2 / 24 = s. Inside the tail (no such D) and
             * at its start: a = 2 v^2 / (3 s), the ramp to zero itself. */
            const float t = ARM_JERK_TIME;
            float tail = 2.0f * speed * speed / (3.0f * rest);
            float disc = rest * rest - t * t * speed * speed / 12.0f;
            need = tail;
            if (disc > 0.0f) {
                float dd = (rest - sqrtf(disc)) * 12.0f / (t * t) * shape;
                if (dd < need) { need = dd; }
            }
        }
        float most = 1.25f * dec * (jk > 0.0f ? shape : 1.0f);
        acc_al = -(need < most ? need : most);
        braking_to_target = true;
    } else {
        /* Toward the speed limit; with the S-curve the acceleration fades
         * out on the way (sqrt(2 jerk dv)), never past it (no chatter). */
        float dv = vlim - speed, want = fabsf(dv) / dt;
        if (jk > 0.0f) {
            float fade = sqrtf(2.0f * jk * fabsf(dv));
            if (fade < want) { want = fade; }
        }
        acc_al = dv < 0.0f ? -(want < dec ? want : dec) : (want < acc ? want : acc);
    }
    if (jk > 0.0f) {
        /* Easing off (toward zero) may go twice as fast as building up: a
         * stop that began late reaches the tail braking harder than planned
         * and must not run out of speed before the target, and a fade to
         * the speed limit must not overshoot it (then turn back). */
        float lo = a_al > 0.0f ? 2.0f * jk : jk, hi = a_al < 0.0f ? 2.0f * jk : jk;
        acc_al = clampf(acc_al, a_al - lo * dt, a_al + hi * dt);
    }
    float acc_cmd = dir * acc_al;
    float v_new = v + acc_cmd * dt;
    if (braking_to_target && v_new * dir <= 0.0f) {
        v_new = 0.0f;
        /* Out of speed a hair short (the S-curve's rate limit): there. */
        if (dist < ARM_SNAP) {
            a->p_ref = a->target; a->v_ref = 0.0f; a->a_ref = 0.0f;
            a->traj_active = false;
            return;
        }
    }
    a->p_ref = p + 0.5f * (v + v_new) * dt;
    a->v_ref = v_new;
    a->a_ref = acc_cmd;
    if ((a->target - a->p_ref) * dir < 0.0f && braking_to_target) {
        a->p_ref = a->target; a->v_ref = 0.0f; a->a_ref = 0.0f;
        a->traj_active = false;
    }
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
    if (p > 0.3f && a->motor.r_phase > 0.0f) {
        float need = (1.3f * p - 0.3f) / (1.5f * a->motor.r_phase) - iq * iq;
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
        /* A still arm generates nothing: the bus is back (37 V supply: at
         * V0 when a descent ends), but 3-4 A of Id faded over 2 s more, and
         * the arm at the bottom moved with it (0.05-0.3 deg after arrival). */
        float fall = fabsf(a->omega_slow) < ARM_QUIET_OMEGA ? ARM_ID_FALL_QUIET : ARM_ID_FALL;
        a->id_volt = over > 0.0f ? a->id_volt + over * 20.0f * ARM_DT :
            a->id_volt - fall * ARM_DT;
        a->id_volt = clampf(a->id_volt, 0.0f, ARM_ID_MAX);
    }
    id += a->id_volt;
    float room = ARM_I_TOTAL_MAX * ARM_I_TOTAL_MAX - iq * iq;
    float cap = room > 0.0f ? sqrtf(room) : 0.0f;
    if (cap > ARM_ID_MAX) { cap = ARM_ID_MAX; }
    return -(id < cap ? id : cap);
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
    float imax = (float)a->live.cur / 1000.0f;
    if (imax > ARM_I_TOTAL_MAX) { imax = ARM_I_TOTAL_MAX; }
    const arm_model_t *m = &a->model;
    float gmax = sqrtf(m->gs * m->gs + m->gc * m->gc);
    float kw = a->motor.kt_motor * (float)a->motor.gear; /* W per A per output rad/s */
    float j = m->j > 1e-4f ? m->j : 1e-4f;
    if (kw <= 0.0f) { return; }
    /* Id stops at ARM_ID_MAX: the room is Iq^2 + Id^2, not Imax^2. */
    float i2 = imax * imax;
    float i2_brake = i2 < ARM_ID_MAX * ARM_ID_MAX ? i2 : ARM_ID_MAX * ARM_ID_MAX;
    *brake_av = (1.5f * a->motor.r_phase * i2_brake + 0.3f) / 1.3f / (kw * j);
    float room = gmax * gmax + ARM_ID_MAX * ARM_ID_MAX;
    if (room < i2) { i2 = room; }
    float pcap = (1.5f * a->motor.r_phase * i2 + 0.3f) / 1.3f;
    float g = gmax - (m->fp < m->fn ? m->fp : m->fn);
    if (g < 0.05f) { return; }
    float v = ARM_REGEN_CRUISE * pcap / (kw * g);
    if (*vdown > v) { *vdown = v; }
    float d = (pcap / (kw * *vdown) - g) / j;
    if (d < ARM_DEC_DOWN_MIN) { d = ARM_DEC_DOWN_MIN; }
    if (*dec_down > d) { *dec_down = d; }
}

/* Last resort above V0 + 8 V (the d-axis current holds the bus near
 * V0 + 0.3 V): reduce the regenerative torque itself, none at V0 + 14 V. */
static float soften_regen(const arm_t *a, float iq, float omega, float bus_v)
{
    float start = a->v0 + 8.0f;
    if (start > 45.0f) { start = 45.0f; } /* none left at 51 V, below the 55 V trip */
    if (a->v0 < 1.0f || bus_v <= start || iq * omega >= 0.0f) { return iq; }
    return iq * clampf(1.0f - (bus_v - start) / 6.0f, 0.0f, 1.0f);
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
    a->traj_active = false;
    a->v_ref = a->a_ref = 0.0f;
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
    const float min_xx[6] = {200.0f, 200.0f, 200.0f, 200.0f, 5.0f, 1000.0f};
    for (int i = 0; i < 5; ++i) { /* not the inertia (learn_collect) */
        if (a->learn_xx[i] < min_xx[i]) { continue; }
        float delta = 0.5f * a->learn_rx[i] / a->learn_xx[i];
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
    if (fabsf(a->a_ref) < 1e-3f && fabsf(a->v_ref) > 15.0f * DEG) {
        float x[5] = {s, c, fr > 0.0f ? 1.0f : 0.0f, fr < 0.0f ? -1.0f : 0.0f, a->v_ref};
        for (int i = 0; i < 5; ++i) {
            a->learn_rx[i] += residual * x[i];
            a->learn_xx[i] += x[i] * x[i];
        }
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
        float imax = (float)a->live.cur / 1000.0f;
        a->iq = clampf(a->model.gs * fsin(a->phi) + a->model.gc * fcos(a->phi) + a->i_hold, -imax, imax);
        a->id = 0.0f;
        out->iq = a->iq;
        return;
    }
    if (a->request != ARM_REQ_NONE) { apply_request(a, in); }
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
        acc = dec = ARM_CAL_ACC;
    } else if (cal) {
        vmax = vmax < ARM_CAL_RETURN_SPEED ? vmax : ARM_CAL_RETURN_SPEED;
        vdown = vdown < vmax ? vdown : vmax;
    }
    /* Never ask for more acceleration than the current limit allows: moves
     * per angle (trajectory), the calibration at the worst angle (its model
     * is still being found). */
    float ib = (float)a->live.cur / 1000.0f;
    if (ib > ARM_I_TOTAL_MAX) { ib = ARM_I_TOTAL_MAX; }
    if (cal) {
        float amax = (0.85f * ib - fabsf(a->model.gs) - (a->model.fp > a->model.fn ? a->model.fp : a->model.fn)) /
            (a->model.j > 1e-4f ? a->model.j : 1e-4f);
        if (amax < ARM_ACC_FLOOR) { amax = ARM_ACC_FLOOR; }
        if (acc > amax) { acc = amax; }
        if (dec > amax) { dec = amax; }
        ib = 0.0f;
    }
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
    trajectory(a, vmax, vdown, acc, dec, dec_down, brake_av, ib, ARM_DT * scale);
    if (was_active && !a->traj_active) {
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
    float imax = (float)a->live.cur / 1000.0f;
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
     * visible creep). Now it slides in in one go, and arrives only in place. */
    bool arriving = a->state == ARM_HOLDING && !a->arrived && !a->traj_active && !cal && !failed;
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
    float kb = clampf(g / (10.0f * DEG), ARM_BRAKE_KB_MIN, ARM_KD_MAX);
    float imax = (float)a->live.cur / 1000.0f;
    /* Load on the gear: gravity, and the braking current itself (all there
     * is when the zero or the model is not known yet): a sinking arm gets
     * the full damping, a resting one only the raw part (no ringing). */
    float load = a->model_ready && a->zero_valid ?
        fabsf(a->model.gs * fsin(a->phi) + a->model.gc * fcos(a->phi)) : 0.0f;
    slow_speed(a);
    if (kb * fabsf(a->omega_slow) > load) { load = kb * fabsf(a->omega_slow); }
    float iq = clampf(damping(a, kb, 0.0f, load), -imax, imax);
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
    s->ok = ok;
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
