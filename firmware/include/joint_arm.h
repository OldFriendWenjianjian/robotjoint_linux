#ifndef JOINT_ARM_H
#define JOINT_ARM_H
/* Swing-arm mode (firmware/ARM.md): computed-torque control of a pendulum
 * arm on the output shaft. No integrator anywhere: gravity, friction and
 * inertia feed-forward plus a stiff PD around a soft S-curve reference.
 *
 * Pure C (single-precision float), no MCU headers. motor_control.c calls
 * joint_arm_step() / joint_arm_brake_step() at 2 kHz from the ADC ISR; the
 * PC unit tests run the same code against a simulated arm and DC bus.
 * Angles are radians at the output shaft, phi = 0 hanging straight down;
 * currents are q/d-axis amperes (phase peak, the firmware's Iq unit). */
#include <stdbool.h>
#include <stdint.h>

#define ARM_RATE_HZ            2000U
#define ARM_DT                 (1.0f / (float)ARM_RATE_HZ)
#define ARM_SOFT_STEPS         600U  /* 0.3 s: the moving average that makes every reference an S-curve */
#define ARM_LOG_SIZE           16U
#define ARM_SET_COUNT          8U
#define ARM_TARGET_LIMIT_MDEG  360000L
#define ARM_LOAD_G_MAX         20000L
#define ARM_LOAD_MM_MAX        1000L

/* Fixed aluminium arm, from the 3-D model (ARM.md section 1). */
#define ARM_BEAM_MASS_KG       1.1497f
#define ARM_BEAM_COM_M         0.3360f
#define ARM_BEAM_J_KGM2        0.1774f
#define ARM_GRAVITY            9.80665f

typedef enum {
    ARM_OFF = 0,
    ARM_CALIBRATING = 1,
    ARM_MOVING = 2,
    ARM_HOLDING = 3,
    ARM_CAL_FAILED = 4,
    ARM_BACKLASH = 5      /* ARMBL: measuring the gear backlash at the bottom */
} arm_state_t;

typedef enum {
    ARM_FAIL_NONE = 0,
    ARM_FAIL_MISMATCH = 1, /* fitted torque constant disagrees with the load */
    ARM_FAIL_CURRENT = 2,  /* current limit reached */
    ARM_FAIL_STUCK = 3,    /* the arm did not follow */
    ARM_FAIL_ABORT = 4,    /* STOP or a fault */
    ARM_FAIL_DATA = 5      /* not enough clean samples */
} arm_fail_t;

typedef enum { ARM_BRIDGE_OFF = 0, ARM_BRIDGE_BRAKE = 1, ARM_BRIDGE_RUN = 2 } arm_bridge_t;

/* deg/s, deg/s^2, deg/s^2, mA (the motor's own ceiling applies on top),
 * deg/s (descent speed limit), W (a dump load on the supply takes this much
 * regeneration; 0: the supply sinks nothing). */
typedef struct { uint16_t vmax, acc, dec, cur, down, dump; } arm_config_t;
#define ARM_CONFIG_DEFAULT {180U, 200U, 200U, 10000U, 180U, 0U} /* acc, dec: ARM_SOFT_ACC is the most anyway */
#define ARM_VMAX_LIMIT     360U
#define ARM_CUR_LIMIT_MA   40000U /* ARMCFG cur; the motor's own ceiling (i_max) applies too */
#define ARM_DUMP_LIMIT_W   2000U
static inline bool arm_config_valid(const arm_config_t *c)
{
    return c && c->vmax >= 10U && c->vmax <= ARM_VMAX_LIMIT &&
        c->acc >= 100U && c->acc <= 20000U && c->dec >= 100U && c->dec <= 20000U &&
        c->cur >= 1000U && c->cur <= ARM_CUR_LIMIT_MA && c->down >= 10U && c->down <= c->vmax &&
        c->dump <= ARM_DUMP_LIMIT_W;
}

/* Ig = gs sin(phi) + gc cos(phi); If = fp or -fn by direction, + b omega. */
typedef struct {
    float gs, gc;  /* A */
    float fp, fn;  /* A, magnitudes for positive / negative motion */
    float b;       /* A per rad/s */
    float j;       /* A per rad/s^2 */
} arm_model_t;

#define ARM_SET_CALIBRATED 1U  /* base came from ARMCAL */
#define ARM_SET_PREDICTED  2U  /* base predicted from another calibrated load */
typedef struct {
    int32_t load_g, load_mm;
    arm_model_t base, model;   /* calibrated (or predicted) and learned */
    uint32_t moves, flags;
} arm_set_t;

typedef struct {
    int32_t start_mdeg, target_mdeg, error_mdeg, overshoot_mdeg;
    int32_t load_g, load_mm;
    uint16_t peak_dps, settle_ms;
} arm_log_t;

typedef struct {
    float kt_motor;  /* N m per A (phase peak) at the motor shaft */
    float r_phase;   /* ohm */
    float rotor_j;   /* kg m^2 at the motor shaft */
    uint8_t gear, type;
    float i_max;     /* A (phase peak): the most current the arm may use, 0 = ARMCFG alone */
} arm_motor_t;

typedef struct {
    int64_t position_counts;   /* motor-side counts, 16384 per motor turn */
    float omega;               /* output rad/s, filtered */
    float bus_v;               /* DC bus, 0 = unknown */
    bool feedback_valid;
} arm_input_t;

typedef struct {
    float iq, id;              /* A */
    uint32_t fault;            /* MOTOR_FAULT_* bit to latch, 0 = none */
    bool release;              /* brake step: the arm is still, power off */
} arm_output_t;

typedef enum { ARM_REQ_NONE = 0, ARM_REQ_CAL, ARM_REQ_MOVE, ARM_REQ_HOLD, ARM_REQ_SWING,
               ARM_REQ_BACKLASH } arm_request_t;

/* joint_arm_request() results. */
#define ARM_OK              0
#define ARM_ERR_NOT_CAL     1
#define ARM_ERR_RANGE       2
#define ARM_ERR_BUSY        3
#define ARM_ERR_CURRENT     4
#define ARM_ERR_LOAD        5   /* ARMBL: the load is too light to show the gear teeth */

/* Backlash measurement (ARMBL), with the load hanging at the bottom: the
 * rotor is driven slowly back and forth across the play, each stroke on
 * until the load is lifted about 2.5 deg past the far flank. Going out and
 * coming back at one rotor angle, the friction changes sign and the load's
 * weight does not: the mean of the two currents is the weight alone, zero
 * inside the play and G sin(angle past the flank) beyond it. Where a line
 * through each side's means meets zero is that side's flank. A seek stroke
 * and a first full one, then each stroke with the one before: ARM_BL_STROKES
 * values. */
#define ARM_BL_STROKES      6U
#define ARM_BL_SAMPLES      1000U /* 25 deg of travel */
#define ARM_BL_SMOOTH       13U   /* means averaged: 0.33 deg, the bench gear's 0.3 deg ripple */
typedef enum {
    ARM_BL_FAIL_NONE = 0,
    ARM_BL_FAIL_CONTACT = 1,      /* no tooth flank within the stroke limit */
    ARM_BL_FAIL_DATA = 2,         /* too few clean strokes */
    ARM_BL_FAIL_ABORT = 3         /* STOP, a fault or another command */
} arm_bl_fail_t;

typedef struct {
    int32_t backlash_mdeg;        /* -1: this pair gave no value */
    int16_t free_ma;              /* the stroke's current passing the bottom (its friction in the play) */
    uint16_t ripple_ma;           /* rms of the mean currents about the flank lines */
    uint16_t leave_n;             /* points in the smaller of the two flank lines */
    int8_t dir;
    uint8_t bad_at;               /* 0 good; 1 no overlap; 2 / 3 too few points on the + / - flank;
                                   * 4 slope not the load's; 5 result outside 0..25 deg */
} arm_bl_stroke_t;

typedef struct {
    uint8_t phase, stroke;        /* stroke 0: the seek stroke */
    int8_t dir;
    bool pending;                 /* to the bottom first, then measure */
    float home;                   /* rad: the bottom it measures at (the nearest one) */
    uint32_t since;
    float i_lift, i_cap, free_ref;
    float x_start;                /* rad along dir */
    float acc_x, acc_y;           /* 20 ms means: when to turn */
    uint16_t acc_n;
    float f_sum, f_ref;           /* current along dir passing the bottom (the friction in the play) */
    uint16_t f_n;
    bool above;                   /* over the turning current since above_x (rad along dir) */
    float above_x;
    float sp_x, sp_y, sp_n;       /* the stored sample being summed */
    /* this stroke's samples and the last one's: rad, A (signed, not along dir), one per 0.025 deg */
    uint8_t cur;
    int8_t sdir[2];
    uint16_t n[2];
    float x[2][ARM_BL_SAMPLES], y[2][ARM_BL_SAMPLES];
    /* the pair's analysis: a few samples per step (the 2 kHz step runs in the ISR) */
    uint8_t pass;
    uint16_t k, j;
    float u_lo, u_hi;             /* the overlap used, along the last stroke */
    float thr;                    /* A: a mean beyond this is on a flank */
    float amax, amin;             /* the smoothed means' extremes: each line takes the outer half */
    float sm_x[ARM_BL_SMOOTH], sm_m[ARM_BL_SMOOTH]; /* the last means: their running average */
    float sm_sum;
    uint8_t sm_n, sm_i;
    float fp[6], fm[6];           /* + / - flank sums: n, x, a, xx, xa, aa */
    /* result */
    arm_bl_stroke_t strokes[ARM_BL_STROKES];
    uint8_t done;                 /* pairs analysed */
    uint8_t valid;
    int32_t result_mdeg, spread_mdeg; /* -1: none */
    arm_bl_fail_t fail;
} arm_bl_t;

typedef struct {
    int32_t result_mdeg, spread_mdeg;
    uint8_t valid, done;
    arm_bl_fail_t fail;
    arm_bl_stroke_t strokes[ARM_BL_STROKES];
} arm_bl_report_t;

typedef struct {
    arm_state_t state;
    arm_fail_t fail;
    arm_bridge_t bridge;
    uint8_t progress;
    bool ok;                   /* model ready and zero valid */
    bool swinging;             /* ARMSWING: going back and forth */
    int32_t angle_mdeg, target_mdeg, velocity_mdps, error_mdeg;
    uint32_t settle_ms, moves;
    int32_t backlash_mdeg, backlash_spread_mdeg; /* ARMBL result, -1: none */
    uint8_t backlash_valid;    /* pairs in the result */
    arm_bl_fail_t backlash_fail;
} arm_status_t;

/* Store image (arm_store.c); sizes are fixed by static asserts. */
typedef struct {
    uint32_t uid[3];
    uint16_t motor, flags;       /* flags bit 0: down zero valid */
    int64_t down_counts;
    arm_config_t config;
    int32_t load_g, load_mm;
    uint32_t reserved;
    arm_set_t sets[ARM_SET_COUNT];
} arm_store_data_t;
#define ARM_STORE_ZERO_VALID 1U

typedef struct {
    /* persistent */
    arm_config_t config;       /* ARMCFG */
    arm_config_t live;         /* in effect: latched when a move or calibration starts */
    arm_set_t sets[ARM_SET_COUNT];
    int64_t down_counts;
    bool zero_valid, zero_stored;
    int32_t load_g, load_mm;
    int8_t active;             /* set index, -1 none */
    uint16_t stored_motor;
    /* motor */
    arm_motor_t motor;
    float counts_per_rad;
    /* live model */
    arm_model_t model;
    bool model_ready;
    /* control */
    arm_state_t state;
    arm_fail_t fail;
    uint8_t progress;
    bool running, braking;
    bool cal_from_rest;        /* ARMCAL asked with the bridge off: the arm hangs down (the caller clears it otherwise) */
    bool stop_wanted;          /* calibration failed: the foreground brakes the arm down */
    arm_request_t request;
    float request_target, request_target_b;
    bool swinging;             /* ARMSWING: on to the other end at each end */
    float swing_a, swing_b;
    float phi, omega, iq, id;
    float omega_slow;          /* omega low-passed: the damping a low gear cannot take on omega */
    float v_ref_slow;          /* v_ref through the same low-pass (compared with omega_slow) */
    float dec_brake;           /* rad/s^2 the reference brakes with right now (ARMHOLD plans with it) */
    bool stopping;             /* braking to the target: keep at it until the target (no re-acceleration) */
    float ipd_out;             /* PD current after the quiet-hold low-pass */
    float quiet;               /* 0..1: how far the quiet-hold low-pass acts this step */
    bool quiet_on;             /* in quiet hold (entered below 0.5 deg / 2.5 deg/s, left above 1 / 5) */
    float i_hold;              /* A: integral of the hold error (locks the held position against a push) */
    float p_ref, v_ref, a_ref, target; /* what the arm follows: the plan below, averaged */
    bool traj_active;          /* until the averaged reference stands on the target */
    float plan_p, plan_v, plan_a, plan_step; /* the planner; its last step (rad) */
    bool plan_active;
    int32_t soft[ARM_SOFT_STEPS]; /* the plan's last steps, 2^-30 rad */
    int64_t soft_sum, soft_lag;   /* their sum; the plan less the reference, times ARM_SOFT_STEPS */
    uint16_t soft_i, soft_n, soft_left; /* next slot; steps stored; until only zeros are left */
    float soft_snap;           /* rad: the plan's last hop onto its target, faded in */
    float soft_clock;          /* the governor's slowed time */
    uint16_t lag_steps, fast_steps;
    /* regen */
    float v0, id_volt;
    /* ARMCFG dump load: handed regen from the start, counted by the limits
     * only once seen taking it (each start of arm control, each new value) */
    bool dump_ok;              /* seen taking regen with the bus flat */
    bool dump_ok_plan;         /* dump_ok as the limits use it (not changed in a stop) */
    bool dump_doubt;           /* the bus rose while it was handed regen: not there, hand it none */
    uint16_t bus_high_steps;
    float dump_seen;           /* s of regen handed to it with the bus flat */
    /* arrival */
    bool arrived;
    uint16_t still_steps;
    float still_phi;            /* where the still run started */
    uint16_t lock_steps;       /* steps the lock pushed hard without getting the arm back */
    uint32_t steps, traj_end_step;
    float move_start, peak_omega, overshoot, move_dir;
    int32_t last_error_mdeg;
    uint32_t last_settle_ms;
    /* learning: sums over the middle of a move, r*x and x*x for gs gc fp fn b, then j */
    float learn_rx[6], learn_xx[6];
    float learn_xa[5];         /* x*a_ref: takes the inertia's error out (learn_update) */
    uint32_t learn_n;
    /* calibration */
    uint8_t cal_phase;
    uint32_t cal_since;
    float cal_start, cal_gnom, cal_jnom;
    float ata[4][4], atb[4];
    uint32_t cal_npos, cal_nneg, cal_clipped;
    /* brake */
    uint32_t brake_steps, brake_still;
    float brake_iq, brake_omega; /* current and speed when the brake took over */
    /* log */
    arm_log_t log[ARM_LOG_SIZE];
    uint8_t log_head, log_count;
    /* persistence requests for the foreground */
    bool save_pending;
    uint16_t moves_since_save;
    arm_bl_t bl;               /* ARMBL */
} arm_t;

typedef struct {
    int32_t load_g, load_mm;
    arm_model_t model;
    float kt;                  /* N m/A at the output, 0 if not calibrated */
    int64_t down_counts;
    arm_config_t config;
    float i_max;               /* A: the motor's current ceiling (ARMCFG cur above it does nothing) */
    bool zero_valid, model_ready;
} arm_report_t;

void joint_arm_init(arm_t *a);
void joint_arm_report(const arm_t *a, arm_report_t *r);
/* On a confirmed MOTOR n. A different model than the stored data clears it. */
void joint_arm_set_motor(arm_t *a, const arm_motor_t *motor);
/* Load g 0..20000, mm 0..1000. Refused while the arm controller runs. */
bool joint_arm_set_load(arm_t *a, int32_t grams, int32_t millimeters);
bool joint_arm_set_config(arm_t *a, const arm_config_t *config);
void joint_arm_forget(arm_t *a);
/* Angle and speed for the status while the arm controller is off. */
void joint_arm_observe(arm_t *a, int64_t position_counts, float omega);
/* Coordinates changed under the arm (ZEROPOS, homing): the zero is gone. */
void joint_arm_invalidate_zero(arm_t *a);
/* Position memory restored at boot: the stored zero is valid again. */
void joint_arm_restore_zero(arm_t *a, bool position_restored);
/* Commands. MOVE target in mdeg. Checked here, carried out by the step. */
int joint_arm_request(arm_t *a, arm_request_t request, int32_t target_mdeg);
/* Back and forth between a and b (mdeg), first to a, until another request,
 * STOP or a fault. */
int joint_arm_swing(arm_t *a, int32_t a_mdeg, int32_t b_mdeg);
/* The motor loop enters / leaves arm mode. */
void joint_arm_enter(arm_t *a, const arm_input_t *in);
void joint_arm_leave(arm_t *a, bool aborted);
void joint_arm_step(arm_t *a, const arm_input_t *in, arm_output_t *out);
/* Damping brake after STOP or a soft fault; out->release when still. */
void joint_arm_brake_start(arm_t *a, const arm_input_t *in);
void joint_arm_brake_step(arm_t *a, const arm_input_t *in, arm_output_t *out);
void joint_arm_brake_end(arm_t *a);
void joint_arm_status(const arm_t *a, arm_status_t *s);
void joint_arm_backlash_report(const arm_t *a, arm_bl_report_t *r);
/* A: the current limit in effect (ARMCFG's, at most the motor's). */
float joint_arm_current_limit(const arm_t *a);
/* The motor's current limit (A) for the arm: the ICC/ICP setting, applied while stopped. */
void joint_arm_set_current_max(arm_t *a, float amps);
/* Effective torque constant at the output, N m/A; 0 if not calibrated. */
float joint_arm_kt(const arm_t *a);
int32_t joint_arm_angle_mdeg(const arm_t *a, int64_t position_counts);
void joint_arm_export(const arm_t *a, arm_store_data_t *d, const uint32_t uid[3]);
bool joint_arm_import(arm_t *a, const arm_store_data_t *d, const uint32_t uid[3]);
bool joint_arm_store_data_valid(const arm_store_data_t *d);
#endif
