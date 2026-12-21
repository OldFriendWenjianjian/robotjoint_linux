/* Swing-arm controller against a simulated pendulum, gearbox friction,
 * encoder quantization, current loop lag and a 470 uF bus that the supply
 * cannot sink. Also the ARM text commands and the arm store. */
#include "test.h"
#include "joint_arm.h"
#include "arm_store.h"
#include "joint_command.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979
#define DEGR (PI / 180.0)

typedef struct {
    /* plant truth */
    double theta, omega;          /* output rad (0 = hanging), rad/s */
    double moment;                /* kg m: beam + load */
    double inertia;               /* kg m^2 at the output */
    double kt;                    /* N m/A at the output (with efficiency) */
    double coulomb, stiction, viscous;
    double offset;                /* counts origin vs true bottom, rad */
    double iq, id;                /* actual currents */
    double gear, ktm, rph;        /* motor: ratio, datasheet N m/A (peak), phase ohm */
    double rotor;                 /* kg m^2: rotor inertia at the output */
    double backlash;              /* rad at the output; > 0: rotor and arm are two masses */
    double tooth_damping;         /* N m s/rad in the tooth contact (default 1) */
    double tooth_k;               /* N m/rad of the tooth contact (default 3000; a soft gear less) */
    double current_tau;           /* s: current loop lag (default 0.25 ms) */
    double theta_r, omega_r;      /* rotor at the output (two-mass), the encoder side */
    double bus, bus_max, supply;
    double dump;                  /* W a dump load on the supply takes (what is left of it the supply sources) */
    double dump_on_v;             /* > 0: an electronic load: takes up to dump W, only to hold the bus at this */
    double stop_deg;              /* > 0: a hard stop at this angle */
    double push;                  /* N m on the arm from outside (a hand) */
    double id_torque;             /* extra torque per Iq, per A of |Id| (UE9017 100-6: ~6 %) */
    double load_friction;         /* gear friction per N m of gravity load (bench: ~0.12) */
    double rotor_coulomb;         /* N m at the output: friction on the rotor side of the backlash */
    double rotor_stiction;        /* N m: to break the rotor loose (> rotor_coulomb: it sticks and slips) */
    double cogging;               /* N m at the output: rotor-side ripple, cog_per_rev per motor turn */
    double cog_per_rev;
    int flank;                    /* backlash: tooth flank last in contact (+1 / -1) */
    unsigned flank_changes;       /* times the rotor crossed the backlash to the other flank */
    /* sensing */
    int64_t history[8];
    unsigned tick;
} plant_t;

static arm_motor_t ue6815(void)
{
    return (arm_motor_t){0.15f / 1.41421356f, 0.55f, 2.9e-5f, 36U, 4U, 10.0f};
}

static arm_motor_t ue9017_6(void)
{
    return (arm_motor_t){0.16f / 1.41421356f, 0.1845f, 1.02e-4f, 6U, 1U, 25.0f};
}

static arm_motor_t ue9017_36(void)
{
    return (arm_motor_t){0.16f / 1.41421356f, 0.1845f, 1.02e-4f, 36U, 2U, 25.0f};
}

static arm_motor_t ue6815_6(void)
{
    return (arm_motor_t){0.15f / 1.41421356f, 0.55f, 2.9e-5f, 6U, 3U, 10.0f};
}

static void plant_init(plant_t *p, const arm_motor_t *motor, double grams, double mm, double efficiency,
                       double offset_deg)
{
    memset(p, 0, sizeof(*p));
    double m = grams / 1000.0, d = mm / 1000.0;
    p->gear = motor->gear;
    p->ktm = motor->kt_motor;
    p->rph = motor->r_phase;
    p->moment = 1.1497 * 0.336 + m * d;
    p->rotor = motor->rotor_j * p->gear * p->gear;
    p->inertia = 0.1774 + m * d * d + p->rotor;
    p->kt = p->ktm * p->gear * efficiency;
    p->coulomb = 0.35;
    p->stiction = 0.5;
    p->viscous = 0.08;
    p->offset = offset_deg * DEGR;
    p->bus = p->bus_max = p->supply = 24.0;
}

static int64_t plant_counts(const plant_t *p)
{
    double encoder = p->backlash > 0.0 ? p->theta_r : p->theta;
    return (int64_t)floor((encoder - p->offset) * p->gear * 16384.0 / (2.0 * PI));
}

/* 20 kHz plant step with a 0.25 ms current loop. */
static void plant_step(plant_t *p, double iq_ref, double id_ref)
{
    const double dt = 1.0 / 20000.0, tau = p->current_tau > 0.0 ? p->current_tau : 0.00025;
    p->iq += (iq_ref - p->iq) * dt / tau;
    p->id += (id_ref - p->id) * dt / tau;
    double kt = p->kt * (1.0 + p->id_torque * fabs(p->id));
    double drive = kt * p->iq - 9.80665 * p->moment * sin(p->theta);
    if (p->backlash > 0.0) {
        /* Rotor and arm meet through the gear teeth: a stiff contact outside
         * the backlash, nothing inside it. */
        double half = 0.5 * p->backlash, gap = p->theta_r - p->theta;
        double dead = gap > half ? gap - half : (gap < -half ? gap + half : 0.0);
        int side = dead > 0.0 ? 1 : (dead < 0.0 ? -1 : 0);
        if (side != 0) {
            if (p->flank != 0 && side != p->flank) { ++p->flank_changes; }
            p->flank = side;
        }
        double k = p->tooth_k > 0.0 ? p->tooth_k : 3000.0;
        double tooth = dead != 0.0 ? k * dead + p->tooth_damping * (p->omega_r - p->omega) : 0.0;
        double net = kt * p->iq - tooth - 0.002 * p->omega_r -
            p->cogging * sin(p->cog_per_rev * p->gear * p->theta_r);
        double rotor_hold = p->rotor_stiction > p->rotor_coulomb ? p->rotor_stiction : p->rotor_coulomb;
        if (p->rotor_coulomb > 0.0 && fabs(p->omega_r) < 1e-4 && fabs(net) <= rotor_hold) {
            p->omega_r = 0.0; /* sticks */
        } else {
            double dir = fabs(p->omega_r) >= 1e-4 ? (p->omega_r > 0 ? 1.0 : -1.0) : (net > 0 ? 1.0 : -1.0);
            double next = p->omega_r + (net - dir * p->rotor_coulomb) / p->rotor * dt;
            if (p->rotor_coulomb > 0.0 && fabs(p->omega_r) >= 1e-4 && next * p->omega_r < 0.0) { next = 0.0; }
            p->omega_r = next;
        }
        p->theta_r += p->omega_r * dt;
        drive = tooth - 9.80665 * p->moment * sin(p->theta);
    }
    drive += p->push;
    double grip = p->load_friction * fabs(9.80665 * p->moment * sin(p->theta));
    if (fabs(p->omega) < 1e-4 && fabs(drive) <= p->stiction + grip) {
        p->omega = 0.0;
    } else {
        double dir = fabs(p->omega) >= 1e-4 ? (p->omega > 0 ? 1.0 : -1.0) : (drive > 0 ? 1.0 : -1.0);
        double next = p->omega + (drive - dir * (p->coulomb + grip) - p->viscous * p->omega) / p->inertia * dt;
        if (fabs(p->omega) >= 1e-4 && next * p->omega < 0.0) { next = 0.0; } /* friction stops it */
        p->omega = next;
    }
    p->theta += p->omega * dt;
    if (p->stop_deg > 0.0 && p->theta > p->stop_deg * DEGR) {
        p->theta = p->stop_deg * DEGR;
        if (p->omega > 0.0) { p->omega = 0.0; }
    }
    /* Bus: electrical power into the motor; the supply only sources. */
    double wm = (p->backlash > 0.0 ? p->omega_r : p->omega) * p->gear;
    double power = p->ktm * p->iq * wm + 1.5 * p->rph * (p->iq * p->iq + p->id * p->id) + 1.0;
    double energy = 0.5 * 470e-6 * p->bus * p->bus - (power + (p->dump_on_v > 0.0 ? 0.0 : p->dump)) * dt;
    double floor_energy = 0.5 * 470e-6 * p->supply * p->supply;
    if (energy < floor_energy) { energy = floor_energy; }
    if (p->dump_on_v > 0.0) {
        double over = energy - 0.5 * 470e-6 * p->dump_on_v * p->dump_on_v;
        if (over > 0.0) { energy -= fmin(over, p->dump * dt); }
    }
    p->bus = sqrt(2.0 * energy / 470e-6);
    if (p->bus > p->bus_max) { p->bus_max = p->bus; }
}

typedef struct {
    arm_t arm;
    plant_t plant;
    double time;
    double max_abs_iq, max_abs_id;
    uint32_t faults;
    bool braking;
    unsigned stops;               /* foreground STOPs after a failed fit */
} rig_t;

static arm_input_t sense(rig_t *r)
{
    plant_t *p = &r->plant;
    int64_t now = plant_counts(p);
    /* 2 ms window over the 0.5 ms control samples (4 samples). */
    int64_t old = p->history[p->tick % 4U];
    p->history[p->tick % 4U] = now;
    ++p->tick;
    double omega = p->tick > 4U ? (double)(now - old) / 0.002 * 2.0 * PI / (16384.0 * p->gear) : 0.0;
    return (arm_input_t){now, (float)omega, (float)p->bus, p->tick > 4U};
}

static void rig_init_motor(rig_t *r, arm_motor_t m, double grams, double mm, double efficiency, double offset_deg)
{
    memset(r, 0, sizeof(*r));
    joint_arm_init(&r->arm);
    joint_arm_set_motor(&r->arm, &m);
    plant_init(&r->plant, &m, grams, mm, efficiency, offset_deg);
    r->plant.theta = 0.0; /* hanging at the true bottom */
}

/* Two-mass plant: the rotor sits behind the gear backlash, the encoder on the rotor. */
static void plant_backlash(plant_t *p, double deg)
{
    p->backlash = deg * DEGR;
    if (p->tooth_damping <= 0.0) { p->tooth_damping = 1.0; }
    p->inertia -= p->rotor;
    p->theta_r = p->theta;
    p->omega_r = p->omega;
}

static void rig_init(rig_t *r, double grams, double mm, double efficiency, double offset_deg)
{
    rig_init_motor(r, ue6815(), grams, mm, efficiency, offset_deg);
}

/* Run for seconds; returns when done() is true or the time is up. */
static void run(rig_t *r, double seconds, bool (*done)(const rig_t *))
{
    double end = r->time + seconds;
    while (r->time < end) {
        arm_input_t in = sense(r);
        arm_output_t out;
        if (r->braking) {
            joint_arm_brake_step(&r->arm, &in, &out);
            if (out.release) { r->braking = false; joint_arm_brake_end(&r->arm); }
        } else {
            joint_arm_step(&r->arm, &in, &out);
        }
        if (out.fault) {
            r->faults |= out.fault;
            joint_arm_leave(&r->arm, true);
            joint_arm_brake_start(&r->arm, &in);
            r->braking = true;
        } else if (!r->braking && r->arm.running && r->arm.stop_wanted) {
            ++r->stops;
            joint_arm_leave(&r->arm, true);
            joint_arm_brake_start(&r->arm, &in);
            r->braking = true;
        }
        if (fabs(out.iq) > r->max_abs_iq) { r->max_abs_iq = fabs(out.iq); }
        if (fabs(out.id) > r->max_abs_id) { r->max_abs_id = fabs(out.id); }
        for (int k = 0; k < 10; ++k) { plant_step(&r->plant, out.iq, out.id); }
        r->time += 0.0005;
        if (done && done(r)) { return; }
    }
}

static bool calibrated(const rig_t *r) { return r->arm.state != ARM_CALIBRATING; }
static bool arrived(const rig_t *r)
{
    return r->arm.state == ARM_HOLDING && r->arm.arrived && !r->arm.traj_active;
}

static void enter(rig_t *r)
{
    arm_input_t in = sense(r);
    joint_arm_enter(&r->arm, &in);
}

static double true_angle_deg(const rig_t *r) { return r->plant.theta / DEGR; }

static void calibrate_and_check(rig_t *r, double grams, double mm)
{
    CHECK(joint_arm_set_load(&r->arm, (int32_t)grams, (int32_t)mm));
    enter(r);
    CHECK_EQ(joint_arm_request(&r->arm, ARM_REQ_CAL, 0), ARM_OK);
    run(r, 0.01, 0);
    CHECK_EQ(r->arm.state, ARM_CALIBRATING);
    run(r, 50.0, calibrated);
    CHECK_EQ(r->arm.state, ARM_HOLDING);
    run(r, 2.0, arrived);
    CHECK_EQ(r->arm.state, ARM_HOLDING);
    CHECK_EQ(r->arm.fail, ARM_FAIL_NONE);
    CHECK(r->arm.zero_valid && r->arm.model_ready);
    double g_true = 9.80665 * r->plant.moment / r->plant.kt;
    CHECK(fabs(r->arm.model.gs - g_true) < 0.08 * g_true);
    /* Hangs at the true bottom after the return (zero offset found). */
    CHECK(fabs(true_angle_deg(r)) < 1.0);
    arm_status_t s;
    joint_arm_status(&r->arm, &s);
    CHECK(s.ok);
    CHECK_EQ(s.progress, 100);
    CHECK_EQ(r->faults, 0);
}

static void move_and_check(rig_t *r, int32_t target_mdeg, double max_seconds)
{
    double start = r->time;
    double v = (double)r->arm.config.vmax;
    (void)v;
    CHECK_EQ(joint_arm_request(&r->arm, ARM_REQ_MOVE, target_mdeg), ARM_OK);
    run(r, 0.01, 0);
    run(r, max_seconds, arrived);
    double elapsed = r->time - start;
    double err = true_angle_deg(r) - target_mdeg / 1000.0;
    CHECK(arrived(r));
    CHECK(fabs(err) < 1.0);
    CHECK(elapsed < max_seconds);
    /* The low gear arrives only in place (the lock pulls it through the
     * gear's stiction first). */
    unsigned settle_max = r->arm.motor.gear < 20U ? 280U : 150U; /* below the 300 ms timeout */
    CHECK(r->arm.last_settle_ms <= settle_max);
    CHECK(r->arm.overshoot < 2.0 * DEGR);
    CHECK_EQ(r->faults, 0);
    if (fabs(err) >= 1.0 || r->arm.last_settle_ms > settle_max || r->arm.overshoot >= 2.0 * DEGR) {
        fprintf(stderr, "  move to %d: err %.3f deg (encoder %.3f) settle %u ms overshoot %.3f deg t %.2f s\n",
                (int)target_mdeg, err, r->arm.phi / DEGR - target_mdeg / 1000.0, (unsigned)r->arm.last_settle_ms,
                r->arm.overshoot / DEGR, elapsed);
    }
}

static void test_calibration_and_moves(void)
{
    rig_t r;
    rig_init(&r, 500.0, 300.0, 0.80, 0.0);
    r.plant.offset = 4.0 * DEGR; /* counts origin 4 deg off the true bottom */
    calibrate_and_check(&r, 500.0, 300.0);
    move_and_check(&r, 90000, 2.0);
    move_and_check(&r, -90000, 5.0);
    move_and_check(&r, 180000, 5.0);
    move_and_check(&r, 0, 5.0);
    move_and_check(&r, 360000, 6.0);
    move_and_check(&r, 45000, 8.0);
    CHECK(r.plant.bus_max < 30.0);
    CHECK(r.max_abs_iq <= 10.0 + 1e-3);
    /* Learning ran and kept the model bounded. */
    CHECK(r.arm.active >= 0 && r.arm.sets[r.arm.active].moves >= 5U);
    CHECK_EQ(r.arm.log_count, 6);
    /* Re-target in the middle of a move, no stop first. */
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 135000), ARM_OK);
    run(&r, 0.25, 0);
    CHECK_EQ(r.arm.state, ARM_MOVING);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, -30000), ARM_OK);
    run(&r, 6.0, arrived);
    CHECK(fabs(true_angle_deg(&r) + 30.0) < 1.0);
    /* ARMHOLD while moving brakes to a stop and holds there. */
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 150000), ARM_OK);
    run(&r, 0.4, 0);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_HOLD, 0), ARM_OK);
    run(&r, 2.0, arrived);
    CHECK(arrived(&r));
    double held = true_angle_deg(&r);
    run(&r, 1.0, 0);
    CHECK(fabs(true_angle_deg(&r) - held) < 0.3);
    CHECK(r.plant.bus_max < 30.0);
    CHECK_EQ(r.faults, 0);
    /* 36:1 never uses the quiet hold or the lock. */
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 90000), ARM_OK);
    int quiet_steps = 0;
    for (int k = 0; k < 6000; ++k) {
        run(&r, 0.0005, 0);
        if (r.arm.quiet != 0.0f || r.arm.i_hold != 0.0f) { ++quiet_steps; }
    }
    CHECK(arrived(&r));
    CHECK_EQ(quiet_steps, 0);
}

static void test_heavy_load_regen(void)
{
    /* 2 kg at 400 mm, hard stop from full speed going down: the d-axis
     * current must keep the bus far from the 55 V trip. */
    rig_t r;
    rig_init(&r, 2000.0, 400.0, 0.85, 0.0);
    calibrate_and_check(&r, 2000.0, 400.0);
    arm_config_t c = ARM_CONFIG_DEFAULT;
    c.down = 180U; /* worst case: no descent limit */
    CHECK(joint_arm_set_config(&r.arm, &c));
    move_and_check(&r, 150000, 5.0);
    move_and_check(&r, -150000, 5.0);
    move_and_check(&r, 0, 5.0);
    CHECK(r.plant.bus_max < 40.0);
    CHECK(r.max_abs_id > 0.5);
    if (r.plant.bus_max >= 40.0) { fprintf(stderr, "  heavy bus max %.2f V\n", r.plant.bus_max); }
}

static void test_brake(void)
{
    rig_t r;
    rig_init(&r, 500.0, 300.0, 0.80, 0.0);
    calibrate_and_check(&r, 500.0, 300.0);
    move_and_check(&r, 120000, 3.0);
    /* STOP: damping brake, the arm sinks slowly and the bridge releases. */
    arm_input_t in = sense(&r);
    joint_arm_leave(&r.arm, true);
    joint_arm_brake_start(&r.arm, &in);
    r.braking = true;
    double peak = 0.0;
    double end = r.time + 40.0;
    while (r.braking && r.time < end) {
        run(&r, 0.0005, 0);
        if (fabs(r.plant.omega) > peak) { peak = fabs(r.plant.omega); }
    }
    CHECK(!r.braking);
    CHECK(peak < 40.0 * DEGR);
    CHECK(fabs(true_angle_deg(&r)) < 30.0);
    CHECK(r.plant.bus_max < 30.0);
}

static void test_mismatch_and_requests(void)
{
    rig_t r;
    rig_init(&r, 500.0, 300.0, 0.80, 0.0);
    /* Not calibrated: moves refused. */
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 1000), ARM_ERR_NOT_CAL);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_HOLD, 0), ARM_ERR_NOT_CAL);
    /* The user says 4 kg instead of 0.5 kg: the fit disagrees. */
    CHECK(joint_arm_set_load(&r.arm, 4000, 300));
    enter(&r);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_CAL, 0), ARM_OK);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 0), ARM_ERR_NOT_CAL);
    run(&r, 0.01, 0);
    run(&r, 40.0, calibrated);
    CHECK_EQ(r.arm.state, ARM_CAL_FAILED);
    CHECK_EQ(r.arm.fail, ARM_FAIL_MISMATCH);
    /* The arm is held, then lowered by the brake: never dropped. */
    run(&r, 0.01, 0);
    CHECK_EQ(r.stops, 1);
    CHECK(r.braking);
    CHECK(!r.arm.running);
    CHECK_EQ(r.arm.state, ARM_CAL_FAILED);
    CHECK(!r.arm.zero_valid);
    arm_status_t s;
    joint_arm_status(&r.arm, &s);
    CHECK_EQ(s.state, ARM_CAL_FAILED);
    CHECK(!s.ok);
    /* Range check and load range. */
    CHECK(!joint_arm_set_load(&r.arm, 20001, 0) || r.arm.running);
    joint_arm_leave(&r.arm, false);
    CHECK(!joint_arm_set_load(&r.arm, 20001, 0));
    CHECK(!joint_arm_set_load(&r.arm, 0, 1001));
    CHECK(joint_arm_set_load(&r.arm, 500, 300));
}

static void test_failed_fit_high(void)
{
    /* ARMCAL from 120 deg up (the arm held there, the zero already known)
     * with a wrong load: after the two turns the fit fails up there. The
     * arm must be held and then braked down slowly, not dropped. */
    rig_t r;
    rig_init(&r, 500.0, 300.0, 0.80, 0.0);
    calibrate_and_check(&r, 500.0, 300.0);
    move_and_check(&r, 120000, 3.0);
    joint_arm_leave(&r.arm, false);
    r.arm.sets[r.arm.active].flags = 0U; /* forget the calibration, keep the zero */
    CHECK(joint_arm_set_load(&r.arm, 4000, 300));
    CHECK(!r.arm.model_ready);
    enter(&r);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_CAL, 0), ARM_OK);
    run(&r, 0.01, 0);
    double peak = 0.0;
    double end = r.time + 60.0;
    while (r.time < end && (r.arm.running || r.braking)) {
        run(&r, 0.0005, 0);
        if ((r.arm.state == ARM_CAL_FAILED || r.braking) && fabs(r.plant.omega) > peak) {
            peak = fabs(r.plant.omega);
        }
    }
    CHECK_EQ(r.arm.fail, ARM_FAIL_MISMATCH);
    CHECK_EQ(r.stops, 1);
    CHECK(peak < 40.0 * DEGR);
    CHECK(fabs(true_angle_deg(&r)) < 30.0);
    CHECK_EQ(r.faults, 0);
}

static void test_stall(void)
{
    /* Something blocks the arm at 60 deg: within half a second the arm is a
     * STALL fault and the brake takes over, no endless full current. */
    rig_t r;
    rig_init(&r, 500.0, 300.0, 0.80, 0.0);
    calibrate_and_check(&r, 500.0, 300.0);
    r.plant.stop_deg = 60.0;
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 150000), ARM_OK);
    double start = r.time;
    while (r.time - start < 3.0 && r.faults == 0U) { run(&r, 0.0005, 0); }
    CHECK(r.faults & MOTOR_FAULT_STALL);
    CHECK(r.time - start < 1.5);
    CHECK(r.braking);
    r.plant.stop_deg = 0.0;
    run(&r, 40.0, 0);
    CHECK(!r.braking);
    CHECK(fabs(true_angle_deg(&r)) < 30.0);
}

static void test_heavy_user_load(void)
{
    /* The load on the bench: 2268 g at 600 mm. The old 6 A limit cannot
     * lift it past horizontal: ARMCAL is refused instead of stalling. */
    rig_t r;
    rig_init(&r, 2268.0, 600.0, 0.80, 0.0);
    CHECK(joint_arm_set_load(&r.arm, 2268, 600));
    arm_config_t c = ARM_CONFIG_DEFAULT;
    CHECK_EQ(c.cur, 10000);
    c.cur = 6000U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_CAL, 0), ARM_ERR_CURRENT);
    c.cur = 10000U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    r.plant.bus = r.plant.bus_max = r.plant.supply = 16.0; /* the bench supply */
    calibrate_and_check(&r, 2268.0, 600.0);
    move_and_check(&r, 90000, 5.0);
    move_and_check(&r, 180000, 5.0);
    move_and_check(&r, -90000, 8.0);
    move_and_check(&r, 0, 5.0);
    CHECK(r.plant.bus_max < 24.0);
    if (r.plant.bus_max >= 24.0) { fprintf(stderr, "  user load bus max %.2f V\n", r.plant.bus_max); }
}

static void test_config_latch(void)
{
    /* ARMCFG while holding changes nothing until the next move. */
    rig_t r;
    rig_init(&r, 500.0, 300.0, 0.80, 0.0);
    calibrate_and_check(&r, 500.0, 300.0);
    move_and_check(&r, 90000, 3.0);
    arm_config_t c = ARM_CONFIG_DEFAULT;
    c.cur = 1000U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    CHECK_EQ(r.arm.live.cur, 10000);
    run(&r, 1.0, 0);
    CHECK(fabs(true_angle_deg(&r) - 90.0) < 1.0);
    /* The next move checks the new limit against gravity. */
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 100000), ARM_ERR_CURRENT);
    c.cur = 10000U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    move_and_check(&r, 0, 5.0);
    CHECK_EQ(r.faults, 0);
}

static void test_brake_from_speed(void)
{
    /* STOP at full speed going down with the heavy load: the brake must not
     * pump the bus up (d-axis burn plus softening near the limit). */
    rig_t r;
    rig_init(&r, 2000.0, 400.0, 0.85, 0.0);
    calibrate_and_check(&r, 2000.0, 400.0);
    arm_config_t c = ARM_CONFIG_DEFAULT;
    c.vmax = 300U; c.down = 300U; c.acc = 3000U; c.dec = 3000U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    move_and_check(&r, 180000, 5.0);
    r.plant.bus_max = r.plant.bus;
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, -180000), ARM_OK);
    double peak = 0.0;
    while (r.time < 1e9 && fabs(r.plant.omega) < 150.0 * DEGR && r.arm.running) {
        run(&r, 0.0005, 0);
        if (fabs(r.plant.omega) > peak) { peak = fabs(r.plant.omega); }
        if (r.arm.state == ARM_HOLDING && r.arm.arrived) { break; }
    }
    CHECK(fabs(r.plant.omega) >= 150.0 * DEGR);
    arm_input_t in = sense(&r);
    joint_arm_leave(&r.arm, true);
    joint_arm_brake_start(&r.arm, &in);
    r.braking = true;
    run(&r, 40.0, 0);
    CHECK(!r.braking);
    CHECK(r.plant.bus_max < 40.0);
    if (r.plant.bus_max >= 40.0) { fprintf(stderr, "  fast brake bus max %.2f V\n", r.plant.bus_max); }
}

static void test_speed_change_mid_move(void)
{
    /* AVMAX lowered while the arm runs fast: the next target slows the arm
     * from the old speed, which is no overspeed. */
    rig_t r;
    rig_init(&r, 500.0, 300.0, 0.80, 0.0);
    calibrate_and_check(&r, 500.0, 300.0);
    arm_config_t c = ARM_CONFIG_DEFAULT;
    c.vmax = 360U; c.down = 360U; c.dec = 3000U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 360000), ARM_OK);
    run(&r, 1.3, 0);
    CHECK(fabs(r.plant.omega) > 180.0 * DEGR);
    c.vmax = 60U; c.down = 60U; c.dec = 1000U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 300000), ARM_OK);
    run(&r, 10.0, arrived);
    CHECK_EQ(r.faults, 0);
    CHECK(arrived(&r));
}

static void test_guards(void)
{
    rig_t r;
    rig_init(&r, 500.0, 300.0, 0.80, 0.0);
    calibrate_and_check(&r, 500.0, 300.0);
    move_and_check(&r, 90000, 3.0);
    /* A failed fit waiting for the foreground brake refuses everything. */
    r.arm.stop_wanted = true;
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_CAL, 0), ARM_ERR_BUSY);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 0), ARM_ERR_BUSY);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_HOLD, 0), ARM_ERR_BUSY);
    r.arm.stop_wanted = false;
    /* Speed feedback lost for a moment: the weight stays carried. */
    arm_input_t in = sense(&r);
    in.feedback_valid = false;
    arm_output_t out;
    joint_arm_step(&r.arm, &in, &out);
    double g = r.arm.model.gs * sin(r.arm.phi) + r.arm.model.gc * cos(r.arm.phi);
    CHECK(fabs(out.iq - g) < 0.05 * fabs(g) + 0.02);
    CHECK(fabs(g) > 0.5);
    CHECK_EQ(out.fault, 0);
}

/* Peak downward speed over a move, deg/s. */
static double descent_peak(rig_t *r, int32_t target_mdeg, double seconds)
{
    CHECK_EQ(joint_arm_request(&r->arm, ARM_REQ_MOVE, target_mdeg), ARM_OK);
    double peak = 0.0, end = r->time + seconds;
    while (r->time < end) {
        run(r, 0.005, 0);
        if (sin(r->plant.theta) * r->plant.omega < 0.0 && fabs(r->plant.omega) / DEGR > peak) {
            peak = fabs(r->plant.omega) / DEGR;
        }
        if (arrived(r)) { break; }
    }
    CHECK(arrived(r));
    CHECK(fabs(true_angle_deg(r) - target_mdeg / 1000.0) < 1.0);
    CHECK(r->arm.overshoot < 2.0 * DEGR);
    return peak;
}

static void test_no_regen_descent(void)
{
    /* No descent limit, and nothing back into the supply: the bus may rise
     * no more than a few tenths of a volt on any move. */
    rig_t r;
    /* UE9017 100-6, bare arm, 21 V bench supply, top speed 360 deg/s. */
    rig_init_motor(&r, ue9017_6(), 0.0, 0.0, 0.90, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 21.0;
    calibrate_and_check(&r, 0.0, 0.0);
    arm_config_t c = ARM_CONFIG_DEFAULT;
    CHECK_EQ(c.down, c.vmax); /* no separate descent limit by default */
    c.vmax = c.down = 360U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    r.plant.bus_max = r.plant.bus;
    move_and_check(&r, 180000, 5.0);
    double peak = descent_peak(&r, 0, 6.0);
    move_and_check(&r, -90000, 5.0);
    double peak2 = descent_peak(&r, 0, 6.0);
    /* Over the top: it reaches the top no faster than it may descend. */
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 360000), ARM_OK);
    double over = 0.0, end = r.time + 8.0;
    run(&r, 0.05, 0);
    while (!arrived(&r) && r.time < end) {
        run(&r, 0.0005, 0);
        double ang = fmod(true_angle_deg(&r), 360.0);
        if (fabs(ang - 180.0) < 3.0 && fabs(r.plant.omega) / DEGR > over) { over = fabs(r.plant.omega) / DEGR; }
    }
    CHECK(arrived(&r));
    CHECK(over > 100.0 && over < 1.1 * 231.0); /* 231 deg/s: 70 % of what the windings burn */
    move_and_check(&r, 0, 8.0);
    CHECK(peak > 120.0 && peak2 > 100.0); /* not the old 60 deg/s */
    CHECK(r.plant.bus_max - r.plant.supply < 0.5);
    CHECK(r.max_abs_iq <= 10.0 + 1e-3);
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  UE9017-6 bare arm: descent %.0f / %.0f deg/s, over the top %.0f deg/s, bus +%.2f V, |Id| max %.1f A\n",
            peak, peak2, over, r.plant.bus_max - r.plant.supply, r.max_abs_id);
    /* UE6815 86-36, 2268 g at 600 mm, 16 V bench supply, default speed. */
    rig_init(&r, 2268.0, 600.0, 0.80, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 16.0;
    calibrate_and_check(&r, 2268.0, 600.0);
    r.plant.bus_max = r.plant.bus;
    move_and_check(&r, 180000, 6.0);
    peak = descent_peak(&r, 0, 8.0);
    move_and_check(&r, 90000, 5.0);
    peak2 = descent_peak(&r, -90000, 8.0);
    CHECK(peak > 90.0);
    CHECK(r.plant.bus_max - r.plant.supply < 0.5);
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  UE6815-36 2268 g@600 mm: descent %.0f / %.0f deg/s, bus +%.2f V, |Id| max %.1f A\n",
            peak, peak2, r.plant.bus_max - r.plant.supply, r.max_abs_id);
}

static int g_reaccel; /* steps the reference accelerated again after braking began */

/* Run until arrived; the largest overshoot past the final target, deg. */
static double run_to_arrival(rig_t *r, double seconds)
{
    run(r, 0.0005, 0);
    double end = r->time + seconds, over = 0.0;
    bool braking = false;
    while (!arrived(r) && r->time < end) {
        run(r, 0.0005, 0);
        double o = (true_angle_deg(r) - r->arm.target / DEGR) * r->arm.move_dir;
        if (o > over) { over = o; }
        float a = r->arm.a_ref * r->arm.move_dir;
        if (r->arm.traj_active && a < 0.0f) { braking = true; }
        else if (r->arm.traj_active && braking && a > 0.0f) { ++g_reaccel; }
    }
    return over;
}

static void test_regen_edges(void)
{
    /* Found in review: a hold during a fast descent, targets just past the
     * top and braking a light arm while it climbs fast. None may push the
     * bus up or make the reference jump to zero speed past its target. */
    rig_t r;
    rig_init_motor(&r, ue9017_6(), 0.0, 0.0, 0.90, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 21.0;
    calibrate_and_check(&r, 0.0, 0.0);
    arm_config_t c = ARM_CONFIG_DEFAULT;
    c.vmax = c.down = 360U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    move_and_check(&r, 180000, 5.0);
    r.plant.bus_max = r.plant.bus;
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 0), ARM_OK);
    double end = r.time + 5.0;
    while (true_angle_deg(&r) > 120.0 && r.time < end) { run(&r, 0.0005, 0); }
    double speed = fabs(r.plant.omega) / DEGR;
    g_reaccel = 0;
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_HOLD, 0), ARM_OK);
    double over = run_to_arrival(&r, 5.0);
    CHECK(arrived(&r));
    CHECK(over < 1.5);
    CHECK_EQ(g_reaccel, 0);
    CHECK(fabs(true_angle_deg(&r) - r.arm.target / DEGR) < 0.5);
    CHECK(r.plant.bus_max - r.plant.supply < 0.5);
    fprintf(stderr, "  UE9017-6 hold at 120 deg descending at %.0f deg/s: stops at %.1f deg, overshoot %.2f deg, bus +%.2f V\n",
            speed, true_angle_deg(&r), over, r.plant.bus_max - r.plant.supply);

    /* UE6815 86-36, light load, 360 deg/s: climbs and targets past the top. */
    rig_init(&r, 500.0, 300.0, 0.80, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 16.0;
    calibrate_and_check(&r, 500.0, 300.0);
    c.vmax = c.down = 360U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    r.plant.bus_max = r.plant.bus;
    static const int32_t past[] = {180000, 0, 185000, 0, 200000, 0, -200000, 0, -185000, 0, 360000, 0};
    double worst = 0.0;
    g_reaccel = 0;
    for (size_t k = 0; k < sizeof past / sizeof past[0]; ++k) {
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, past[k]), ARM_OK);
        double o = run_to_arrival(&r, 8.0);
        CHECK(arrived(&r));
        CHECK(fabs(true_angle_deg(&r) - past[k] / 1000.0) < 1.0);
        if (o > worst) { worst = o; }
    }
    CHECK(worst < 2.0);
    CHECK_EQ(g_reaccel, 0); /* a stop never turns back into accelerating (buzz, gear knock) */
    CHECK(r.plant.bus_max - r.plant.supply < 0.5);
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  UE6815-36 500 g@300 mm at 360 deg/s, targets past the top: overshoot %.2f deg, bus +%.2f V, "
            "re-accelerations %d\n", worst, r.plant.bus_max - r.plant.supply, g_reaccel);
    /* Heavier arms at the default speed: climbing stops and stops at the bottom. */
    static const double loads[][2] = {{1000.0, 400.0}, {2268.0, 600.0}};
    for (size_t l = 0; l < 2; ++l) {
        rig_init(&r, loads[l][0], loads[l][1], 0.80, 0.0);
        r.plant.bus = r.plant.bus_max = r.plant.supply = 16.0;
        calibrate_and_check(&r, loads[l][0], loads[l][1]);
        g_reaccel = 0;
        static const int32_t moves[] = {90000, 0, -90000, 0};
        for (size_t k = 0; k < 4; ++k) {
            CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, moves[k]), ARM_OK);
            run_to_arrival(&r, 10.0);
            CHECK(arrived(&r));
        }
        CHECK_EQ(g_reaccel, 0);
        fprintf(stderr, "  UE6815-36 %.0f g@%.0f mm: re-accelerations while stopping %d\n",
                loads[l][0], loads[l][1], g_reaccel);
    }
}

/* Hold for a while and return the commanded current's peak-to-peak, A. */
static double hold_ripple(rig_t *r, double seconds)
{
    double lo = 1e9, hi = -1e9, end = r->time + seconds;
    while (r->time < end) {
        run(r, 0.0005, 0);
        if (r->arm.iq < lo) { lo = r->arm.iq; }
        if (r->arm.iq > hi) { hi = r->arm.iq; }
    }
    return hi - lo;
}

/* UE6815 86-6 with the bare arm (bench 2026-12-08, J-Link). Its rotor is
 * 3.3x lighter per A than the UE9017's. With the 100-6 gains it rang at
 * 85-110 Hz through the whole calibration, Iq slamming between +-10 A, and
 * the fit failed; this plant with 1 deg of backlash rang the same way. With
 * only the raw damping cut it shook at 50 Hz, +-10 A, from the bottom until
 * the overspeed trip, the rotor swinging +-5 deg at the output while the arm
 * stayed: about 10 deg of free play, which this plant with 10 deg
 * reproduces (58 Hz, the trip). Then the brake shook on, +-8 A for a second. */
static void light_rotor_case(double backlash_deg)
{
    rig_t r;
    rig_init_motor(&r, ue6815_6(), 0.0, 0.0, 0.90, 0.0);
    r.plant.tooth_damping = 0.3;
    r.plant.tooth_k = 1000.0;
    r.plant.current_tau = 0.0005;
    plant_backlash(&r.plant, backlash_deg);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 37.0;
    CHECK(joint_arm_set_load(&r.arm, 0, 0));
    enter(&r);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_CAL, 0), ARM_OK);
    run(&r, 1.25, 0);
    double lo = 1e9, hi = -1e9;
    for (double end = r.time + 1.0; r.time < end;) { /* turning at 60 deg/s */
        run(&r, 0.0005, 0);
        if (r.arm.iq < lo) { lo = r.arm.iq; }
        if (r.arm.iq > hi) { hi = r.arm.iq; }
    }
    CHECK_EQ(r.arm.state, ARM_CALIBRATING);
    run(&r, 50.0, calibrated);
    CHECK_EQ(r.arm.state, ARM_HOLDING);
    CHECK_EQ(r.arm.fail, ARM_FAIL_NONE);
    CHECK_EQ(r.faults, 0);
    double cal_iq = r.max_abs_iq;
    CHECK(hi - lo < 5.0);   /* gravity and friction over 60 deg: ~3.5-4 A; ringing: 20 A */
    CHECK(cal_iq < 9.0);
    double ripple = backlash_deg > 2.0 ? 1.0 : 0.6;
    run(&r, 1.0, 0);
    double bottom = hold_ripple(&r, 1.0);
    CHECK(bottom < ripple);
    double side = 0.0;
    /* +-60 deg: past ~80 deg the bare arm needs more than the planned 85 % of 10 A here. */
    static const int32_t targets[] = {60000, 0, -60000, 0};
    for (size_t k = 0; k < sizeof targets / sizeof targets[0]; ++k) {
        if (backlash_deg < 2.0) {
            move_and_check(&r, targets[k], 5.0);
        } else {
            /* The encoder sees the rotor: the arm rests anywhere in the play. */
            CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, targets[k]), ARM_OK);
            run(&r, 0.01, 0);
            run(&r, 5.0, arrived);
            CHECK(arrived(&r));
            CHECK(fabs(r.arm.phi / DEGR - targets[k] / 1000.0) < 1.0);
            CHECK(r.arm.overshoot < 2.0 * DEGR);
        }
        double held = hold_ripple(&r, 0.5);
        if (held > side) { side = held; }
        /* half the backlash, plus gear compliance */
        CHECK(fabs(true_angle_deg(&r) - targets[k] / 1000.0) < 0.5 * backlash_deg + 0.6);
    }
    CHECK(side < ripple);
    CHECK_EQ(r.faults, 0);
    /* STOP at 60 deg: the brake (within the rotor caps) lowers the arm. */
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 60000), ARM_OK);
    run(&r, 0.01, 0);
    run(&r, 5.0, arrived);
    CHECK(arrived(&r));
    arm_input_t in = sense(&r);
    joint_arm_leave(&r.arm, true);
    joint_arm_brake_start(&r.arm, &in);
    r.braking = true;
    double fastest = 0.0, bus = 0.0, t0 = r.time;
    while (r.braking && r.time < t0 + 10.0) {
        run(&r, 0.005, 0);
        if (fabs(r.plant.omega) / DEGR > fastest) { fastest = fabs(r.plant.omega) / DEGR; }
        if (r.plant.bus > bus) { bus = r.plant.bus; }
    }
    CHECK(!r.braking);
    CHECK(fastest < 120.0);
    CHECK(bus < r.plant.supply + 1.0);
    CHECK(fabs(true_angle_deg(&r)) < 10.0 + 0.5 * backlash_deg);
    double brake_s = r.time - t0;
    /* The bench fault: the brake starts with the rotor whipping at the bottom. */
    r.plant.omega_r = 2000.0 * DEGR;
    in = sense(&r);
    joint_arm_leave(&r.arm, true);
    joint_arm_brake_start(&r.arm, &in);
    r.braking = true;
    run(&r, 0.1, 0);
    double late = 0.0;
    for (double end = r.time + 0.3; r.time < end && r.braking;) {
        run(&r, 0.0005, 0);
        if (fabs(r.arm.iq) > late) { late = fabs(r.arm.iq); }
    }
    CHECK(late < 1.0);
    run(&r, 5.0, 0);
    CHECK(!r.braking);
    fprintf(stderr, "  UE6815-6 soft gear, %.0f deg backlash: Iq %.1f A p-p turning, |Iq| max %.1f A (calibration), "
            "hold ripple %.2f A (bottom) %.2f A (after moves), STOP at 60 deg: fastest %.0f deg/s, %.1f s; "
            "brake on a whipping rotor %.2f A after 0.1 s\n",
            backlash_deg, hi - lo, cal_iq, bottom, side, fastest, brake_s, late);
}

static void test_light_rotor_soft_gear(void)
{
    light_rotor_case(1.0);
    light_rotor_case(10.0);
}

static void test_arrival_no_creep(void)
{
    /* UE9017 100-6 with gear friction growing with the load (bench: the
     * arm stopped 0.25-0.35 deg short at 45-135 deg, then the lock pulled
     * it in over 1-3 s). It must arrive in place and then not move. */
    rig_t r;
    rig_init_motor(&r, ue9017_6(), 0.0, 0.0, 0.90, 0.0);
    plant_backlash(&r.plant, 0.3);
    r.plant.load_friction = 0.12;
    r.plant.bus = r.plant.bus_max = r.plant.supply = 21.0;
    calibrate_and_check(&r, 0.0, 0.0);
    arm_config_t c = r.arm.config;
    c.vmax = c.down = 360U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    static const int32_t targets[] = {45000, 0, 90000, 0, 135000, 0, -45000, 0, -90000, 0};
    double worst_err = 0.0, worst_creep = 0.0, worst_settle = 0.0, worst_lag = 0.0, worst_land = 0.0;
    for (size_t k = 0; k < sizeof targets / sizeof targets[0]; ++k) {
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, targets[k]), ARM_OK);
        run(&r, 0.0005, 0);
        while (r.arm.traj_active && r.time < 600.0) {
            run(&r, 0.0005, 0);
            double lag = fabs(r.arm.p_ref - r.arm.phi) / DEGR;
            if (lag > worst_lag) { worst_lag = lag; }
            /* The last of the stop (below 60 deg/s): the arm must be with
             * the reference when it ends (0.6 deg behind on the bench: it
             * stopped short, then crept). */
            if (r.arm.stopping && fabs(r.arm.v_ref) < 60.0 * DEGR && lag > worst_land) { worst_land = lag; }
        }
        run(&r, 8.0, arrived);
        CHECK(arrived(&r));
        double at = r.arm.phi / DEGR, err = fabs(at - targets[k] / 1000.0);
        double creep = 0.0;
        for (double end = r.time + 2.0; r.time < end;) {
            run(&r, 0.0005, 0);
            double d = fabs(r.arm.phi / DEGR - at);
            if (d > creep) { creep = d; }
        }
        if (err > worst_err) { worst_err = err; }
        if (creep > worst_creep) { worst_creep = creep; }
        if (r.arm.last_settle_ms > worst_settle) { worst_settle = r.arm.last_settle_ms; }
    }
    CHECK(worst_lag < 0.6);  /* while moving: full-current starts lag a little */
    CHECK(worst_land < 0.4);
    CHECK(worst_err < 0.15);  /* in place (ARM_IN_PLACE): gravity braking a rise leaves the
                                * gear friction at 90 deg (not modelled) ~0.05 deg more */
    CHECK(worst_creep < 0.04); /* the friction learned on 45 deg moves is not that of 90 */
    CHECK(worst_settle < 280.0); /* in place, not the 300 ms timeout */
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  load friction 0.12: worst lag moving %.3f deg (stopping %.3f), error at arrival %.3f deg, "
            "creep after it %.3f deg, settle %.0f ms\n", worst_lag, worst_land, worst_err, worst_creep, worst_settle);
}

/* Move to target_mdeg (optionally ARMHOLD hold_after s into it); the
 * largest one-step change of the reference speed, deg/s (a stop that runs
 * out of distance jumps to zero speed: tens of deg/s in one step). */
static double move_watch_jump(rig_t *r, int32_t target_mdeg, double hold_after)
{
    CHECK_EQ(joint_arm_request(&r->arm, ARM_REQ_MOVE, target_mdeg), ARM_OK);
    double start = r->time, jump = 0.0, last = r->arm.v_ref;
    bool held = hold_after < 0.0;
    while (r->time < start + 8.0 && !(r->arm.traj_active == false && r->time > start + 0.01 && arrived(r))) {
        if (!held && r->time >= start + hold_after) {
            CHECK_EQ(joint_arm_request(&r->arm, ARM_REQ_HOLD, 0), ARM_OK);
            held = true;
        }
        run(r, 0.0005, 0);
        double dv = fabs(r->arm.v_ref - last) / DEGR;
        if (dv > jump) { jump = dv; }
        last = r->arm.v_ref;
    }
    CHECK(arrived(r));
    return jump;
}

static void test_no_speed_jump(void)
{
    /* Found in review (UE9017 100-6 bare arm, 0.3 deg backlash): the
     * reference jumped to zero speed 1-7 deg past a point it could not stop
     * at (10 A, the rotor across the backlash) on an ARMHOLD while rising,
     * over the top at 360 deg/s, and with a low ADEC. A step changes the
     * speed by at most dec * 0.5 ms (1.5 deg/s at 3000 deg/s^2). */
    rig_t r;
    rig_init_motor(&r, ue9017_6(), 0.0, 0.0, 0.90, 0.0);
    plant_backlash(&r.plant, 0.3);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 21.0;
    calibrate_and_check(&r, 0.0, 0.0);
    arm_config_t c = ARM_CONFIG_DEFAULT;
    CHECK(joint_arm_set_config(&r.arm, &c));
    double worst_hold = 0.0;
    for (double t = 0.07; t < 0.28; t += 0.04) {
        double j = move_watch_jump(&r, -120000, t);
        if (j > worst_hold) { worst_hold = j; }
        (void)move_watch_jump(&r, 0, -1.0);
    }
    c.vmax = c.down = 360U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    (void)move_watch_jump(&r, 165000, -1.0);
    double top = move_watch_jump(&r, 270000, -1.0);
    (void)move_watch_jump(&r, 0, -1.0);
    c = (arm_config_t)ARM_CONFIG_DEFAULT;
    c.acc = c.dec = 300U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    (void)move_watch_jump(&r, -120000, -1.0);
    double low = move_watch_jump(&r, 60000, -1.0);
    (void)move_watch_jump(&r, 0, -1.0);
    CHECK(worst_hold < 5.0);
    CHECK(top < 5.0);
    CHECK(low < 5.0);
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  UE9017-6 largest speed step: ARMHOLD rising %.1f, over the top %.1f, ADEC 300 %.1f deg/s\n",
            worst_hold, top, low);
}

static void test_learning_with_id(void)
{
    /* UE9017 100-6 at 360 deg/s: the rises hardly cruise, the descents do,
     * with Id burning what they generate, and Id gives ~6 % more torque per
     * A of Iq per A of Id (bench). Learning from those samples read a
     * lighter arm: G 6.0 -> 4.8 A on the bench, every hold arrived short
     * and crept into place. The learned gravity must stay. */
    rig_t r;
    rig_init_motor(&r, ue9017_6(), 0.0, 0.0, 0.90, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 21.0;
    r.plant.id_torque = 0.06;
    calibrate_and_check(&r, 0.0, 0.0);
    double g0 = hypot(r.arm.model.gs, r.arm.model.gc);
    arm_config_t c = r.arm.config;
    c.vmax = c.down = 360U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    static const int32_t targets[] = {90000, 0, 180000, 0, -90000, 0, -180000, 0, 360000, 0};
    for (int round = 0; round < 3; ++round) {
        for (size_t k = 0; k < sizeof targets / sizeof targets[0]; ++k) {
            move_and_check(&r, targets[k], 8.0);
            run(&r, 0.3, 0);
        }
    }
    double g1 = hypot(r.arm.model.gs, r.arm.model.gc);
    CHECK(r.max_abs_id > 3.0); /* the descents did burn with Id */
    CHECK(fabs(g1 - g0) < 0.05 * g0);
    /* 120 deg/s: the long rises (0 -> +-180, the full turns) cruise without
     * Id and are learned (the gate only drops the samples with Id); G still
     * stays. */
    c.vmax = c.down = 120U;
    CHECK(joint_arm_set_config(&r.arm, &c));
    int learned = 0;
    for (int round = 0; round < 2; ++round) {
        for (size_t k = 0; k < sizeof targets / sizeof targets[0]; ++k) {
            move_and_check(&r, targets[k], 8.0);
            if (r.arm.learn_xx[0] >= 200.0f) { ++learned; }
            run(&r, 0.3, 0);
        }
    }
    double g2 = hypot(r.arm.model.gs, r.arm.model.gc);
    CHECK(learned >= 6);
    CHECK(fabs(g2 - g0) < 0.05 * g0);
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  Id torque 6 %%/A: G %.2f -> %.2f A after 30 moves at 360 deg/s, %.2f A after 20 at 120 "
            "(%d learned G), |Id| max %.1f A\n", g0, g1, g2, learned, r.max_abs_id);
}

/* The arm 10 % heavier than calibrated, with 30 % less friction: moves of
 * 60 and 90 deg find it out (the soft plan has no constant speed there). */
static void test_learning_short_moves(void)
{
    arm_motor_t motors[] = {ue9017_36(), ue9017_6()};
    for (int i = 0; i < 4; ++i) {
        rig_t r;
        double grams = i < 2 ? 4536.0 : 800.0;
        int32_t far = i % 2 ? 60000 : 90000;
        motors[i / 2].i_max = 40.0f;
        rig_init_motor(&r, motors[i / 2], grams, 600.0, 0.80, 0.0);
        if (i < 2) { r.plant.coulomb = 3.0; r.plant.stiction = 3.5; }
        arm_config_t c = {120U, 200U, 200U, 40000U, 120U, 0U};
        CHECK(joint_arm_set_config(&r.arm, &c));
        calibrate_and_check(&r, grams, 600.0);
        double g0 = r.arm.model.gs, truth = g0 * 1.1, first = 0.0, last = 0.0;
        r.plant.moment *= 1.1; r.plant.inertia *= 1.1;
        r.plant.coulomb *= 0.7; r.plant.stiction *= 0.7;
        for (int n = 0; n < 16; ++n) {
            CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, n % 2 ? 0 : far), ARM_OK);
            run(&r, 0.0005, 0);
            double lag = 0.0;
            for (int k = 0; k < 8000 && !arrived(&r); ++k) {
                run(&r, 0.0005, 0);
                double e = fabs(r.arm.p_ref - r.arm.phi) / DEGR;
                if (e > lag) { lag = e; }
            }
            CHECK(arrived(&r));
            if (n < 2) { if (lag > first) { first = lag; } }
            if (n >= 14) { if (lag > last) { last = lag; } }
        }
        printf("  learning at %d deg, gear %u: G %.2f -> %.2f A (true %.2f), lag %.2f -> %.2f deg\n",
               (int)(far / 1000), motors[i / 2].gear, g0, r.arm.model.gs, truth, first, last);
        CHECK(fabs(r.arm.model.gs - truth) < 0.5 * (truth - g0));
        CHECK(last < first);
    }
}

/* The inertia 10 % off (a predicted load), the weight right: that must not
 * be learned as weight or friction, nor make the arrivals worse. */
static void test_learning_wrong_inertia(void)
{
    for (int i = 0; i < 4; ++i) {
        rig_t r;
        arm_motor_t motor = i < 2 ? ue9017_6() : ue9017_36();
        double grams = i < 2 ? 800.0 : 4536.0;
        motor.i_max = 40.0f;
        rig_init_motor(&r, motor, grams, 600.0, 0.80, 0.0);
        arm_config_t c = {120U, 200U, 200U, 40000U, 120U, 0U};
        CHECK(joint_arm_set_config(&r.arm, &c));
        calibrate_and_check(&r, grams, 600.0);
        double g0 = r.arm.model.gs, worst = 0.0;
        r.plant.inertia *= i % 2 ? 0.9 : 1.1;
        for (int n = 0; n < 80; ++n) {
            CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, n % 2 ? 0 : 90000), ARM_OK);
            run(&r, 0.0005, 0);
            run(&r, 8.0, arrived);
            CHECK(arrived(&r));
            double err = fabs(r.arm.last_error_mdeg / 1000.0);
            if (n >= 60 && err > worst) { worst = err; }
            if (n >= 60) { CHECK(r.arm.last_settle_ms < 100U); }
        }
        CHECK(fabs(r.arm.model.gs - g0) < 0.02 * g0);
        CHECK(fabs(r.arm.model.gc) < 0.02 * g0);
        CHECK(worst < 0.15);
    }
}

/* At speed toward 360 deg, the deceleration halved and a target just ahead:
 * past it, but never out of +-360 deg. */
static void test_pass_inside_limit(void)
{
    rig_t r;
    arm_motor_t motor = ue9017_36();
    motor.i_max = 40.0f;
    rig_init_motor(&r, motor, 0.0, 600.0, 0.80, 0.0);
    arm_config_t c = {360U, 200U, 200U, 40000U, 360U, 0U};
    CHECK(joint_arm_set_config(&r.arm, &c));
    calibrate_and_check(&r, 0.0, 600.0);
    for (int32_t from = 120; from <= 300; from += 60) {
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 360000), ARM_OK);
        for (int k = 0; k < 20000 && r.arm.plan_p / DEGR < from; ++k) { run(&r, 0.0005, 0); }
        c.dec = 100U;
        CHECK(joint_arm_set_config(&r.arm, &c));
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, (from + 5) * 1000), ARM_OK);
        double most = 0.0;
        run(&r, 0.0005, 0);
        for (int k = 0; k < 20000 && !arrived(&r); ++k) {
            run(&r, 0.0005, 0);
            if (r.arm.plan_p / DEGR > most) { most = r.arm.plan_p / DEGR; }
        }
        CHECK(arrived(&r));
        CHECK(most < 365.0);
        c.dec = 200U;
        CHECK(joint_arm_set_config(&r.arm, &c));
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 0), ARM_OK);
        run(&r, 0.0005, 0);
        run(&r, 12.0, arrived);
        CHECK(arrived(&r));
    }
    CHECK_EQ(r.faults, 0);
}

static void test_gear_backlash(void)
{
    /* UE9017 100-6 with a bare arm and 0.3 deg of gear backlash: the rotor
     * alone is ~40x lighter than the arm. The controller must not rattle the
     * rotor in the backlash (it did with the 36:1 damping gain: current at
     * the limit, calibration fit ruined, loud). */
    rig_t r;
    rig_init_motor(&r, ue9017_6(), 0.0, 0.0, 0.90, 0.0);
    plant_backlash(&r.plant, 0.3);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 21.0;
    calibrate_and_check(&r, 0.0, 0.0);
    double cal_iq = r.max_abs_iq;
    r.max_abs_iq = 0.0;
    run(&r, 1.0, 0);
    double bottom = hold_ripple(&r, 1.0); /* settled, at rest: the gear carries nothing */
    double worst = 0.0;
    static const int32_t targets[] = {90000, 0, -150000, 0, 180000, 0, 30000, 0};
    double side = 0.0;
    unsigned crossings = 0U;
    for (size_t k = 0; k < sizeof targets / sizeof targets[0]; ++k) {
        unsigned before = r.plant.flank_changes;
        move_and_check(&r, targets[k], 5.0);
        /* The torque never reverses inside a rise or a descent: the rotor
         * changes flank only near the bottom (where gravity does). */
        if (r.plant.flank_changes - before > crossings) { crossings = r.plant.flank_changes - before; }
        double held = hold_ripple(&r, 0.5);
        if (k == 0) { side = held; }
        double err = fabs(true_angle_deg(&r) - targets[k] / 1000.0);
        if (err > worst) { worst = err; }
    }
    CHECK(bottom < 0.6 && side < 0.6);
    CHECK(worst < 0.6); /* true arm angle: includes the 0.15 deg half backlash and stiction */
    CHECK(cal_iq < 9.0);
    CHECK(r.max_abs_iq < 9.8); /* moves plan 80 % of the 10 A limit: never at it */
    CHECK(crossings <= 2U);
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  UE9017-6 with 0.3 deg backlash: hold ripple %.2f A (bottom) %.2f A (90 deg), "
            "worst hold error %.2f deg, |Iq| max %.1f A (calibration %.1f A), flank changes per move <= %u\n",
            bottom, side, worst, r.max_abs_iq, cal_iq, crossings);
    /* Quiet hold on while held still at 90 deg; a hand pushes (1.5 N m there,
     * about what is left of 10 A beside gravity;
     * at the bottom 3 N m) for 1.5 s: it gives way a little, is pushed back to its
     * place (locked), and settles again after the release, no hunting. */
    for (int side_k = 0; side_k < 2; ++side_k) {
        double hold_deg = side_k == 0 ? 90.0 : 0.0, push = side_k == 0 ? -1.5 : 3.0;
        move_and_check(&r, (int32_t)(hold_deg * 1000.0), 5.0);
        run(&r, 1.0, 0);
        if (side_k == 0) { CHECK(r.arm.quiet > 0.9f); }
        else { CHECK(r.arm.quiet == 0.0f); } /* bottom: the gear carries nothing */
        r.plant.push = push;
        double give = 0.0, end = r.time + 1.5;
        bool left_quiet = false;
        while (r.time < end) {
            run(&r, 0.0005, 0);
            double d = fabs(true_angle_deg(&r) - hold_deg);
            if (d > give) { give = d; }
            if (r.arm.quiet == 0.0f) { left_quiet = true; }
        }
        double locked = fabs(true_angle_deg(&r) - hold_deg);
        r.plant.push = 0.0;
        double back = 0.0;
        end = r.time + 2.0;
        while (r.time < end) {
            run(&r, 0.0005, 0);
            double d = fabs(true_angle_deg(&r) - hold_deg);
            if (r.time > end - 1.8 && d > back) { back = d; }
        }
        double rest = true_angle_deg(&r);
        run(&r, 1.0, 0);
        CHECK(left_quiet || give < 1.05); /* quiet ends beyond 1 deg */
        CHECK(give < 4.0);
        CHECK(locked < 0.5);  /* pushed back while still pushed (0.15 deg of it is backlash) */
        CHECK(back < 3.0);
        CHECK(fabs(true_angle_deg(&r) - hold_deg) < 0.4);
        CHECK(fabs(true_angle_deg(&r) - rest) < 0.05); /* still: no hunting */
        CHECK_EQ(r.faults, 0);
        fprintf(stderr, "  push %.1f N m at %.0f deg: gives %.2f deg, after 1.5 s %.2f deg off, "
                "after release %.2f deg max, rests %.2f deg off\n", push, hold_deg, give, locked, back,
                fabs(true_angle_deg(&r) - hold_deg));
    }
    /* ARMHOLD while a hand pushes it (lock built up), the hand lets go at
     * once: it stays at the new place, no throw back toward the old one. */
    {
        r.plant.push = 3.0;
        run(&r, 1.5, 0);
        CHECK(fabsf(r.arm.i_hold) > 2.0f);
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_HOLD, 0), ARM_OK);
        run(&r, 0.0005, 0);
        CHECK(fabsf(r.arm.i_hold) < 0.1f);
        double here = r.arm.target / DEGR;
        r.plant.push = 0.0;
        double back = 0.0;
        for (double end = r.time + 2.0; r.time < end;) {
            run(&r, 0.0005, 0);
            double d = here - r.arm.phi / DEGR;
            if (d > back) { back = d; }
        }
        CHECK(back < 1.0);
        CHECK(fabs(r.arm.phi / DEGR - here) < 0.3);
        CHECK_EQ(r.faults, 0);
        fprintf(stderr, "  ARMHOLD while pushed at %.2f deg: thrown back %.2f deg on release\n", here, back);
        move_and_check(&r, 0, 5.0);
        run(&r, 0.5, 0);
    }
    /* Held against an obstacle (target 1.5 deg, a stop at 0.5 deg): the lock
     * pushes at full strength for 3 s, then settles for 1.5 A + 25 % G of it (no
     * motor heating at the current limit for good); free again, it gets
     * to the target with its full strength. */
    {
        r.plant.stop_deg = 0.5;
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 1500), ARM_OK);
        double peak = 0.0;
        for (double end = r.time + 2.5; r.time < end;) {
            run(&r, 0.0005, 0);
            if (fabsf(r.arm.iq) > peak) { peak = fabsf(r.arm.iq); }
        }
        run(&r, 5.0, 0);
        double held = fabsf(r.arm.iq), lock = fabsf(r.arm.i_hold);
        double free = 1.5 + 0.25 * hypot(r.arm.model.gs, r.arm.model.gc);
        CHECK(peak > 6.0);
        CHECK(lock < free + 0.02);
        CHECK(held < peak - 3.0);
        r.plant.stop_deg = 0.0;
        run(&r, 2.0, 0);
        CHECK(fabs(r.arm.phi / DEGR - 1.5) < 0.2); /* jumps over by ~0.45 deg, back onto stiction */
        CHECK(r.arm.lock_steps < 6000U);            /* passed its place: full strength again */
        CHECK_EQ(r.faults, 0);
        fprintf(stderr, "  against a stop: %.1f A at first, after 7.5 s %.1f A (lock %.2f A, kept %.2f A)\n",
                peak, held, lock, free);
        /* Far short of the target (4 deg, stop at 0.5 deg): Kp e alone
         * would fill the current limit; once spent, the whole correction
         * is capped too. */
        move_and_check(&r, 0, 5.0);
        r.plant.stop_deg = 0.5;
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 4000), ARM_OK);
        run(&r, 1.0, 0);
        double early = fabsf(r.arm.iq);
        run(&r, 7.0, 0);
        double late = fabsf(r.arm.iq);
        CHECK(early > 8.0);
        CHECK(late < free + 2.0); /* free + Kp * 0.5 deg */
        r.plant.stop_deg = 0.0;
        run(&r, 3.0, 0);
        CHECK(fabs(r.arm.phi / DEGR - 4.0) < 0.2);
        CHECK(r.arm.lock_steps < 6000U);
        CHECK_EQ(r.faults, 0);
        fprintf(stderr, "  4 deg short of the target: %.1f A at first, after 8 s %.1f A, freed: at %.2f deg\n",
                early, late, r.arm.phi / DEGR);
    }
    /* Supply drifts up 0.8 V while it holds still: no d-axis burn. */
    {
        move_and_check(&r, 0, 5.0);
        run(&r, 1.0, 0);
        r.plant.supply += 0.8;
        double id_max = 0.0;
        for (double end = r.time + 3.0; r.time < end;) {
            run(&r, 0.0005, 0);
            if (fabsf(r.arm.id) > id_max) { id_max = fabsf(r.arm.id); }
        }
        double id_end = fabsf(r.arm.id);
        r.plant.supply -= 0.8;
        CHECK(id_max < 1.0);  /* a 0.8 V step: brief, 0.2 s to follow it */
        CHECK(id_end < 0.05);
        fprintf(stderr, "  supply +0.8 V while still: Id max %.2f A, after 3 s %.2f A\n", id_max, id_end);
    }
    /* STOP at 90 deg: the brake lowers it slowly (the low gear caps the
     * damping; the calibrated gravity is partly carried) and settles. */
    move_and_check(&r, 90000, 5.0);
    arm_input_t in = sense(&r);
    joint_arm_leave(&r.arm, true);
    joint_arm_brake_start(&r.arm, &in);
    r.braking = true;
    double fastest = 0.0, end = r.time + 35.0;
    while (r.braking && r.time < end) {
        run(&r, 0.005, 0);
        if (fabs(r.plant.omega) / DEGR > fastest) { fastest = fabs(r.plant.omega) / DEGR; }
    }
    CHECK(!r.braking);
    CHECK(fabs(true_angle_deg(&r)) < 10.0);
    CHECK(fastest < 60.0);
    CHECK(r.arm.brake_steps < 25U * 2000U); /* settled, not the 30 s limit */
    fprintf(stderr, "  brake from 90 deg: fastest %.0f deg/s, %.1f s, ends at %.1f deg\n",
            fastest, r.arm.brake_steps / 2000.0, true_angle_deg(&r));
    /* The same STOP before the zero is known (first calibration): the
     * damping alone still lowers it slowly. */
    enter(&r);
    move_and_check(&r, 150000, 5.0);
    in = sense(&r);
    joint_arm_leave(&r.arm, true);
    r.arm.zero_valid = false;
    r.arm.model_ready = false;
    joint_arm_brake_start(&r.arm, &in);
    r.braking = true;
    fastest = 0.0;
    end = r.time + 35.0;
    while (r.braking && r.time < end) {
        run(&r, 0.005, 0);
        if (fabs(r.plant.omega) / DEGR > fastest) { fastest = fabs(r.plant.omega) / DEGR; }
    }
    CHECK(fastest < 60.0);
    CHECK(fabs(true_angle_deg(&r)) < 15.0);
    fprintf(stderr, "  brake from 150 deg, zero unknown: fastest %.0f deg/s, %.1f s, ends at %.1f deg\n",
            fastest, r.arm.brake_steps / 2000.0, true_angle_deg(&r));
}

static void test_prediction(void)
{
    /* After one calibration, another load is predicted from the fitted
     * torque constant: ARMOK without a second calibration. */
    rig_t r;
    rig_init(&r, 500.0, 300.0, 0.80, 0.0);
    calibrate_and_check(&r, 500.0, 300.0);
    joint_arm_leave(&r.arm, false);
    CHECK(joint_arm_set_load(&r.arm, 1000, 400));
    CHECK(r.arm.model_ready);
    CHECK(r.arm.sets[r.arm.active].flags == ARM_SET_PREDICTED);
    double kt = 9.80665 * (1.1497 * 0.336 + 0.5 * 0.3) / r.arm.sets[0].base.gs;
    double g_pred = 9.80665 * (1.1497 * 0.336 + 1.0 * 0.4) / kt;
    CHECK(fabs(r.arm.model.gs - g_pred) < 1e-3 * g_pred + 1e-4);
    { arm_motor_t m6815 = ue6815(); plant_init(&r.plant, &m6815, 1000.0, 400.0, 0.80, 0.0); }
    r.plant.theta = 0.0;
    r.plant.offset = 0.0;
    /* keep the found zero: the plant origin is the true bottom */
    r.arm.down_counts = 0;
    enter(&r);
    move_and_check(&r, 90000, 3.0);
    move_and_check(&r, 0, 5.0);
    /* Back to the calibrated load picks its set again. */
    joint_arm_leave(&r.arm, false);
    CHECK(joint_arm_set_load(&r.arm, 500, 300));
    CHECK(r.arm.sets[r.arm.active].flags & ARM_SET_CALIBRATED);
}

/* ---------------------------------------------------------------- store */

static uint8_t g_flash[2][2048];
static bool flash_read(void *c, unsigned slot, arm_record_t *r)
{ (void)c; memcpy(r, g_flash[slot], sizeof(*r)); return true; }
static bool flash_erase(void *c, unsigned slot)
{ (void)c; memset(g_flash[slot], 0xFF, sizeof(g_flash[slot])); return true; }
static bool flash_program(void *c, unsigned slot, unsigned offset, const uint32_t *w)
{ (void)c; memcpy(&g_flash[slot][offset], w, 8U); return true; }

static void test_store(void)
{
    const arm_io_t io = {0, flash_read, flash_erase, flash_program};
    const uint32_t uid[3] = {1U, 2U, 3U}, other[3] = {1U, 2U, 4U};
    memset(g_flash, 0xFF, sizeof(g_flash));
    arm_record_t rec;
    CHECK(!arm_store_read(&io, &rec));
    rig_t r;
    rig_init(&r, 500.0, 300.0, 0.80, 0.0);
    calibrate_and_check(&r, 500.0, 300.0);
    arm_store_data_t d;
    joint_arm_export(&r.arm, &d, uid);
    CHECK(joint_arm_store_data_valid(&d));
    CHECK(arm_store_write(&io, &d));
    CHECK(arm_store_write(&io, &d)); /* unchanged: no new slot */
    CHECK(arm_store_read(&io, &rec));
    CHECK_EQ(rec.sequence, 1);
    d.load_g = 700;
    CHECK(arm_store_write(&io, &d));
    CHECK(arm_store_read(&io, &rec));
    CHECK_EQ(rec.sequence, 2);
    CHECK_EQ(rec.data.load_g, 700);
    /* Torn write in the newer slot: the older one wins. */
    g_flash[1][40] ^= 0x55U;
    CHECK(arm_store_read(&io, &rec));
    CHECK_EQ(rec.sequence, 1);

    arm_t b;
    joint_arm_init(&b);
    CHECK(!joint_arm_import(&b, &rec.data, other));
    CHECK(joint_arm_import(&b, &rec.data, uid));
    arm_motor_t m = ue6815();
    joint_arm_set_motor(&b, &m);
    CHECK(b.model_ready);
    CHECK(!b.zero_valid);                 /* until the position memory confirms it */
    joint_arm_restore_zero(&b, true);
    CHECK(b.zero_valid);
    joint_arm_invalidate_zero(&b);
    CHECK(!b.zero_valid);
    /* A different motor model clears the learned data. */
    joint_arm_init(&b);
    CHECK(joint_arm_import(&b, &rec.data, uid));
    m.type = 2U;
    joint_arm_set_motor(&b, &m);
    CHECK(!b.model_ready);
    /* Invalid data is rejected. */
    d.config.vmax = 5U;
    CHECK(!joint_arm_store_data_valid(&d));
    CHECK(!arm_store_write(&io, &d));
}

/* ---------------------------------------------------------------- commands */

static joint_command_t parse(const char *text)
{
    char line[JOINT_COMMAND_LINE_MAX];
    strncpy(line, text, sizeof(line) - 1U);
    line[sizeof(line) - 1U] = '\0';
    return joint_command_parse(line);
}

static void test_commands(void)
{
    joint_command_t c = parse("ARMLOAD 1500 400");
    CHECK_EQ(c.type, CMD_ARM_LOAD);
    CHECK_EQ(c.value, 1500);
    CHECK_EQ(c.value_max, 400);
    CHECK_EQ(parse("ARMLOAD 20001 400").type, CMD_INVALID);
    CHECK_EQ(parse("ARMLOAD 100 1001").type, CMD_INVALID);
    CHECK_EQ(parse("ARMLOAD -1 100").type, CMD_INVALID);
    CHECK_EQ(parse("ARMLOAD 100").type, CMD_INVALID);
    CHECK_EQ(parse("armcal").type, CMD_ARM_CAL);
    CHECK_EQ(parse("ARMCAL 1").type, CMD_INVALID);
    c = parse("ARM -360000");
    CHECK_EQ(c.type, CMD_ARM_MOVE);
    CHECK_EQ(c.value, -360000);
    CHECK_EQ(parse("ARM 360001").type, CMD_INVALID);
    CHECK_EQ(parse("ARM").type, CMD_INVALID);
    CHECK_EQ(parse("ARMHOLD").type, CMD_ARM_HOLD);
    c = parse("ARMCFG 120 1000 2000 5000");
    CHECK_EQ(c.type, CMD_ARM_CONFIG);
    CHECK_EQ(c.arm_config.vmax, 120);
    CHECK_EQ(c.arm_config.down, 120); /* no separate descent limit */
    c = parse("ARMCFG 40 1000 2000 5000");
    CHECK_EQ(c.type, CMD_ARM_CONFIG);
    CHECK_EQ(c.arm_config.down, 40);
    c = parse("ARMCFG 180 1500 3000 6000 90");
    CHECK_EQ(c.arm_config.down, 90);
    CHECK_EQ(c.arm_config.dump, 0);
    c = parse("ARMCFG 360 1500 3000 17000 360 500");
    CHECK_EQ(c.type, CMD_ARM_CONFIG);
    CHECK_EQ(c.arm_config.cur, 17000);
    CHECK_EQ(c.arm_config.down, 360);
    CHECK_EQ(c.arm_config.dump, 500);
    CHECK_EQ(parse("ARMCFG 180 1500 3000 40001").type, CMD_INVALID);
    CHECK_EQ(parse("ARMCFG 180 1500 3000 40000").type, CMD_ARM_CONFIG);
    CHECK_EQ(parse("ARMCFG 180 1500 3000 6000 180 2001").type, CMD_INVALID);
    CHECK_EQ(parse("ARMCFG 180 1500 3000 6000 200").type, CMD_INVALID);
    c = parse("ARMSWING -30000 45000");
    CHECK_EQ(c.type, CMD_ARM_SWING);
    CHECK_EQ(c.value, -30000);
    CHECK_EQ(c.value_max, 45000);
    CHECK_EQ(parse("ARMSWING 30000").type, CMD_INVALID);
    CHECK_EQ(parse("ARMSWING 0 360001").type, CMD_INVALID);
    CHECK_EQ(parse("ARMSWING 0 1 2").type, CMD_INVALID);
    CHECK(joint_command_is_motion(CMD_ARM_SWING) && joint_command_is_arm_motion(CMD_ARM_SWING));
    CHECK(joint_command_can_text_error(CMD_ARM_SWING) == NULL);
    c = parse("ARMCFG RESET");
    CHECK_EQ(c.type, CMD_ARM_CONFIG);
    CHECK_EQ(c.arm_config.vmax, 180);
    CHECK_EQ(parse("ARMLOG").type, CMD_ARM_LOG);
    CHECK_EQ(parse("ARMBL").type, CMD_ARM_BACKLASH);
    CHECK_EQ(parse("ARMBL 1").type, CMD_INVALID);
    CHECK_EQ(parse("ARMBLLOG").type, CMD_ARM_BL_LOG);
    CHECK(joint_command_is_motion(CMD_ARM_BACKLASH) && joint_command_is_arm_motion(CMD_ARM_BACKLASH));
    CHECK(joint_command_can_text_error(CMD_ARM_BACKLASH) == NULL);
    CHECK(joint_command_is_query(CMD_ARM_BL_LOG) && !joint_command_is_motion(CMD_ARM_BL_LOG));
    CHECK_EQ(parse("ARMFORGET").type, CMD_ARM_FORGET);
    CHECK(joint_command_is_motion(CMD_ARM_CAL) && joint_command_is_motion(CMD_ARM_MOVE) &&
          joint_command_is_motion(CMD_ARM_HOLD));
    CHECK(!joint_command_is_motion(CMD_ARM_LOAD));
    CHECK(joint_command_can_text_error(CMD_ARM_MOVE) == NULL);
    CHECK(joint_command_can_text_error(CMD_ARM_CAL) == NULL);
    CHECK(joint_command_can_text_error(CMD_POSITION) != NULL);
    CHECK(joint_command_is_query(CMD_ARM_LOG));
}


/* ---------------------------------------------------------------- dump load, 17 A, swing */

static void set_cfg(rig_t *r, uint16_t vmax, uint16_t cur, uint16_t dump)
{
    arm_config_t c = {vmax, 1500U, 3000U, cur, vmax, dump};
    CHECK(joint_arm_set_config(&r->arm, &c));
}

/* Peak speed between from_deg and to_deg (true angle), and the slowest
 * point of the middle 40 % of that span: a constant cruise has both alike. */
static void cruise_speed(rig_t *r, int32_t target_mdeg, double from_deg, double *peak, double *low)
{
    CHECK_EQ(joint_arm_request(&r->arm, ARM_REQ_MOVE, target_mdeg), ARM_OK);
    double to_deg = target_mdeg / 1000.0, lo_a = from_deg + 0.3 * (to_deg - from_deg),
        hi_a = from_deg + 0.7 * (to_deg - from_deg), end = r->time + 10.0;
    if (lo_a > hi_a) { double t = lo_a; lo_a = hi_a; hi_a = t; }
    *peak = 0.0; *low = 1e9;
    run(r, 0.01, 0);
    while (!arrived(r) && r->time < end) {
        run(r, 0.0005, 0);
        double w = fabs(r->plant.omega) / DEGR, ang = true_angle_deg(r);
        if (w > *peak) { *peak = w; }
        if (ang > lo_a && ang < hi_a && w < *low) { *low = w; }
    }
    CHECK(arrived(r));
    CHECK(fabs(true_angle_deg(r) - to_deg) < 1.0);
}

static void test_dump_load(void)
{
    /* UE9017 100-36, 2268 g at 600 mm, 37 V (the bench). Without a dump
     * load the descent is held to what the windings burn (~40 deg/s); with
     * one (ARMCFG dump) it runs at the set speed both ways. */
    rig_t r;
    rig_init_motor(&r, ue9017_36(), 2268.0, 600.0, 0.80, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 37.0;
    r.plant.dump = 400.0;
    calibrate_and_check(&r, 2268.0, 600.0);
    double up, up_low, down, down_low;
    set_cfg(&r, 360U, 17000U, 0U);
    cruise_speed(&r, 170000, 0.0, &up, &up_low);
    cruise_speed(&r, 10000, 170.0, &down, &down_low);
    /* Even rising: braking at the top is held to the burn too. */
    CHECK(up > 150.0 && down < 80.0);
    if (!(up > 150.0 && down < 80.0)) { fprintf(stderr, "  no dump load: up %.0f down %.0f deg/s\n", up, down); }
    double slow_down = down, slow_up = up;
    set_cfg(&r, 120U, 17000U, 400U);
    /* A new value: counted once seen taking regen (the first moves). */
    move_and_check(&r, 170000, 8.0);
    move_and_check(&r, 10000, 8.0);
    CHECK(r.arm.dump_ok);
    r.plant.bus_max = r.plant.bus;
    r.max_abs_id = 0.0;
    cruise_speed(&r, 170000, 10.0, &up, &up_low);
    cruise_speed(&r, 10000, 170.0, &down, &down_low);
    CHECK(up > 118.0 && down > 118.0);
    CHECK(up_low > 0.95 * up && down_low > 0.95 * down);
    CHECK(fabs(up - down) < 0.1 * up);
    CHECK(r.plant.bus_max - r.plant.supply < 0.5);
    CHECK(r.max_abs_id < 1.0); /* the dump load took it: no burn current */
    CHECK(!r.arm.dump_doubt);
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  UE9017-36 2268 g@600 mm: alone up %.0f / down %.0f deg/s; with a 400 W dump load up %.0f (cruise >= %.0f) "
            "down %.0f (>= %.0f) deg/s, bus +%.2f V, |Id| max %.2f A\n", slow_up, slow_down, up, up_low, down, down_low,
            r.plant.bus_max - r.plant.supply, r.max_abs_id);
}

static void test_full_current_ue9017_6(void)
{
    /* UE9017 100-6, 5 lb (2270 g) at 600 mm (the bench, 2026-12-14): about
     * 30 A of gravity at horizontal. 25 A cannot carry it (refused); the
     * motor's full 40 A calibrates it (one turn at constant speed) and moves
     * it to 60 deg. At horizontal no room is left to accelerate: a move
     * there is refused. */
    arm_motor_t m = ue9017_6();
    rig_t r;
    rig_init_motor(&r, m, 2270.0, 600.0, 0.90, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 37.0;
    r.plant.dump = 600.0;
    set_cfg(&r, 120U, 40000U, 600U);
    CHECK(joint_arm_set_load(&r.arm, 2270, 600));
    enter(&r);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_CAL, 0), ARM_ERR_CURRENT);

    m.i_max = 40.0f;
    rig_init_motor(&r, m, 2270.0, 600.0, 0.90, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 37.0;
    r.plant.dump = 600.0;
    set_cfg(&r, 120U, 40000U, 600U);
    arm_report_t rep;
    joint_arm_report(&r.arm, &rep);
    CHECK(fabs(rep.i_max - 40.0f) < 1e-3f);
    calibrate_and_check(&r, 2270.0, 600.0);
    double cal_iq = r.max_abs_iq;
    CHECK(cal_iq > 25.0 && cal_iq <= 40.0 + 1e-3);
    r.max_abs_iq = 0.0;
    move_and_check(&r, 60000, 6.0);
    move_and_check(&r, 0, 6.0);
    move_and_check(&r, -60000, 6.0);
    move_and_check(&r, 0, 6.0);
    CHECK(r.max_abs_iq <= 40.0 + 1e-3);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 90000), ARM_ERR_CURRENT);
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  UE9017-6 2270 g@600 mm at 40 A: |Iq| max %.1f A calibrating, %.1f A moving\n",
            cal_iq, r.max_abs_iq);
}

static void test_cal_after_repair(void)
{
    /* UE9017 100-36, 15 lb (6810 g) at 600 mm, just repaired (the bench,
     * 2026-12-14): the stored position says 174 deg while the arm hangs at
     * the bottom. ARMCAL from rest takes the rest as down and calibrates;
     * with the stored zero the sweep's feed-forward pulled the wrong way and
     * the arm stalled at 14.5 A. */
    rig_t r;
    rig_init_motor(&r, ue9017_36(), 6810.0, 600.0, 0.80, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 37.0;
    r.plant.dump = 600.0;
    set_cfg(&r, 120U, 25000U, 600U);
    calibrate_and_check(&r, 6810.0, 600.0);
    joint_arm_leave(&r.arm, false);
    /* The repair: the rotor turned 174 deg of output with the gear apart. */
    r.arm.down_counts -= (int64_t)(174.0 * DEGR * r.arm.counts_per_rad);
    CHECK(r.arm.zero_valid);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_CAL, 0), ARM_OK); /* bridge off */
    enter(&r);
    run(&r, 0.01, 0);
    CHECK_EQ(r.arm.state, ARM_CALIBRATING);
    run(&r, 50.0, calibrated);
    CHECK_EQ(r.arm.state, ARM_HOLDING);
    run(&r, 2.0, arrived);
    CHECK_EQ(r.arm.fail, ARM_FAIL_NONE);
    CHECK(fabs(true_angle_deg(&r)) < 1.0);
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  UE9017-36 6810 g@600 mm, zero 174 deg off: calibrated, |Iq| max %.1f A\n", r.max_abs_iq);
}

static void test_current_ceiling(void)
{
    /* UE9017 100-36, 16 lb (7257 g) at 600 mm, ARMCFG 25 A (the bench, its
     * ~2 A of gear friction): 14.4 A of gravity at horizontal. */
    rig_t r;
    rig_init_motor(&r, ue9017_36(), 7257.0, 600.0, 0.80, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 37.0;
    r.plant.dump = 600.0;
    r.plant.coulomb = 6.0;
    r.plant.stiction = 7.0;
    set_cfg(&r, 180U, 25000U, 600U);
    arm_report_t rep;
    joint_arm_report(&r.arm, &rep);
    CHECK(fabs(rep.i_max - 25.0f) < 1e-3f);
    calibrate_and_check(&r, 7257.0, 600.0);
    double cal_iq = r.max_abs_iq;
    CHECK(cal_iq > 15.0 && cal_iq <= 25.0 + 1e-3);
    r.max_abs_iq = 0.0;
    move_and_check(&r, 90000, 5.0);
    move_and_check(&r, -90000, 8.0);
    move_and_check(&r, 0, 5.0);
    CHECK(r.max_abs_iq <= 25.0 + 1e-3);
    CHECK(r.plant.bus_max - r.plant.supply < 1.0);
    CHECK_EQ(r.faults, 0);
    double move_iq = r.max_abs_iq;
    /* Swinging through horizontal. */
    CHECK_EQ(joint_arm_swing(&r.arm, 45000, 135000), ARM_OK);
    run(&r, 6.0, 0);
    CHECK(r.arm.swinging);
    CHECK(r.max_abs_iq <= 25.0 + 1e-3);
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  UE9017-36 7257 g@600 mm at 25 A: |Iq| max %.1f A calibrating, %.1f A moving, %.1f A swinging "
            "45..135 deg, bus +%.2f V\n", cal_iq, move_iq, r.max_abs_iq, r.plant.bus_max - r.plant.supply);
    /* The UE6815 keeps 10 A whatever ARMCFG says: a load it cannot carry is refused. */
    rig_init(&r, 7257.0, 450.0, 0.80, 0.0);
    set_cfg(&r, 180U, 25000U, 0U);
    joint_arm_report(&r.arm, &rep);
    CHECK(fabs(rep.i_max - 10.0f) < 1e-3f);
    CHECK(joint_arm_set_load(&r.arm, 7257, 450));
    enter(&r);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_CAL, 0), ARM_ERR_CURRENT);
}

/* ARMCFG says a dump load takes more than it does (a smaller load, or none:
 * unplugged). The limits count on it only once seen taking regen, so the arm
 * never gets faster than the windings alone can hold; handed regen it does
 * not take, the bus rises a little and it is handed none any more. The value
 * is set anew at the top (a new value is seen anew): the case that ran away
 * when it was counted on blindly. */
static void dump_overclaim_case(double grams, double coulomb, double real_w, uint16_t claim_w, uint16_t vmax,
                                bool swing)
{
    rig_t r;
    rig_init_motor(&r, ue9017_36(), grams, 600.0, 0.80, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 37.0;
    r.plant.dump = real_w;
    if (coulomb > 0.0) { r.plant.coulomb = coulomb; r.plant.stiction = coulomb + 1.0; }
    set_cfg(&r, 180U, 25000U, claim_w);
    calibrate_and_check(&r, grams, 600.0);
    double fastest = 0.0, worst = 0.0;
    if (swing) {
        move_and_check(&r, 90000, 8.0);
        set_cfg(&r, vmax, 25000U, (uint16_t)(claim_w + 10U));
        r.plant.bus_max = r.plant.bus;
        CHECK_EQ(joint_arm_swing(&r.arm, -90000, 90000), ARM_OK);
        for (double end = r.time + 8.0; r.time < end;) {
            run(&r, 0.0005, 0);
            if (fabs(r.plant.omega) / DEGR > fastest) { fastest = fabs(r.plant.omega) / DEGR; }
            if (fabs(true_angle_deg(&r)) - 90.0 > worst) { worst = fabs(true_angle_deg(&r)) - 90.0; }
        }
        CHECK(r.arm.swinging);
    } else {
        move_and_check(&r, 170000, 8.0);
        set_cfg(&r, vmax, 25000U, (uint16_t)(claim_w + 10U));
        r.plant.bus_max = r.plant.bus;
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 10000), ARM_OK);
        run(&r, 0.01, 0);
        for (double end = r.time + 10.0; !arrived(&r) && r.time < end;) {
            run(&r, 0.0005, 0);
            if (fabs(r.plant.omega) / DEGR > fastest) { fastest = fabs(r.plant.omega) / DEGR; }
            if (10.0 - true_angle_deg(&r) > worst) { worst = 10.0 - true_angle_deg(&r); }
        }
        CHECK(arrived(&r));
        CHECK(fabs(true_angle_deg(&r) - 10.0) < 1.0);
    }
    CHECK(r.arm.dump_doubt && !r.arm.dump_ok);
    CHECK(worst < 2.0);                               /* no run past the end */
    /* Down at the windings-only speed (~40-45 deg/s); a swing climbs at vmax. */
    CHECK(fastest < (swing ? vmax + 10.0 : 80.0));
    CHECK(r.plant.bus_max - r.plant.supply < 6.0);    /* below where the regen is cut */
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  UE9017-36 %.0f g@600 mm, dump load %.0f W, ARMCFG %u W, %u deg/s %s: fastest %.0f deg/s, "
            "past the end %.2f deg, bus +%.2f V\n", grams, real_w, (unsigned)claim_w + 10U, (unsigned)vmax,
            swing ? "swing -90..90" : "170 -> 10 deg", fastest, worst, r.plant.bus_max - r.plant.supply);
}

static void test_dump_overclaim(void)
{
    dump_overclaim_case(6804.0, 6.0, 0.0, 100U, 120U, false); /* the bench: 15 lb, the bulb unplugged */
    dump_overclaim_case(6804.0, 6.0, 0.0, 100U, 120U, true);
    dump_overclaim_case(7257.0, 6.0, 0.0, 100U, 360U, false);
    dump_overclaim_case(2268.0, 0.0, 0.0, 400U, 360U, false);
    dump_overclaim_case(2268.0, 0.0, 0.0, 1990U, 360U, true);
}

/* The bench with its bulb (~107 W at 37 V, ARMCFG 100 W), 15 lb at 600 mm:
 * the first descent after a start goes as without it until the bulb is seen
 * taking regen, from then on 120 deg/s both ways. */
static void test_dump_seen(void)
{
    rig_t r;
    rig_init_motor(&r, ue9017_36(), 6804.0, 600.0, 0.80, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 37.0;
    r.plant.dump = 107.0;
    r.plant.coulomb = 6.0;
    r.plant.stiction = 7.0;
    set_cfg(&r, 120U, 25000U, 100U);
    calibrate_and_check(&r, 6804.0, 600.0);
    move_and_check(&r, 170000, 8.0);
    double first, first_low, up, up_low, down, down_low;
    cruise_speed(&r, 10000, 170.0, &first, &first_low);
    CHECK(r.arm.dump_ok && !r.arm.dump_doubt);
    r.plant.bus_max = r.plant.bus;
    cruise_speed(&r, 170000, 10.0, &up, &up_low);
    cruise_speed(&r, 10000, 170.0, &down, &down_low);
    CHECK(up > 115.0 && down > 115.0 && up_low > 110.0 && down_low > 110.0);
    CHECK(r.plant.bus_max - r.plant.supply < 0.5);
    CHECK(!r.arm.dump_doubt);
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  UE9017-36 6804 g@600 mm, 107 W bulb, ARMCFG 100 W, 120 deg/s: first descent %.0f (>= %.0f), "
            "then up %.0f (>= %.0f) down %.0f (>= %.0f) deg/s, bus +%.2f V\n", first, first_low, up, up_low, down,
            down_low, r.plant.bus_max - r.plant.supply);
}

/* The bench on 2026-12-10: 47 V supply and an electronic load that takes
 * regen only above 48 V (150 W at most), ARMCFG still 100 W, 15 lb at 600 mm.
 * The last-resort regen cut must stay off at this idle bus (it started at
 * 45 V: a third of the braking torque gone at 47 V). */
static void test_high_supply(void)
{
    rig_t r;
    rig_init_motor(&r, ue9017_36(), 6804.0, 600.0, 0.80, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 47.0;
    r.plant.dump = 150.0;
    r.plant.dump_on_v = 48.0;
    r.plant.coulomb = 6.0;
    r.plant.stiction = 7.0;
    set_cfg(&r, 120U, 25000U, 100U);
    calibrate_and_check(&r, 6804.0, 600.0);
    double peak = 0.0, worst_lag = 0.0;
    static const int32_t targets[] = {170000, 10000, 350000, -350000, 0};
    r.plant.bus_max = r.plant.bus;
    for (size_t k = 0; k < sizeof targets / sizeof targets[0]; ++k) {
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, targets[k]), ARM_OK);
        run(&r, 0.01, 0);
        double end = r.time + 15.0;
        while (!arrived(&r) && r.time < end && r.faults == 0) {
            run(&r, 0.0005, 0);
            double w = fabs(r.plant.omega) / DEGR, lag = fabs(r.arm.p_ref - r.arm.phi) / DEGR;
            if (w > peak) { peak = w; }
            if (lag > worst_lag) { worst_lag = lag; }
        }
        CHECK(arrived(&r));
        CHECK(fabs(true_angle_deg(&r) - targets[k] / 1000.0) < 1.0);
    }
    CHECK_EQ(r.faults, 0);
    CHECK(r.plant.bus_max < 53.0);
    CHECK(peak < 135.0);
    CHECK(worst_lag < 3.0);
    fprintf(stderr, "  UE9017-36 6804 g@600 mm, 47 V supply, 150 W load from 48 V, ARMCFG 100 W, 120 deg/s: "
            "peak %.0f deg/s, worst lag %.2f deg, bus max %.2f V, faults %u\n", peak, worst_lag, r.plant.bus_max,
            (unsigned)r.faults);
}

static void test_swing(void)
{
    rig_t r;
    rig_init_motor(&r, ue9017_36(), 2268.0, 600.0, 0.80, 0.0);
    r.plant.bus = r.plant.bus_max = r.plant.supply = 37.0;
    r.plant.dump = 400.0;
    calibrate_and_check(&r, 2268.0, 600.0);
    set_cfg(&r, 180U, 17000U, 400U);
    CHECK_EQ(joint_arm_swing(&r.arm, 0, 500), ARM_ERR_RANGE);
    CHECK_EQ(joint_arm_swing(&r.arm, -360001, 0), ARM_ERR_RANGE);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_SWING, 0), ARM_ERR_RANGE);
    set_cfg(&r, 180U, 3000U, 400U);
    CHECK_EQ(joint_arm_swing(&r.arm, -90000, 90000), ARM_ERR_CURRENT); /* 5.3 A of gravity at 90 deg */
    set_cfg(&r, 180U, 17000U, 400U);
    CHECK_EQ(joint_arm_swing(&r.arm, -30000, 30000), ARM_OK);
    run(&r, 0.01, 0);
    arm_status_t st;
    joint_arm_status(&r.arm, &st);
    CHECK(st.swinging);
    CHECK_EQ(st.state, ARM_MOVING);
    double lo = 1e9, hi = -1e9, fastest = 0.0;
    unsigned legs = 0U, not_moving = 0U;
    float last_target = r.arm.target;
    for (double end = r.time + 6.0; r.time < end;) {
        run(&r, 0.0005, 0);
        double ang = true_angle_deg(&r);
        if (ang < lo) { lo = ang; }
        if (ang > hi) { hi = ang; }
        if (fabs(r.plant.omega) / DEGR > fastest) { fastest = fabs(r.plant.omega) / DEGR; }
        if (r.arm.state != ARM_MOVING) { ++not_moving; }
        if (r.arm.target != last_target) { ++legs; last_target = r.arm.target; }
    }
    CHECK(lo < -29.0 && lo > -31.5 && hi > 29.0 && hi < 31.5);
    CHECK(legs >= 4U); /* 1.1 s each at 200 deg/s^2 */
    CHECK_EQ(not_moving, 0U);
    CHECK(fastest > 60.0 && fastest < 110.0);
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  UE9017-36 2268 g@600 mm swing -30..30 deg at 180 deg/s: %u ends in 6 s, reached %.2f / %.2f deg, "
            "fastest %.0f deg/s, bus +%.2f V\n", legs, lo, hi, fastest, r.plant.bus_max - r.plant.supply);
    /* ARMHOLD ends it: brakes and holds in the range. */
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_HOLD, 0), ARM_OK);
    run(&r, 0.01, 0);
    CHECK(!r.arm.swinging);
    run(&r, 3.0, arrived);
    CHECK(arrived(&r));
    CHECK(fabs(true_angle_deg(&r)) < 32.0);
    /* So does a move. */
    CHECK_EQ(joint_arm_swing(&r.arm, 20000, -20000), ARM_OK);
    run(&r, 1.0, 0);
    CHECK(r.arm.swinging);
    move_and_check(&r, 45000, 4.0);
    CHECK(!r.arm.swinging);
    /* And STOP (the damping brake). */
    CHECK_EQ(joint_arm_swing(&r.arm, -30000, 30000), ARM_OK);
    run(&r, 1.0, 0);
    arm_input_t in = sense(&r);
    joint_arm_leave(&r.arm, true);
    joint_arm_brake_start(&r.arm, &in);
    r.braking = true;
    joint_arm_status(&r.arm, &st);
    CHECK(!st.swinging);
    run(&r, 35.0, 0);
    CHECK(!r.braking);
    CHECK_EQ(r.faults, 0);
}

/* ARMBL: the gear backlash, measured with the load hanging at the bottom. */
typedef struct {
    const char *name;
    bool ue6815_6;                             /* else the UE9017 100-36 */
    double grams, mm, backlash_deg;
    double coulomb, stiction, load_friction;   /* N m at the output; coulomb < 0: plant default */
    double rotor_coulomb, cogging;             /* N m at the output, rotor side of the backlash */
    double tooth_k, tooth_damping, current_tau; /* 0: plant default */
    double start_deg;                          /* where the arm is when ARMBL comes */
    double rotor_stiction;                     /* N m: to break the rotor loose (0: rotor_coulomb) */
    bool may_fail;                             /* the load does not follow back: no value, never a wrong one */
} bl_case_t;

static bool bl_finished(const rig_t *r)
{
    return r->arm.state != ARM_BACKLASH && !r->arm.bl.pending && arrived(r);
}

static void bl_rig(rig_t *r, const bl_case_t *c)
{
    rig_init_motor(r, c->ue6815_6 ? ue6815_6() : ue9017_36(), c->grams, c->mm, 0.85, 0.0);
    if (c->coulomb >= 0.0) { r->plant.coulomb = c->coulomb; r->plant.stiction = c->stiction; }
    r->plant.load_friction = c->load_friction;
    if (c->tooth_k > 0.0) { r->plant.tooth_k = c->tooth_k; }
    if (c->tooth_damping > 0.0) { r->plant.tooth_damping = c->tooth_damping; }
    if (c->current_tau > 0.0) { r->plant.current_tau = c->current_tau; }
    plant_backlash(&r->plant, c->backlash_deg);
    r->plant.rotor_coulomb = c->rotor_coulomb;
    r->plant.rotor_stiction = c->rotor_stiction;
    r->plant.cogging = c->cogging;
    r->plant.cog_per_rev = 84.0;
    r->plant.bus = r->plant.bus_max = r->plant.supply = 37.0;
    r->plant.dump = 200.0;
    set_cfg(r, 120U, 25000U, 100U);
    CHECK(joint_arm_set_load(&r->arm, (int32_t)c->grams, (int32_t)c->mm));
    enter(r);
    CHECK_EQ(joint_arm_request(&r->arm, ARM_REQ_CAL, 0), ARM_OK);
    run(r, 0.01, 0);
    run(r, 60.0, calibrated);
    run(r, 3.0, arrived);
    CHECK(r->arm.model_ready && r->arm.zero_valid && arrived(r));
}

static void backlash_case(const bl_case_t *c)
{
    rig_t r;
    bl_rig(&r, c);
    if (c->start_deg != 0.0) {
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, (int32_t)(c->start_deg * 1000.0)), ARM_OK);
        run(&r, 0.01, 0);
        run(&r, 10.0, arrived);
        CHECK(arrived(&r));
    }
    uint32_t faults = r.faults;
    /* it measures at the nearest bottom: never swings round to 0 first */
    double home = 360.0 * round(c->start_deg / 360.0), wander = 0.0;
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_BACKLASH, 0), ARM_OK);
    run(&r, 0.01, 0);
    arm_status_t st;
    joint_arm_status(&r.arm, &st);
    CHECK_EQ(st.backlash_mdeg, -1);
    FILE *dump = NULL;
    if (getenv("BLDUMP")) {
        char path[256];
        snprintf(path, sizeof(path), "%s/%s.txt", getenv("BLDUMP"), c->name);
        dump = fopen(path, "w");
    }
    double t0 = r.time, lift = 0.0, probe_iq = 0.0, measuring = 0.0;
    unsigned last_progress = 0U, progress_down = 0U;
    while (r.time < t0 + 150.0 && !bl_finished(&r)) {
        run(&r, 0.0005, 0);
        if (fabs(c->start_deg - home) < 10.0 && fabs(true_angle_deg(&r) - home) > wander) {
            wander = fabs(true_angle_deg(&r) - home);
        }
        if (dump && r.arm.state == ARM_BACKLASH && r.arm.bl.phase == 1U) {
            fprintf(dump, "R %u %d %.7f %.5f\n", r.arm.bl.stroke, r.arm.bl.dir, r.arm.phi, r.arm.iq);
        }
        if (r.arm.state != ARM_BACKLASH) { continue; }
        measuring += 0.0005;
        if (fabs(true_angle_deg(&r) - home) > lift) { lift = fabs(true_angle_deg(&r) - home); }
        if (fabs(r.arm.iq) > probe_iq) { probe_iq = fabs(r.arm.iq); }
        joint_arm_status(&r.arm, &st);
        CHECK_EQ(st.state, ARM_BACKLASH);
        if (st.progress < last_progress) { ++progress_down; }
        last_progress = st.progress;
    }
    if (dump) { fclose(dump); }
    joint_arm_status(&r.arm, &st);
    CHECK(bl_finished(&r));
    CHECK_EQ(progress_down, 0U);
    double got = st.backlash_mdeg / 1000.0, err = got - c->backlash_deg;
    double tol = fmax(0.15, 0.05 * c->backlash_deg);
    if (c->may_fail) {
        CHECK(st.backlash_fail != ARM_BL_FAIL_NONE || fabs(err) <= tol);
    } else {
        CHECK_EQ(st.backlash_fail, ARM_BL_FAIL_NONE);
        CHECK(st.backlash_valid >= ARM_BL_STROKES - 1U);
        CHECK(fabs(err) <= tol);
        CHECK(st.backlash_spread_mdeg / 1000.0 <= 2.0 * tol);
    }
    CHECK_EQ(r.faults, faults);
    CHECK(probe_iq < 3.0);
    /* back at the bottom: within half the backlash and the friction's dead band */
    double g_nm = 9.80665 * r.plant.moment;
    double dead_deg = asin(fmin(1.0, (r.plant.stiction + 0.1) / g_nm)) / DEGR;
    CHECK(fabs(true_angle_deg(&r) - home) < 0.5 * c->backlash_deg + dead_deg + 0.5);
    CHECK(wander < 10.0);
    bool bad = c->may_fail ? st.backlash_fail == ARM_BL_FAIL_NONE && fabs(err) > tol :
        fabs(err) > tol || st.backlash_valid < ARM_BL_STROKES - 1U;
    fprintf(stderr, "  ARMBL %s: %.2f deg backlash, measured %.3f (spread %.3f, %u pairs), load moved %.1f deg, "
            "probe |Iq| <= %.2f A, %.0f s, off the bottom <= %.1f deg\n", c->name, c->backlash_deg, got,
            st.backlash_spread_mdeg / 1000.0, (unsigned)st.backlash_valid, lift, probe_iq, measuring, wander);
    if (bad) {
        for (unsigned i = 0; i < r.arm.bl.done; ++i) {
            const arm_bl_stroke_t *s = &r.arm.bl.strokes[i];
            fprintf(stderr, "    pair %u dir %+d: %d mdeg, friction %d mA (rms %u), fit points %u, bad %u\n", i + 1U,
                    s->dir, (int)s->backlash_mdeg, s->free_ma, s->ripple_ma, s->leave_n, s->bad_at);
        }
    }
}

static void test_backlash_measure(void)
{
    /* bench friction, measured 2026-12-10 at the bottom: inside the play the rotor breaks loose at
     * about 0.5 A and slides at 0.3 A (sticks and slips); the gear itself little (the load follows
     * the rotor back down). */
#define BENCH 0.3, 0.4, 0.0, 1.0, 0.3, 0.0, 0.0, 0.0
    static const bl_case_t cases[] = {
        /* UE9017 100-36, 15 lb at 600 mm: little friction anywhere */
        {"UE9017-36 15 lb, light friction", false, 6804.0, 600.0, 3.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false},
        {"UE9017-36 15 lb, bench 2026-12-10", false, 6804.0, 600.0, 3.0, BENCH, 0.0, 1.6, false},
        {"UE9017-36 15 lb, 0.5 deg", false, 6804.0, 600.0, 0.5, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false},
        {"UE9017-36 15 lb, 1 deg", false, 6804.0, 600.0, 1.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false},
        {"UE9017-36 15 lb, bench, 0.5 deg", false, 6804.0, 600.0, 0.5, BENCH, 0.0, 1.6, false},
        {"UE9017-36 15 lb, bench, 1 deg", false, 6804.0, 600.0, 1.0, BENCH, 0.0, 1.6, false},
        {"UE9017-36 15 lb, bench, 6 deg", false, 6804.0, 600.0, 6.0, BENCH, 0.0, 1.6, false},
        {"UE9017-36 15 lb, bench, no rotor stiction", false, 6804.0, 600.0, 3.0, BENCH, 0.0, 0.0, false},
        {"UE9017-36 15 lb, bench, from 60 deg", false, 6804.0, 600.0, 3.0, BENCH, 60.0, 1.6, false},
        /* hanging one turn round (the bench, 2026-12-09: 362 deg): measured there */
        {"UE9017-36 15 lb, bench, at 358 deg", false, 6804.0, 600.0, 3.0, BENCH, 358.0, 1.6, false},
        /* friction inside the play over the first guess plus the lift */
        {"UE9017-36 15 lb, stiff rotor", false, 6804.0, 600.0, 3.0, 0.3, 0.4, 0.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false},
        {"UE9017-36 5 lb", false, 2268.0, 600.0, 3.0, 0.3, 0.4, 0.0, 0.3, 0.1, 0.0, 0.0, 0.0, 0.0, 0.5, false},
        {"UE9017-36 5 lb, stiff rotor", false, 2268.0, 600.0, 3.0, 0.3, 0.4, 0.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, false},
        /* the light rotor in ~10 deg of free play (86-6 bench), bare arm: its
         * friction holds it wherever it is pushed, it never follows back */
        {"UE6815-6 bare arm, 10 deg", true, 0.0, 0.0, 10.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1000.0, 0.3, 0.0005, 0.0, 0.0, true},
        /* gear friction over the weight at the lift (the fit to fast moves, simseq COUL 2.8 STIC 3.5):
         * the load stays up when the rotor turns back. No value then, never a wrong one. */
        {"UE9017-36 15 lb, load held by the gear", false, 6804.0, 600.0, 3.0, 2.8, 3.5, 0.0, 0.0, 0.0,
         0.0, 0.0, 0.0, 0.0, 0.0, true},
        {"UE9017-36 15 lb, load sticks and slips", false, 6804.0, 600.0, 3.0, 1.0, 1.3, 0.0, 0.0, 0.0,
         0.0, 0.0, 0.0, 0.0, 0.0, true},
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) { backlash_case(&cases[i]); }
#undef BENCH

    /* Refusals and aborts. */
    bl_case_t c = cases[1];
    rig_t r;
    bl_rig(&r, &c);
    /* a light load shows no clear flank */
    rig_t light;
    bl_case_t lc = c;
    lc.grams = 0.0;
    lc.mm = 0.0;
    lc.coulomb = -1.0;
    bl_rig(&light, &lc);
    CHECK_EQ(joint_arm_request(&light.arm, ARM_REQ_BACKLASH, 0), ARM_ERR_LOAD);
    /* STOP mid-way: no result, the brake */
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_BACKLASH, 0), ARM_OK);
    run(&r, 8.0, 0);
    CHECK_EQ(r.arm.state, ARM_BACKLASH);
    arm_input_t in = sense(&r);
    joint_arm_leave(&r.arm, true);
    joint_arm_brake_start(&r.arm, &in);
    r.braking = true;
    arm_status_t st;
    joint_arm_status(&r.arm, &st);
    CHECK_EQ(st.state, ARM_OFF);
    CHECK_EQ(st.backlash_fail, ARM_BL_FAIL_ABORT);
    CHECK_EQ(st.backlash_mdeg, -1);
    run(&r, 10.0, 0);
    CHECK(!r.braking);
    /* another command mid-way ends it and runs */
    enter(&r);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_BACKLASH, 0), ARM_OK);
    run(&r, 8.0, 0);
    CHECK_EQ(r.arm.state, ARM_BACKLASH);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 30000), ARM_OK);
    run(&r, 0.01, 0);
    CHECK_EQ(r.arm.state, ARM_MOVING);
    run(&r, 10.0, arrived);
    CHECK(arrived(&r));
    CHECK(fabs(true_angle_deg(&r) - 30.0) < 3.0);
    joint_arm_status(&r.arm, &st);
    CHECK_EQ(st.backlash_fail, ARM_BL_FAIL_ABORT);
    CHECK_EQ(r.faults, 0U);
    /* again from 30 deg (found in review): on the way down the progress is
     * 0, not the stroke the aborted run had reached */
    CHECK(r.arm.bl.stroke > 0U);
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_BACKLASH, 0), ARM_OK);
    run(&r, 0.5, 0);
    CHECK(r.arm.bl.pending);
    joint_arm_status(&r.arm, &st);
    CHECK_EQ(st.state, ARM_BACKLASH);
    CHECK_EQ(st.progress, 0U);
}

/* Torque through the gear teeth, in A of motor current: what the motor's
 * shaft carries. */
static double shaft_a(const plant_t *p)
{
    double half = 0.5 * p->backlash, gap = p->theta_r - p->theta;
    double dead = gap > half ? gap - half : (gap < -half ? gap + half : 0.0);
    double k = p->tooth_k > 0.0 ? p->tooth_k : 3000.0;
    return dead != 0.0 ? (k * dead + p->tooth_damping * (p->omega_r - p->omega)) / p->kt : 0.0;
}

typedef struct { double shaft, iq, acc, jerk; float last_a; } wear_t;

/* Run for seconds (or until done): the hardest the shaft is worked, and the
 * reference's largest acceleration and one-step change of it (deg/s^2). */
static void watch_wear(rig_t *r, wear_t *w, double seconds, bool (*done)(const rig_t *))
{
    for (double end = r->time + seconds; r->time < end;) {
        run(r, 0.0005, 0);
        w->shaft = fmax(w->shaft, fabs(shaft_a(&r->plant)));
        w->iq = fmax(w->iq, fabs(r->arm.iq));
        w->acc = fmax(w->acc, fabs(r->arm.a_ref) / DEGR);
        w->jerk = fmax(w->jerk, fabs(r->arm.a_ref - w->last_a) / DEGR);
        w->last_a = r->arm.a_ref;
        if (done && done(r)) { return; }
    }
}

static void test_soft_on_the_shaft(void)
{
    /* UE9017 100-36 with 10 lb at 600 mm (9.4 A hold it at 90 deg), 2.8 deg
     * of backlash, 40 A allowed, the fastest ARMCFG there is. With 15 lb its
     * motor shaft was twisted out of shape (found 2026-12-15). The planner
     * before could load it with twice the weight, a jam with the full 40 A. */
    rig_t r;
    arm_motor_t m = ue9017_36();
    m.i_max = 40.0f;
    rig_init_motor(&r, m, 4536.0, 600.0, 0.80, 0.0);
    plant_backlash(&r.plant, 2.8);
    r.plant.coulomb = 2.0; r.plant.stiction = 2.5; r.plant.load_friction = 0.05;
    r.plant.rotor_coulomb = 1.2; r.plant.rotor_stiction = 1.5;
    r.plant.bus = r.plant.bus_max = r.plant.supply = 37.0;
    r.plant.dump = 400.0;
    arm_config_t c = {360U, 20000U, 20000U, 40000U, 360U, 400U};
    CHECK(joint_arm_set_config(&r.arm, &c));
    CHECK(joint_arm_set_load(&r.arm, 4536, 600));
    enter(&r);
    double hold = 9.80665 * r.plant.moment / r.plant.kt;
    wear_t cal = {0}, w = {0}, stop = {0}, jam = {0};
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_CAL, 0), ARM_OK);
    run(&r, 0.01, 0);
    watch_wear(&r, &cal, 60.0, calibrated);
    CHECK_EQ(r.arm.state, ARM_HOLDING);
    watch_wear(&r, &cal, 2.0, arrived);
    static const int32_t targets[] = {90000, 0, 5000, -90000, 170000, 0, 360000, 0};
    for (size_t k = 0; k < sizeof targets / sizeof targets[0]; ++k) {
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, targets[k]), ARM_OK);
        run(&r, 0.0005, 0);
        watch_wear(&r, &w, 10.0, arrived);
        CHECK(arrived(&r));
        CHECK(fabs(r.arm.phi / DEGR - targets[k] / 1000.0) < 0.5);
        CHECK(r.arm.overshoot < 0.5 * DEGR);
    }
    /* New targets, a turn back and an ARMHOLD in the middle of it all. */
    static const int32_t jerky[] = {120000, -60000, 90000, 30000, -120000, 0};
    for (int round = 0; round < 5; ++round) {
        for (size_t k = 0; k < sizeof jerky / sizeof jerky[0]; ++k) {
            CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, jerky[k]), ARM_OK);
            watch_wear(&r, &w, 0.15 + 0.22 * round, 0);
        }
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_HOLD, 0), ARM_OK);
        watch_wear(&r, &w, 0.2, 0);
    }
    watch_wear(&r, &w, 5.0, arrived);
    /* A new target right ahead at full speed, nearer than it can stop: past
     * it and back, no jerk. */
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 0), ARM_OK);
    watch_wear(&r, &w, 10.0, 0);
    for (int32_t ahead = 2000; ahead <= 50000; ahead += 4000) {
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 160000), ARM_OK);
        watch_wear(&r, &w, 0.9, 0);
        int32_t near_mdeg = (int32_t)(r.arm.plan_p / DEGR * 1000.0) + ahead;
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, near_mdeg), ARM_OK);
        run(&r, 0.0005, 0);
        watch_wear(&r, &w, 8.0, arrived);
        CHECK(arrived(&r));
        CHECK(fabs(r.arm.phi / DEGR - near_mdeg / 1000.0) < 0.5);
        CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 0), ARM_OK);
        run(&r, 0.0005, 0);
        watch_wear(&r, &w, 8.0, arrived);
    }
    CHECK_EQ(joint_arm_swing(&r.arm, -60000, 60000), ARM_OK);
    watch_wear(&r, &w, 12.0, 0);
    CHECK(r.arm.swinging);
    CHECK_EQ(r.faults, 0);
    CHECK(cal.shaft < 1.15 * hold);
    CHECK(w.shaft < 1.4 * hold); /* a full turn still speeds up while it lifts past 90 deg; the rest 1.1 */
    CHECK(cal.acc < 201.0 && w.acc < 1.25 * 200.0 + 1.0); /* catching a late stop may take 25 % more */
    CHECK(cal.jerk < 1.1 && w.jerk < 1.1); /* 200 deg/s^2 over 600 steps, doubled when turned round */
    /* STOP at full speed, going down. */
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 150000), ARM_OK);
    run(&r, 10.0, arrived);
    rig_t up = r;
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, -90000), ARM_OK);
    while (true_angle_deg(&r) > 80.0) { run(&r, 0.0005, 0); }
    double speed = fabs(r.plant.omega) / DEGR;
    arm_input_t in = sense(&r);
    joint_arm_leave(&r.arm, true);
    joint_arm_brake_start(&r.arm, &in);
    r.braking = true;
    watch_wear(&r, &stop, 2.0, 0);
    CHECK(speed > 100.0);
    CHECK(stop.iq < 1.3 * hold + 2.1);
    CHECK(stop.shaft < 1.8 * hold);
    CHECK(fabs(r.plant.omega) < 60.0 * DEGR);
    /* A jam on the way up: the PD adds a few amps, not the 40 A allowed. */
    r = up;
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 0), ARM_OK);
    run(&r, 10.0, arrived);
    r.plant.stop_deg = 45.0;
    CHECK_EQ(joint_arm_request(&r.arm, ARM_REQ_MOVE, 90000), ARM_OK);
    for (double end = r.time + 3.0; r.time < end && !r.faults;) { watch_wear(&r, &jam, 0.0005, 0); }
    CHECK(r.faults & MOTOR_FAULT_STALL);
    CHECK(jam.iq < 1.5 * hold);
    fprintf(stderr, "  UE9017-36 10 lb, 40 A allowed, hold %.1f A: shaft %.1f A calibrating, %.1f A moving (at most %.0f deg/s^2, "
            "%.2f per step); STOP at %.0f deg/s %.1f A (shaft %.1f A); jammed %.1f A\n",
            hold, cal.shaft, w.shaft, w.acc, w.jerk, speed, stop.iq, stop.shaft, jam.iq);
}

void test_arm(void)
{
    test_soft_on_the_shaft();
    test_commands();
    test_store();
    test_mismatch_and_requests();
    test_calibration_and_moves();
    test_heavy_load_regen();
    test_brake();
    test_prediction();
    test_failed_fit_high();
    test_stall();
    test_heavy_user_load();
    test_config_latch();
    test_brake_from_speed();
    test_speed_change_mid_move();
    test_guards();
    test_no_regen_descent();
    test_dump_load();
    test_current_ceiling();
    test_cal_after_repair();
    test_full_current_ue9017_6();
    test_swing();
    test_dump_overclaim();
    test_dump_seen();
    test_high_supply();
    test_gear_backlash();
    test_light_rotor_soft_gear();
    test_learning_with_id();
    test_learning_short_moves();
    test_learning_wrong_inertia();
    test_pass_inside_limit();
    test_arrival_no_creep();
    test_regen_edges();
    test_no_speed_jump();
    test_backlash_measure();
}
