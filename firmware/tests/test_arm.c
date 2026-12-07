/* Swing-arm controller against a simulated pendulum, gearbox friction,
 * encoder quantization, current loop lag and a 470 uF bus that the supply
 * cannot sink. Also the ARM text commands and the arm store. */
#include "test.h"
#include "joint_arm.h"
#include "arm_store.h"
#include "joint_command.h"
#include <math.h>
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
    double theta_r, omega_r;      /* rotor at the output (two-mass), the encoder side */
    double bus, bus_max, supply;
    double stop_deg;              /* > 0: a hard stop at this angle */
    double push;                  /* N m on the arm from outside (a hand) */
    double id_torque;             /* extra torque per Iq, per A of |Id| (UE9017 100-6: ~6 %) */
    double load_friction;         /* gear friction per N m of gravity load (bench: ~0.12) */
    int flank;                    /* backlash: tooth flank last in contact (+1 / -1) */
    unsigned flank_changes;       /* times the rotor crossed the backlash to the other flank */
    /* sensing */
    int64_t history[8];
    unsigned tick;
} plant_t;

static arm_motor_t ue6815(void)
{
    return (arm_motor_t){0.15f / 1.41421356f, 0.55f, 2.9e-5f, 36U, 4U};
}

static arm_motor_t ue9017_6(void)
{
    return (arm_motor_t){0.16f / 1.41421356f, 0.1845f, 1.2e-4f, 6U, 1U};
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
    const double dt = 1.0 / 20000.0, tau = 0.00025;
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
        double tooth = dead != 0.0 ? 3000.0 * dead + p->tooth_damping * (p->omega_r - p->omega) : 0.0;
        p->omega_r += (kt * p->iq - tooth - 0.002 * p->omega_r) / p->rotor * dt;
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
    double energy = 0.5 * 470e-6 * p->bus * p->bus - power * dt;
    double floor_energy = 0.5 * 470e-6 * p->supply * p->supply;
    if (energy < floor_energy) { energy = floor_energy; }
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
    while (r.time < 1e9 && fabs(r.plant.omega) < 250.0 * DEGR && r.arm.running) {
        run(&r, 0.0005, 0);
        if (fabs(r.plant.omega) > peak) { peak = fabs(r.plant.omega); }
        if (r.arm.state == ARM_HOLDING && r.arm.arrived) { break; }
    }
    CHECK(fabs(r.plant.omega) >= 250.0 * DEGR);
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
    run(&r, 0.6, 0);
    CHECK(fabs(r.plant.omega) > 300.0 * DEGR);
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
    CHECK(over > 100.0 && over < 1.15 * peak);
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
    CHECK(worst_creep < 0.03);
    CHECK(worst_settle < 280.0); /* in place, not the 300 ms timeout */
    CHECK_EQ(r.faults, 0);
    fprintf(stderr, "  load friction 0.12: worst lag moving %.3f deg (stopping %.3f), error at arrival %.3f deg, "
            "creep after it %.3f deg, settle %.0f ms\n", worst_lag, worst_land, worst_err, worst_creep, worst_settle);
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
    /* 180 deg/s: the long rises (0 -> +-180, the full turns) cruise without
     * Id and are learned (the gate only drops the samples with Id); G still
     * stays. */
    c.vmax = c.down = 180U;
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
    fprintf(stderr, "  Id torque 6 %%/A: G %.2f -> %.2f A after 30 moves at 360 deg/s, %.2f A after 20 at 180 "
            "(%d learned G), |Id| max %.1f A\n", g0, g1, g2, learned, r.max_abs_id);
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
    CHECK_EQ(parse("ARMCFG 180 1500 3000 13000").type, CMD_INVALID);
    CHECK_EQ(parse("ARMCFG 180 1500 3000 6000 200").type, CMD_INVALID);
    c = parse("ARMCFG RESET");
    CHECK_EQ(c.type, CMD_ARM_CONFIG);
    CHECK_EQ(c.arm_config.vmax, 180);
    CHECK_EQ(parse("ARMLOG").type, CMD_ARM_LOG);
    CHECK_EQ(parse("ARMFORGET").type, CMD_ARM_FORGET);
    CHECK(joint_command_is_motion(CMD_ARM_CAL) && joint_command_is_motion(CMD_ARM_MOVE) &&
          joint_command_is_motion(CMD_ARM_HOLD));
    CHECK(!joint_command_is_motion(CMD_ARM_LOAD));
    CHECK(joint_command_can_text_error(CMD_ARM_MOVE) == NULL);
    CHECK(joint_command_can_text_error(CMD_ARM_CAL) == NULL);
    CHECK(joint_command_can_text_error(CMD_POSITION) != NULL);
    CHECK(joint_command_is_query(CMD_ARM_LOG));
}

void test_arm(void)
{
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
    test_gear_backlash();
    test_learning_with_id();
    test_arrival_no_creep();
    test_regen_edges();
}
