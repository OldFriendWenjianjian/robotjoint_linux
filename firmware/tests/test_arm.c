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
    double bus, bus_max, supply;
    double stop_deg;              /* > 0: a hard stop at this angle */
    /* sensing */
    int64_t history[8];
    unsigned tick;
} plant_t;

static arm_motor_t ue6815(void)
{
    return (arm_motor_t){0.15f / 1.41421356f, 0.55f, 2.9e-5f, 36U, 4U};
}

static void plant_init(plant_t *p, double grams, double mm, double efficiency, double offset_deg)
{
    memset(p, 0, sizeof(*p));
    double m = grams / 1000.0, d = mm / 1000.0;
    p->moment = 1.1497 * 0.336 + m * d;
    p->inertia = 0.1774 + m * d * d + 2.9e-5 * 36.0 * 36.0;
    p->kt = 0.15 / sqrt(2.0) * 36.0 * efficiency;
    p->coulomb = 0.35;
    p->stiction = 0.5;
    p->viscous = 0.08;
    p->offset = offset_deg * DEGR;
    p->bus = p->bus_max = p->supply = 24.0;
}

static int64_t plant_counts(const plant_t *p)
{
    return (int64_t)floor((p->theta - p->offset) * 36.0 * 16384.0 / (2.0 * PI));
}

/* 20 kHz plant step with a 0.25 ms current loop. */
static void plant_step(plant_t *p, double iq_ref, double id_ref)
{
    const double dt = 1.0 / 20000.0, tau = 0.00025;
    p->iq += (iq_ref - p->iq) * dt / tau;
    p->id += (id_ref - p->id) * dt / tau;
    double drive = p->kt * p->iq - 9.80665 * p->moment * sin(p->theta);
    if (fabs(p->omega) < 1e-4 && fabs(drive) <= p->stiction) {
        p->omega = 0.0;
    } else {
        double dir = fabs(p->omega) >= 1e-4 ? (p->omega > 0 ? 1.0 : -1.0) : (drive > 0 ? 1.0 : -1.0);
        double next = p->omega + (drive - dir * p->coulomb - p->viscous * p->omega) / p->inertia * dt;
        if (fabs(p->omega) >= 1e-4 && next * p->omega < 0.0) { next = 0.0; } /* friction stops it */
        p->omega = next;
    }
    p->theta += p->omega * dt;
    if (p->stop_deg > 0.0 && p->theta > p->stop_deg * DEGR) {
        p->theta = p->stop_deg * DEGR;
        if (p->omega > 0.0) { p->omega = 0.0; }
    }
    /* Bus: electrical power into the motor; the supply only sources. */
    double wm = p->omega * 36.0;
    double power = 0.15 / sqrt(2.0) * p->iq * wm + 1.5 * 0.55 * (p->iq * p->iq + p->id * p->id) + 1.0;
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
    double omega = p->tick > 4U ? (double)(now - old) / 0.002 * 2.0 * PI / (16384.0 * 36.0) : 0.0;
    return (arm_input_t){now, (float)omega, (float)p->bus, p->tick > 4U};
}

static void rig_init(rig_t *r, double grams, double mm, double efficiency, double offset_deg)
{
    memset(r, 0, sizeof(*r));
    joint_arm_init(&r->arm);
    arm_motor_t m = ue6815();
    joint_arm_set_motor(&r->arm, &m);
    plant_init(&r->plant, grams, mm, efficiency, offset_deg);
    r->plant.theta = 0.0; /* hanging at the true bottom */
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
    CHECK(r->arm.last_settle_ms <= 150U);
    CHECK(r->arm.overshoot < 2.0 * DEGR);
    CHECK_EQ(r->faults, 0);
    if (fabs(err) >= 1.0 || r->arm.last_settle_ms > 150U || r->arm.overshoot >= 2.0 * DEGR) {
        fprintf(stderr, "  move to %d: err %.3f deg settle %u ms overshoot %.3f deg t %.2f s\n",
                (int)target_mdeg, err, (unsigned)r->arm.last_settle_ms,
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
    move_and_check(&r, -90000, 5.0);   /* descent part limited to 60 deg/s */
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
    plant_init(&r.plant, 1000.0, 400.0, 0.80, 0.0);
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
    CHECK_EQ(c.arm_config.down, 60);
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
}
