#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "current_envelope.h"
#include "joint_fault.h"
#include "joint_phase_mapping.h"
#include "joint_arm.h"

/* HSI16 feeds a 150 MHz PLL; all timer and peripheral buses run at /1. */
#define MOTOR_TIMER_CLOCK_HZ       150000000UL
#define MOTOR_PWM_FREQUENCY_HZ     20000UL
#define MOTOR_PWM_ARR              ((MOTOR_TIMER_CLOCK_HZ / (2UL * MOTOR_PWM_FREQUENCY_HZ)) - 1UL)
/* DTG=0x8B gives 2*(64+11) timer ticks = 1 us at 150 MHz. */
#define MOTOR_DEADTIME_DTG         0x8BU
#define MOTOR_DEADTIME_TIMER_TICKS 150U
#define MOTOR_SPEED_TARGET_LIMIT_RPM    2500
#define MOTOR_SPEED_ABSOLUTE_LIMIT_RPM  3570
#define MOTOR_SPEED_START_MOD_MIN_PERMILLE      40U
#define MOTOR_SPEED_START_MOD_MAX_PERMILLE     200U
#define MOTOR_SPEED_START_MOD_DEFAULT_PERMILLE  80U
#define MOTOR_VOLTAGE_LIMIT_MIN_PERMILLE     20U
#define MOTOR_VOLTAGE_LIMIT_MAX_PERMILLE   1350U
#define MOTOR_VOLTAGE_LINEAR_LIMIT_PERMILLE 1154U
#define MOTOR_VOLTAGE_LIMIT_DEFAULT_PERMILLE 1000U
/* ADC12 at HCLK/4: 12.5 acquisition + 12.5 conversion clocks per rank.
 * OC4 PWM2 rises at CNT=16 on the up-count side. */
#define MOTOR_ADC_SAMPLE_CYCLES_X2         25U
#define MOTOR_ADC_TRIGGER_AFTER_ZERO_TICKS 16U
#define MOTOR_ADC_HOLD_AFTER_ZERO_TICKS    75U
#define MOTOR_ADC_SECOND_RANK_DELAY_TICKS 100U
/* CP2624 V02 schematic: R4/R37/R71 = 0.5 mOhm low-side shunts. Each
 * LRA8551 difference amplifier input leg is 620 + 390 ohm (R47/R38 etc.)
 * with 43k + 7.5k feedback to a 1.65 V reference:
 * gain = 50500 / 1010 = 50 V/V, 25 mV/A (ADC range about +/-66 A).
 * The LMV331 break comparators (REF 2.905 V) trip near 50 A. */
#define MOTOR_CURRENT_SENSE_SHUNT_UOHM       500U
#define MOTOR_CURRENT_SENSE_GAIN_Q1000 \
    (((43000UL + 7500UL) * 1000UL + 505UL) / (620UL + 390UL))
#define MOTOR_CURRENT_SENSE_UV_PER_A \
    ((MOTOR_CURRENT_SENSE_SHUNT_UOHM * MOTOR_CURRENT_SENSE_GAIN_Q1000 + \
      500UL) / 1000UL)
#define MOTOR_BUS_DIVIDER_TOP_OHM          56000UL
#define MOTOR_BUS_DIVIDER_BOTTOM_OHM        2400UL
#define MOTOR_BUS_MIN_MV                    8000U
#define MOTOR_BUS_MAX_MV                   55000U
#define MOTOR_AUXILIARY_MIN_MV             10000U
#define MOTOR_AUXILIARY_MAX_MV             16000U
#define MOTOR_POWER_MONITOR_PERIOD_MS         10U
#define MOTOR_POWER_MONITOR_TIMEOUT_MS       100U
#define MOTOR_POWER_MONITOR_CONVERSION_TIMEOUT_MS  2U
#define MOTOR_POWER_MONITOR_GOOD_SAMPLES       3U
#define MOTOR_MOS_TEMP_LIMIT_MC          105000L
#define MOTOR_MOS_TEMP_TRIP_MS               100U
#define MOTOR_MOTOR_TEMP_LIMIT_MC        125000L
#define MOTOR_POSITION_TARGET_LIMIT_COUNTS 1000000000L
#define MOTOR_POSITION_MAX_SPEED_RPM      2500
#define MOTOR_HOST_TIMEOUT_MS             1500U

/* Stopped-only tuning. Speed units: 0.001 mA/rpm and 0.001 mA/(rpm*s).
 * Position units: motor mRPM / encoder count; D and position I stay zero. */
#define MOTOR_SPEED_KP_MIN 500U
#define MOTOR_SPEED_KP_MAX 5000U
#define MOTOR_SPEED_KI_MAX 10000U
#define MOTOR_POSITION_SPEED_WINDOW_MS 2U
#define MOTOR_POSITION_KP_MIN 4U
#define MOTOR_POSITION_KP_MAX 55U
typedef struct {
    uint16_t speed_kp;
    uint16_t speed_ki;
    uint16_t position_kp;
    uint16_t speed_window_ms;
} motor_loop_config_t;
#define MOTOR_LOOP_CONFIG_DEFAULT {2500U, 5000U, 40U, 20U}
/* Inner-shaft units: mA/degree, mA/rpm, mA. Endpoint impedance is
 * smoothly introduced over the final quarter motor revolution. */
typedef struct {
    uint16_t stiffness_ma_degree;
    uint16_t damping_ma_rpm;
    uint16_t current_ma;
} motor_position_hold_config_t;
#define MOTOR_POSITION_HOLD_DEFAULT {80U, 25U, 4000U}
/* UE9017 hold default (stiffer damping for the larger rotor). */
#define MOTOR_POSITION_HOLD_UE9017 {91U, 50U, 4000U}
static inline bool motor_position_hold_config_valid(const motor_position_hold_config_t *c)
{
    return c && c->stiffness_ma_degree >= 1U && c->stiffness_ma_degree <= 50000U &&
        c->damping_ma_rpm >= 1U && c->damping_ma_rpm <= 50U &&
        c->current_ma >= 200U && c->current_ma <= 50000U;
}
bool motor_control_set_position_hold_config(const motor_position_hold_config_t *config);
void motor_control_get_position_hold_config(motor_position_hold_config_t *config);
void motor_control_get_default_position_hold_config(motor_position_hold_config_t *config);
void motor_control_get_default_current_config(motor_current_config_t *config);
static inline bool motor_loop_config_valid(const motor_loop_config_t *c)
{
    return c && c->speed_kp >= MOTOR_SPEED_KP_MIN && c->speed_kp <= MOTOR_SPEED_KP_MAX &&
        c->speed_ki <= MOTOR_SPEED_KI_MAX &&
        c->position_kp >= MOTOR_POSITION_KP_MIN && c->position_kp <= MOTOR_POSITION_KP_MAX &&
        (c->speed_window_ms == 10U || c->speed_window_ms == 20U || c->speed_window_ms == 40U);
}
bool motor_control_set_loop_config(const motor_loop_config_t *config);
void motor_control_get_loop_config(motor_loop_config_t *config);

bool motor_control_set_current_config(const motor_current_config_t *config);
void motor_control_get_current_config(motor_current_config_t *config, uint16_t *used_ms);
/* Persistent electrical commutation offset, never mechanical/multi-turn position. */
/* Runtime parameter snapshot; independent from electrical calibration. */
bool motor_control_save_parameters(void);
bool motor_control_load_parameters(void);
bool motor_control_default_parameters(void);
uint32_t motor_control_saved_parameter_status(void);
uint32_t motor_control_saved_parameter_sequence(void);
uint16_t motor_control_saved_parameter_motor(void);
bool motor_control_profile_enabled(void);
bool motor_control_save_profile(void);
bool motor_control_parameters_dirty(void);
bool motor_control_save_calibration(void);
bool motor_control_restore_calibration(void);
bool motor_control_clear_calibration(void);
uint32_t motor_control_saved_calibration_status(void); /* 0 empty, 1 match, 2 mismatch, 3 unsupported */
uint16_t motor_control_saved_calibration_zero(void);

/* Direction confirmed for the assembled motor and phase mapping. */
#define MOTOR_ENCODER_DIRECTION    (-1)
#if (MOTOR_ENCODER_DIRECTION != 1) && (MOTOR_ENCODER_DIRECTION != -1)
#error "MOTOR_ENCODER_DIRECTION must be 1 or -1"
#endif

typedef enum
{
    MOTOR_TYPE_100_6 = 1,   /* UE9017, 6:1 */
    MOTOR_TYPE_100_36 = 2,  /* UE9017, 36:1 */
    MOTOR_TYPE_68_6 = 3,    /* UE6815, 6:1; Qt display 86-6 */
    MOTOR_TYPE_68_36 = 4    /* UE6815, 36:1; Qt display 86-36 */
} motor_type_t;

/* The hold current defaults to the motor's ceiling: ICC/ICP alone limit the
 * current in every mode (user's choice, 2026-12-14). */
static inline motor_position_hold_config_t motor_default_position_hold(motor_type_t type)
{
    bool ue9017 = type == MOTOR_TYPE_100_6 || type == MOTOR_TYPE_100_36;
    motor_position_hold_config_t c = ue9017 ?
        (motor_position_hold_config_t)MOTOR_POSITION_HOLD_UE9017 :
        (motor_position_hold_config_t)MOTOR_POSITION_HOLD_DEFAULT;
    c.current_ma = ue9017 ? MOTOR_UE9017_CURRENT_MAX_MA : MOTOR_UE6815_CURRENT_MAX_MA;
    return c;
}

/* PVEL default must stay inside the PERF=0 speed range of every model. */
static inline uint16_t motor_default_position_speed(motor_type_t type)
{
    (void)type;
    return MOTOR_SPEED_TARGET_LIMIT_RPM;
}

static inline bool motor_type_is_ue9017(motor_type_t type)
{
    return type == MOTOR_TYPE_100_6 || type == MOTOR_TYPE_100_36;
}

/* mA, phase peak: the most current any mode may use (current_envelope.h). */
static inline uint16_t motor_type_current_max_ma(motor_type_t type)
{
    return motor_type_is_ue9017(type) ? MOTOR_UE9017_CURRENT_MAX_MA : MOTOR_UE6815_CURRENT_MAX_MA;
}

/* Default ICC = ICP = the motor's ceiling, no peak time: one setting, at
 * the full value unless lowered, limits the current in every mode (SPEED,
 * POSITION, IFSPEED, the arm). User's choice, 2026-12-14. */
static inline motor_current_config_t motor_default_current_config(motor_type_t type)
{
    uint16_t max = motor_type_current_max_ma(type);
    return (motor_current_config_t){max, max, 0U, 2000U, 5000U, 5000U};
}

static inline uint8_t motor_type_gear_ratio(motor_type_t type)
{
    return (type == MOTOR_TYPE_100_6 || type == MOTOR_TYPE_68_6) ? 6U : 36U;
}

static inline uint8_t motor_type_pole_pairs(motor_type_t type)
{
    return motor_type_is_ue9017(type) ? 21U : 13U;
}

/* Motor-side rpm. PERF=0 keeps the 2500 rpm rated speed for every model;
 * PERF=1 opens the datasheet maximum (UE9017 3020, UE6815 3570 rpm). */
static inline uint16_t motor_type_speed_limit_rpm(motor_type_t type, bool performance)
{
    if (!performance) { return MOTOR_SPEED_TARGET_LIMIT_RPM; }
    return motor_type_is_ue9017(type) ? 3020U : 3570U;
}

/* Voltage-vector ceiling: 1000 permille linear SVPWM unless PERF=1. */
static inline uint16_t motor_type_voltage_limit_permille(motor_type_t type, bool performance)
{
    if (!performance) { return MOTOR_VOLTAGE_LIMIT_DEFAULT_PERMILLE; }
    return motor_type_is_ue9017(type) ? MOTOR_VOLTAGE_LIMIT_MAX_PERMILLE :
        MOTOR_VOLTAGE_LINEAR_LIMIT_PERMILLE;
}

typedef enum
{
    MOTOR_MODE_DISABLED = 0,
    MOTOR_MODE_OPEN_LOOP,
    MOTOR_MODE_OPEN_LOOP_CURRENT,
    MOTOR_MODE_SPEED_CLOSED_LOOP,
    MOTOR_MODE_POSITION_CLOSED_LOOP,
    MOTOR_MODE_DIRECTION_PROBE,
    MOTOR_MODE_ARM,         /* swing arm, firmware/ARM.md */
    MOTOR_MODE_IF_SPEED     /* encoder-free speed: a turning current vector (IFSPEED, if_speed.h) */
} motor_mode_t;

enum
{
    MOTOR_FAULT_NONE        = 0U,
    MOTOR_FAULT_BREAK       = (1UL << 0),
    MOTOR_FAULT_ENCODER     = (1UL << 1),
    MOTOR_FAULT_OVERCURRENT = (1UL << 2),
    MOTOR_FAULT_CALIBRATION = (1UL << 3),
    MOTOR_FAULT_STALL       = (1UL << 4),
    MOTOR_FAULT_OVERSPEED   = (1UL << 5),
    MOTOR_FAULT_ADC         = (1UL << 6),
    MOTOR_FAULT_REVERSE     = (1UL << 7),
    MOTOR_FAULT_POWER       = (1UL << 8),
    MOTOR_FAULT_TEMPERATURE = (1UL << 9),
    MOTOR_FAULT_COMMUNICATION = (1UL << 10),
    MOTOR_FAULT_POSITION_LIMIT = (1UL << 11),
    MOTOR_FAULT_CPU = (1UL << 12)
};

enum
{
    MOTOR_ADC_ERROR_NONE          = 0U,
    MOTOR_ADC_ERROR_INIT          = (1UL << 0),
    MOTOR_ADC_ERROR_OFFSET        = (1UL << 1),
    MOTOR_ADC_ERROR_OVERRUN       = (1UL << 2),
    MOTOR_ADC_ERROR_VREF_RANGE    = (1UL << 3),
    MOTOR_ADC_ERROR_VREF_TIMEOUT  = (1UL << 4),
    MOTOR_ADC_ERROR_ZERO_NOISE    = (1UL << 5),
    MOTOR_ADC_ERROR_RUN_ZERO      = (1UL << 6),
    MOTOR_ADC_ERROR_POWER_MONITOR = (1UL << 7)
};

enum
{
    MOTOR_POWER_STATUS_NONE          = 0U,
    MOTOR_POWER_STATUS_NOT_READY     = (1UL << 0),
    MOTOR_POWER_STATUS_BUS_UNDERVOLT = (1UL << 1),
    MOTOR_POWER_STATUS_BUS_OVERVOLT  = (1UL << 2),
    MOTOR_POWER_STATUS_AUX_UNDERVOLT = (1UL << 3),
    MOTOR_POWER_STATUS_AUX_OVERVOLT  = (1UL << 4),
    MOTOR_POWER_STATUS_MOS_NTC       = (1UL << 5),
    MOTOR_POWER_STATUS_MOS_OVERTEMP  = (1UL << 6),
    MOTOR_POWER_STATUS_MOTOR_NTC     = (1UL << 7),
    MOTOR_POWER_STATUS_MOTOR_OVERTEMP = (1UL << 8),
    MOTOR_POWER_STATUS_TIMEOUT       = (1UL << 9)
};

typedef enum
{
    MOTOR_ADC_SELF_TEST_WAIT_VREF = 0,
    MOTOR_ADC_SELF_TEST_ZERO,
    MOTOR_ADC_SELF_TEST_PASS
} motor_adc_self_test_t;

typedef struct
{
    uint16_t u;
    uint16_t v;
    uint32_t sequence;
} motor_adc_sample_t;

typedef struct
{
    uint16_t u_min;
    uint16_t u_max;
    uint16_t v_min;
    uint16_t v_max;
    uint32_t current_abs_average_ma;
    uint32_t current_peak_ma;
    uint32_t current_control_peak_ma;
    uint32_t current_raw_peak_ma;
    uint8_t overcurrent_qualifier_peak;
    int32_t speed_min_mrpm;
    int32_t speed_max_mrpm;
    int32_t current_d_min_ma;
    int32_t current_d_max_ma;
    int32_t current_q_min_ma;
    int32_t current_q_max_ma;
    int32_t current_q_reference_min_ma;
    int32_t current_q_reference_max_ma;
    int32_t current_d_average_ma;
    int32_t current_q_average_ma;
    uint32_t samples;
} motor_adc_window_t;

typedef struct
{
    motor_mode_t mode;
    motor_type_t motor_type;
    bool motor_confirmed;
    uint8_t gear_ratio;
    uint8_t pole_pairs;
    bool performance_mode;
    bool overmodulation_enabled;
    uint16_t speed_limit_rpm;
    bool calibrated;
    bool position_reached;
    bool position_holding;
    bool position_limits_enabled;
    int32_t position_min_counts;
    int32_t position_max_counts;
    uint16_t position_max_speed_rpm;
    uint16_t host_age_ms;
    bool enabled;
    bool fault_input_high;
    bool pwm_main_output_enabled;
    bool pwm_break_flag;
    bool current_offsets_ready;
    bool encoder_valid;
    bool encoder_no_magnet;
    uint16_t encoder_raw_angle;
    uint16_t encoder_zero_angle;
    uint16_t electrical_angle_u16;
    uint16_t adc_u;
    uint16_t adc_v;
    uint16_t adc_v_late;
    uint16_t adc_w_measured;
    uint32_t adc_pair_fault_sequence;
    uint32_t adc_pair_fault_dma_flags;
    uint32_t adc_pair_fault_adc1;
    uint32_t adc_pair_fault_adc2;
    uint16_t adc_pair_fault_remaining;
    uint16_t adc_pair_fault_timer;
    uint8_t adc_pair_fault_reason;
    uint32_t adc_pair_fault_monitor;
    uint32_t adc_pair_fault_timer_cr1;
    uint16_t adc_u_offset;
    uint16_t adc_v_offset;
    uint16_t adc_u_run_offset;
    uint16_t adc_v_run_offset;
    uint8_t pwm_on_offset_samples;
    uint16_t pwm_on_u_span_mv;
    uint16_t pwm_on_v_span_mv;
    uint16_t pwm_on_u_rms_counts;
    uint16_t pwm_on_v_rms_counts;
    uint16_t pwm_on_u_shift_mv;
    uint16_t pwm_on_v_shift_mv;
    bool vdda_valid;
    bool vref_stable;
    motor_adc_self_test_t adc_self_test;
    uint8_t vref_stable_samples;
    uint16_t vref_stable_span_mv;
    uint16_t vrefint_adc;
    uint16_t vrefint_cal;
    uint16_t vdda_mv;
    uint16_t supply_12v_adc;
    uint16_t supply_12v_mv;
    uint16_t bus_adc;
    uint16_t bus_mv;
    uint16_t current_gain_bus_mv;
    int32_t current_kp_q20_permille_per_ma;
    int32_t current_ki_q20_permille_per_ma_sample;
    uint16_t mos_ntc_adc;
    uint16_t motor_ntc_adc;
    uint16_t motor_ntc_filtered_adc;
    uint16_t motor_ntc_sample_span_adc;
    int32_t mos_temperature_mc;
    int32_t motor_temperature_mc;
    bool mos_ntc_valid;
    bool motor_ntc_valid;
    bool motor_ntc_present;
    bool motor_ntc_sample_live;
    bool power_monitor_valid;
    uint16_t power_monitor_age_ms;
    uint8_t power_monitor_good_samples;
    uint8_t power_monitor_bad_samples;
    uint32_t power_fault_flags;
    uint32_t monitor_late_service, monitor_no_completion, monitor_queue_errors, monitor_stale_episodes;
    uint16_t adc_u_mv;
    uint16_t adc_v_mv;
    uint16_t adc_u_offset_mv;
    uint16_t adc_v_offset_mv;
    uint16_t zero_u_span_mv;
    uint16_t zero_v_span_mv;
    uint16_t zero_u_rms_counts;
    uint16_t zero_v_rms_counts;
    uint32_t zero_samples;
    uint32_t zero_test_failures;
    uint8_t offset_drift_samples;
    int32_t current_u_ma;
    int32_t current_v_ma;
    int32_t current_w_ma;
    int32_t speed_mrpm;
    bool speed_feedback_valid;
    uint16_t speed_feedback_age_ms;
    int32_t target_speed_mrpm;
    int32_t ramped_target_speed_mrpm;
    int64_t position_counts;
    int32_t target_position_counts;
    int64_t position_error_counts;
    int32_t position_speed_reference_mrpm;
    int32_t speed_integrator_ma;
    uint16_t speed_current_limit_ma;
    int32_t speed_phase_advance_mdeg;
    uint16_t speed_field_command_permille;
    uint16_t speed_field_modulation_permille;
    bool speed_current_limited;
    int32_t current_d_ma;
    int32_t current_q_ma;
    int32_t current_d_reference_ma;
    int32_t current_q_reference_ma;
    int32_t direction_probe_current_ma;
    uint16_t speed_start_modulation_permille;
    bool speed_kick_active;
    uint16_t speed_kick_elapsed_ms;
    uint16_t speed_kick_exit_qualify_ms;
    int16_t voltage_d_permille;
    int16_t voltage_q_permille;
    uint16_t voltage_magnitude_permille;
    uint16_t current_pi_limit_permille;
    bool current_pi_saturated;
    int16_t q_modulation_permille;
    int16_t applied_modulation_permille;
    uint16_t open_loop_phase_u16;
    uint16_t pwm_ccr1;
    uint16_t pwm_ccr2;
    uint16_t pwm_ccr3;
    uint32_t encoder_error_count;
    uint32_t encoder_prediction_reject_count;
    int32_t encoder_last_rejected_delta_counts;
    int32_t encoder_last_rejected_residual_counts;
    uint16_t encoder_sample_interval_us;
    uint16_t encoder_sample_max_interval_us;
    uint32_t encoder_sample_backlog_count;
    uint32_t adc_error_flags;
    uint32_t offset_recalibration_count;
    uint32_t adc_isr_cycles_last;
    uint32_t adc_isr_cycles_max;
    uint32_t foc_self_test_cycles;
    int32_t overcurrent_trip_u_ma;
    int32_t overcurrent_trip_v_ma;
    int32_t overcurrent_trip_w_ma;
    uint16_t overcurrent_trip_adc_u;
    uint16_t overcurrent_trip_adc_v;
    uint8_t overcurrent_trip_phase_mask;
    uint8_t overcurrent_trip_qualifier_samples;
    uint32_t overcurrent_trip_sequence;
    int32_t overcurrent_trip_speed_mrpm;
    int32_t overcurrent_trip_current_q_reference_ma;
    uint16_t overcurrent_trip_voltage_magnitude_permille;
    uint16_t overcurrent_trip_bus_mv;
    uint16_t overcurrent_trip_gain_bus_mv;
    uint16_t overcurrent_trip_electrical_angle_u16;
    uint16_t overcurrent_trip_pwm_ccr1;
    uint16_t overcurrent_trip_pwm_ccr2;
    uint16_t overcurrent_trip_pwm_ccr3;
    uint16_t overcurrent_trip_encoder_gap_us;
    uint16_t overcurrent_trip_encoder_age_us;
    uint32_t overcurrent_trip_encoder_reject_count;
    uint32_t fault_flags;
    joint_fault_snapshot_t fault_snapshot;
    uint32_t adc_sequence;
} motor_feedback_t;

void motor_control_init(void);

/* Select/confirm only with PWM disabled and no fault. Reset requires a new
 * confirmation, including when selecting the default 68-6 profile. */
bool motor_control_select_motor(motor_type_t motor_type);

/* phase_hz_milli is electrical frequency in 0.001 Hz units. */
void motor_control_set_open_loop(uint32_t phase_hz_milli,
                                 uint16_t modulation_permille);
void motor_control_set_open_loop_current(uint32_t phase_hz_milli,
                                         int32_t current_d_ma);
void motor_control_set_open_loop_phase(uint16_t phase_u16);
/* Encoder-free speed (IFSPEED). Starts only from standstill with the bridge
 * off: a current vector of the continuous setting (ICC) is held at 0° for
 * IF_SPEED_ALIGN_MS, then turns toward target_mrpm. Needs no encoder, no
 * calibration and no saved position. */
bool motor_control_ready_to_start_without_encoder(void);
bool motor_control_start_if_speed(int32_t target_mrpm);
/* New target while IFSPEED runs (0 stops the field and holds the rotor
 * with the current); false in any other mode. */
bool motor_control_set_if_speed_target(int32_t target_mrpm);

/* zero_raw_angle is captured while the phase-zero alignment vector is held. */
bool motor_control_configure_encoder(uint16_t zero_raw_angle);
bool motor_control_enter_direction_probe(int32_t current_q_ma);
bool motor_control_flip_electrical_zero(void);
bool motor_control_enter_speed_closed_loop(void);
bool motor_control_enter_position_closed_loop(void);
void motor_control_set_speed_target(int32_t speed_mrpm);
bool motor_control_set_position_target(int32_t position_counts);
bool motor_control_position_target_valid(int64_t position_counts);
bool motor_control_set_position_limits(bool enabled, int32_t minimum, int32_t maximum);
bool motor_control_set_position_max_speed(uint16_t rpm);
bool motor_control_zero_position(void);
/* CAN homing: current position becomes 0 while the position loop holds
 * (soft limits off, |speed| < 1 rpm). Persisted at the next stopped checkpoint. */
bool motor_control_rezero_holding_position(void);
/* CAN 0x6081: PVEL 1..RMAX, also while running (H1/RS485 PVEL stays stopped-only). */
bool motor_control_update_position_max_speed(uint16_t rpm);
bool motor_control_position_valid(void);
bool motor_control_power_loss_latched(void);
bool motor_control_set_performance(bool enabled);
uint16_t motor_control_speed_limit_rpm(void);
bool motor_control_calibrated(void);
void motor_control_confirm_calibration(void);
void motor_control_host_heartbeat(void);
bool motor_control_set_host_timeout(uint16_t timeout_ms);
bool motor_control_set_speed_start_modulation(uint16_t modulation_permille);
bool motor_control_set_voltage_limit(uint16_t limit_permille);

/* Swing-arm mode (ARM.md). Requests are checked at once and carried out by
 * the 2 kHz arm controller; enter_arm_mode() starts it on a running bridge.
 * Disabling while the arm runs keeps the bridge braking until the arm is
 * still (STOP, CAN disable and soft faults alike). */
bool motor_control_enter_arm_mode(void);
int motor_control_arm_request(arm_request_t request, int32_t target_mdeg);
int motor_control_arm_swing(int32_t a_mdeg, int32_t b_mdeg);
void motor_control_arm_cancel(void);
bool motor_control_arm_set_load(int32_t grams, int32_t millimeters);
bool motor_control_arm_set_config(const arm_config_t *config);
void motor_control_arm_forget(void);
bool motor_control_arm_active(void);
bool motor_control_arm_braking(void);
bool motor_control_arm_stop_wanted(void);
void motor_control_arm_status(arm_status_t *status);
void motor_control_arm_report(arm_report_t *report);
bool motor_control_arm_log(unsigned index, arm_log_t *entry, unsigned *count);
void motor_control_arm_backlash_report(arm_bl_report_t *report);

bool motor_control_set_enable(bool enable);
bool motor_control_ready_to_start(void);
bool motor_control_fault_is_clear(void);
void motor_control_latch_fault(uint32_t fault_flags);
void motor_control_latch_calibration_fault(uint32_t reason);
/* Clears a latch whose only bit is MOTOR_FAULT_COMMUNICATION (bridge off, no
 * arm brake, PB10 high) without an MCU reset. false: nothing changed. */
bool motor_control_clear_comm_fault(void);
void motor_control_service(void);
void motor_control_1ms_irq(void);
void motor_control_set_encoder_sampling(bool enabled);

bool motor_control_get_feedback(motor_feedback_t *feedback);
bool motor_control_get_latest_adc(motor_adc_sample_t *sample);
bool motor_control_get_adc_window(motor_adc_window_t *window);

void motor_control_adc_irq(void);
void motor_control_exti_irq(void);

#endif
