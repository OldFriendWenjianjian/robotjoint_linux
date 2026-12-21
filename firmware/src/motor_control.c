#include "motor_control.h"
#include "joint_motion.h"
#include "calibration_store.h"
#include "parameter_store.h"
#include "position_store.h" /* position_flash_idle */
#include "joint_position_control.h"
#include "joint_arm.h"
#include "arm_store.h"
#include "if_speed.h"
#include <string.h>

#include "mt6816.h"
#include "stm32g473xx.h"

#define MOTOR_ADC_SAMPLE_TIME          2U
#define MOTOR_ADC_MONITOR_SAMPLE_TIME  6U
#define MOTOR_ADC_VREF_SAMPLE_TIME     6U
#define MOTOR_ADC_EXTSEL_TIM1_TRGO2    (ADC_CFGR_EXTSEL_3 | ADC_CFGR_EXTSEL_1)
#define MOTOR_ADC_EXTEN_RISING         ADC_CFGR_EXTEN_0
#define MOTOR_ADC_DUAL_REG_SIMULT      (ADC_CCR_DUAL_2 | ADC_CCR_DUAL_1)
#define MOTOR_ADC_CLOCK_PCLK_DIV4      (ADC_CCR_CKMODE_1 | ADC_CCR_CKMODE_0)
#define MOTOR_ADC_KERNEL_CLOCK_SYSCLK  RCC_CCIPR_ADC12SEL_1
#define MOTOR_ADC345_KERNEL_CLOCK_SYSCLK RCC_CCIPR_ADC345SEL_1
#define MOTOR_ADC_VREFINT_CHANNEL      18U
#define MOTOR_ADC_BUS_CHANNEL           1U
#define MOTOR_ADC_12V_CHANNEL           3U
#define MOTOR_ADC_MOS_NTC_CHANNEL      14U
#define MOTOR_ADC_MOTOR_NTC_CHANNEL    12U
#define MOTOR_ADC_W_CHANNEL            17U
#define MOTOR_ADC_DMAMUX_REQUEST        5U
#define MOTOR_ADC2_DMAMUX_REQUEST      36U
#define MOTOR_12V_DIVIDER_TOP_OHM     5100UL
#define MOTOR_12V_DIVIDER_BOTTOM_OHM  1000UL
#define MOTOR_NTC_PULLUP_OHM              10000UL
#define MOTOR_BOARD_NTC_OPEN_ADC           4050U
#define MOTOR_MOTOR_NTC_OPEN_ADC           4090U
#define MOTOR_NTC_SHORT_ADC                   4U
#define MOTOR_NTC_HISTORY_SIZE                9U
#define MOTOR_NTC_STATE_QUALIFY_SAMPLES       8U
#define MOTOR_NTC_TEMPERATURE_FILTER_SHIFT    3U
#define MOTOR_NTC_RATE_GATE_MC              400L
#define MOTOR_POWER_BAD_SAMPLE_LIMIT      3U
#define MOTOR_POWER_TEMPERATURE_FLAGS \
    (MOTOR_POWER_STATUS_MOS_NTC | MOTOR_POWER_STATUS_MOS_OVERTEMP | \
     MOTOR_POWER_STATUS_MOTOR_NTC | MOTOR_POWER_STATUS_MOTOR_OVERTEMP)

#define MOTOR_VREFINT_CAL_ADDRESS      0x1FFF75AAUL
#define MOTOR_VREFINT_CAL_VDDA_MV      3000UL
#define MOTOR_ADC_FULL_SCALE           4095UL

typedef enum
{
    MOTOR_NTC_STATE_UNKNOWN = 0,
    MOTOR_NTC_STATE_VALID,
    MOTOR_NTC_STATE_OPEN,
    MOTOR_NTC_STATE_SHORT
} motor_ntc_state_t;

typedef struct
{
    uint16_t history[MOTOR_NTC_HISTORY_SIZE];
    uint8_t history_index;
    uint8_t history_count;
    motor_ntc_state_t qualified_state;
    motor_ntc_state_t candidate_state;
    uint8_t candidate_count;
    int32_t temperature_mc;
    bool temperature_initialized;
} motor_ntc_filter_state_t;

typedef struct
{
    mt6816_sample_t sample;
    uint32_t sample_cycles;
    bool valid;
} motor_encoder_capture_t;

typedef struct
{
    int64_t position_counts;
    int64_t position_error_counts;
    int64_t speed_integrator_accumulator;
} motor_feedback_wide_snapshot_t;

typedef struct
{
    uint16_t u_min;
    uint16_t u_max;
    uint16_t v_min;
    uint16_t v_max;
    uint32_t samples;
    uint32_t current_abs_sum_ma;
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
    int64_t current_d_sum_ma;
    int64_t current_q_sum_ma;
} motor_adc_window_accumulator_t;

/* CH1/2/3 drive LIN; complementary outputs drive HIN. With 1 us dead
 * time the low-side pulse is centered 75 timer ticks after CNT=0.
 * A 12.5-clock aperture starts at tick 25 and holds at tick 75, near
 * that center. The first-rank U/V pair remains the only control input.
 * Schematic: amplifier outputs directly drive the ADC pins; DS12712
 * table 62 permits 680/470 ohm at 12.5 clocks even at 60 MHz (fast/slow
 * inputs). Board verification is still required at our 37.5 MHz clock. */
#define MOTOR_ADC_SAMPLE_APERTURE_TICKS (MOTOR_ADC_SAMPLE_CYCLES_X2 * 2U)
/* DS12712 table 61: synchronous HCLK/4 trigger latency <= 2.125 ADC
 * clocks = 8.5 timer ticks. Round upward; residual uncertainty is <60 ns. */
#define MOTOR_ADC_TRIGGER_LATENCY_TICKS 9U
#define MOTOR_PWM_PERIOD_TIMER_TICKS (2U * MOTOR_PWM_ARR)
#define MOTOR_CURRENT_SAMPLE_PHASE_LIMIT_PERMILLE 900
#define MOTOR_CURRENT_SAMPLE_MIN_CCR_TICKS \
    ((MOTOR_PWM_ARR / 2U) - \
     (((MOTOR_PWM_ARR / 2U) * \
       MOTOR_CURRENT_SAMPLE_PHASE_LIMIT_PERMILLE) / 1000U))
#define MOTOR_CURRENT_SAMPLE_SETTLING_TICKS 60U
#define MOTOR_TIM_TRGO2_OC4REF           (TIM_CR2_MMS2_2 | TIM_CR2_MMS2_1 | \
                                          TIM_CR2_MMS2_0)

#if MOTOR_ADC_HOLD_AFTER_ZERO_TICKS != \
    (MOTOR_ADC_TRIGGER_AFTER_ZERO_TICKS + MOTOR_ADC_TRIGGER_LATENCY_TICKS + \
     MOTOR_ADC_SAMPLE_APERTURE_TICKS)
#error "ADC hold timestamp does not match configured acquisition"
#endif

#if MOTOR_CURRENT_SAMPLE_MIN_CCR_TICKS <= \
    (MOTOR_DEADTIME_TIMER_TICKS + MOTOR_CURRENT_SAMPLE_SETTLING_TICKS - \
     MOTOR_ADC_TRIGGER_AFTER_ZERO_TICKS - MOTOR_ADC_TRIGGER_LATENCY_TICKS)
#error "Insufficient pre-zero low-side current-sampling window"
#endif

#if MOTOR_CURRENT_SAMPLE_MIN_CCR_TICKS <= \
    (MOTOR_ADC_HOLD_AFTER_ZERO_TICKS + MOTOR_CURRENT_SAMPLE_SETTLING_TICKS)
#error "Insufficient post-zero low-side current-sampling window"
#endif

#define MOTOR_TIM_CH1_PWM_MODE       (6UL << 4)
#define MOTOR_TIM_CH2_PWM_MODE       (6UL << 12)
#define MOTOR_TIM_CH3_PWM_MODE       (6UL << 4)
#define MOTOR_TIM_CH4_PWM2_MODE      (7UL << 12)
#define MOTOR_TIM_ALL_OUTPUTS        (TIM_CCER_CC1E | TIM_CCER_CC1NE | \
                                      TIM_CCER_CC2E | TIM_CCER_CC2NE | \
                                      TIM_CCER_CC3E | TIM_CCER_CC3NE)
#define MOTOR_TIM_ADC_TRIGGER_ENABLE TIM_CCER_CC4E
#define MOTOR_FAULT_PIN              (1UL << 10)
#define MOTOR_PB10_STARTUP_GUARD_MS  1000U

#define MOTOR_ADC_OFFSET_SAMPLE_SHIFT         12U
#define MOTOR_ADC_OFFSET_SAMPLES           (1UL << MOTOR_ADC_OFFSET_SAMPLE_SHIFT)
#define MOTOR_ADC_INIT_POLL_LIMIT          200000U
#define MOTOR_ENCODER_START_VALID_SAMPLES  64U
#define MOTOR_ENCODER_FAULT_SAMPLES        5U
#define MOTOR_ENCODER_SAMPLE_RATE_HZ     4000U
#define MOTOR_ENCODER_SAMPLE_DIVIDER \
    (MOTOR_PWM_FREQUENCY_HZ / MOTOR_ENCODER_SAMPLE_RATE_HZ)
#define MOTOR_ENCODER_SPEED_HISTORY_RATE_HZ 1000U
#define MOTOR_TIMER_CYCLES_PER_US \
    (MOTOR_TIMER_CLOCK_HZ / 1000000UL)
#define MOTOR_TIMER_CYCLES_PER_MS \
    (MOTOR_TIMER_CLOCK_HZ / 1000UL)
#define MOTOR_PWM_TICKS_PER_MS \
    (MOTOR_PWM_FREQUENCY_HZ / 1000UL)
#define MOTOR_ENCODER_SPEED_HISTORY_CYCLES \
    (MOTOR_TIMER_CLOCK_HZ / MOTOR_ENCODER_SPEED_HISTORY_RATE_HZ)
#define MOTOR_CURRENT_TRIP_SAMPLES        10U
#define MOTOR_PWM_ON_OFFSET_SETTLE_SAMPLES 40U
#define MOTOR_PWM_ON_OFFSET_SAMPLES        64U
#define MOTOR_CURRENT_FILTER_PRIME_SAMPLES  5U
#define MOTOR_CURRENT_CONTROL_FILTER_DELAY_CYCLES \
    MOTOR_PWM_PERIOD_TIMER_TICKS
#define MOTOR_PWM_ON_OFFSET_MAX_SPAN_MV     50U
#define MOTOR_PWM_ON_OFFSET_MAX_RMS_COUNTS   5U
#define MOTOR_PWM_ON_OFFSET_MAX_SHIFT_MV     5U
#define MOTOR_PWM_ON_OFFSET_MAX_DIFFERENCE_MV 50U
#define MOTOR_CURRENT_TRIP_BLANKING_SAMPLES \
    (MOTOR_PWM_ON_OFFSET_SETTLE_SAMPLES + \
     MOTOR_PWM_ON_OFFSET_SAMPLES + MOTOR_CURRENT_FILTER_PRIME_SAMPLES)
/* V02 sense range is about +/-66 A (1.65 V / 25 mV/A) and the hardware
 * comparator (2.905 V) trips near 50 A. Every mode caps the current at the
 * motor's ceiling, 21 A (UE6815) or 40 A (UE9017): the software trip sits
 * 5 A above that, below both, and catches gross faults early. */
#define MOTOR_SOFT_CURRENT_LIMIT_MA        (MOTOR_UE6815_CURRENT_MAX_MA + 5000)
#define MOTOR_UE9017_SOFT_CURRENT_LIMIT_MA (MOTOR_UE9017_CURRENT_MAX_MA + 5000)
/* Modes that never use the ceiling (voltage open loop, direction probe)
 * keep the earlier, lower trip. */
#define MOTOR_AUX_SOFT_CURRENT_LIMIT_MA        20000
#define MOTOR_UE9017_AUX_SOFT_CURRENT_LIMIT_MA 30000
#define MOTOR_STARTUP_SOFT_CURRENT_LIMIT_MA 12000
#define MOTOR_OPEN_LOOP_CURRENT_RAMP_DIVIDER 2U
#define MOTOR_ADC_OFFSET_MIN_MV            1500U
#define MOTOR_ADC_OFFSET_MAX_MV            1800U
#define MOTOR_ADC_OFFSET_MAX_DIFFERENCE_MV 50U
#define MOTOR_ADC_ZERO_MAX_SPAN_MV         50U
#define MOTOR_ADC_ZERO_MAX_RMS_COUNTS       3U
#define MOTOR_ADC_OFFSET_RECALIBRATE_MV       5U
#define MOTOR_ADC_OFFSET_DRIFT_BLOCK_SAMPLES   4U
#define MOTOR_ADC_OFFSET_DRIFT_SAMPLES       16U
#define MOTOR_VDDA_MIN_MV                  2700U
#define MOTOR_VDDA_MAX_MV                  3600U
#define MOTOR_VREF_STARTUP_DELAY_MS            2U
#define MOTOR_VREF_SAMPLE_PERIOD_MS        10U
#define MOTOR_VREF_TIMEOUT_MS              100U
#define MOTOR_VREF_STABLE_SAMPLES           32U
#define MOTOR_VREF_STABLE_MAX_SPAN_MV       20U
#define MOTOR_VREF_INVALID_TRIP_SAMPLES     10U
#define MOTOR_SPEED_CONTROL_DIVIDER        200U
#define MOTOR_POSITION_CONTROL_DIVIDER      10U
#define MOTOR_POSITION_CONTROL_RATE_HZ \
    (MOTOR_PWM_FREQUENCY_HZ / MOTOR_POSITION_CONTROL_DIVIDER)
#define MOTOR_SPEED_CONTROL_PERIOD_MS      10
#define MOTOR_SPEED_ESTIMATE_WINDOW_MS      20U
#define MOTOR_SPEED_HISTORY_SIZE            128U
#define MOTOR_SPEED_HISTORY_MASK \
    (MOTOR_SPEED_HISTORY_SIZE - 1U)
#define MOTOR_ENCODER_MIN_STEP_COUNTS      128U
#define MOTOR_ENCODER_MAX_TRACKING_SPEED_RPM 4500U
#define MOTOR_ENCODER_STEP_MARGIN_COUNTS     32U
#define MOTOR_ENCODER_PREDICTION_MAX_CYCLES \
    (MOTOR_TIMER_CLOCK_HZ / 167U)
#define MOTOR_ENCODER_VELOCITY_Q_SHIFT       24U
#define MOTOR_ENCODER_VELOCITY_FILTER_SHIFT   2U
#define MOTOR_ENCODER_VELOCITY_REANCHOR_CYCLES \
    (2U * MOTOR_TIMER_CLOCK_HZ / MOTOR_ENCODER_SAMPLE_RATE_HZ)
#define MOTOR_ENCODER_PREDICTION_BASE_MARGIN_COUNTS 16U
#define MOTOR_ENCODER_MAX_ACCEL_RPM_PER_SECOND 100000UL
#define MOTOR_ENCODER_COUNTS_PER_REV      16384LL
#define MOTOR_HALF_ELECTRICAL_COUNTS(pole_pairs) \
    ((uint16_t)((MOTOR_ENCODER_COUNTS_PER_REV + (pole_pairs)) / \
                (2U * (pole_pairs))))
#define MOTOR_SPEED_MRPM_CYCLE_NUMERATOR \
    (60LL * 1000LL * MOTOR_TIMER_CLOCK_HZ)
#define MOTOR_SPEED_ESTIMATE_WINDOW_CYCLES \
    (MOTOR_TIMER_CYCLES_PER_MS * MOTOR_SPEED_ESTIMATE_WINDOW_MS)
#define MOTOR_SPEED_TARGET_SLEW_MRPM       20000
#define MOTOR_SPEED_TARGET_LIMIT_MRPM \
    (MOTOR_SPEED_TARGET_LIMIT_RPM * 1000L)
#define MOTOR_OPEN_LOOP_CURRENT_LIMIT_MA    12000
#define MOTOR_SPEED_KP_CURRENT_DIVISOR               400
#define MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR         20000
#define MOTOR_SPEED_ERROR_LIMIT_MRPM               500000
#define MOTOR_SPEED_FEEDBACK_TIMEOUT_MS               20U
#define MOTOR_SPEED_FEEDBACK_TIMEOUT_TICKS \
    ((MOTOR_PWM_FREQUENCY_HZ * MOTOR_SPEED_FEEDBACK_TIMEOUT_MS) / 1000U)
#define MOTOR_POSITION_DEADBAND_COUNTS                  2
#define MOTOR_POSITION_MAX_SPEED_MRPM \
    (MOTOR_POSITION_MAX_SPEED_RPM * 1000L)
#define MOTOR_DIRECTION_PROBE_CURRENT_LIMIT_MA        600

#if MOTOR_ENCODER_MAX_TRACKING_SPEED_RPM <= MOTOR_SPEED_TARGET_LIMIT_RPM
#error "Encoder tracking limit must exceed the commanded speed limit"
#endif

#if MOTOR_UE6815_CURRENT_MAX_MA >= MOTOR_SOFT_CURRENT_LIMIT_MA || \
    MOTOR_UE9017_CURRENT_MAX_MA >= MOTOR_UE9017_SOFT_CURRENT_LIMIT_MA
#error "Motor current ceilings must remain below software overcurrent"
#endif
#if MOTOR_UE9017_SOFT_CURRENT_LIMIT_MA >= 50000
#error "Software overcurrent must trip before the ~50 A hardware comparator"
#endif

#if (MOTOR_PWM_FREQUENCY_HZ % MOTOR_ENCODER_SAMPLE_RATE_HZ) != 0U
#error "Encoder sample rate must divide the PWM rate"
#endif

#if (MOTOR_TIMER_CLOCK_HZ % MOTOR_ENCODER_SPEED_HISTORY_RATE_HZ) != 0U
#error "Encoder speed-history rate must divide the timer clock"
#endif

#if (MOTOR_TIMER_CLOCK_HZ % 1000000UL) != 0U
#error "Timer clock must contain an integer number of cycles per microsecond"
#endif

#if (MOTOR_TIMER_CLOCK_HZ % 1000UL) != 0U
#error "Timer clock must contain an integer number of cycles per millisecond"
#endif

#if (MOTOR_PWM_FREQUENCY_HZ % 1000UL) != 0U
#error "PWM frequency must contain an integer number of ticks per millisecond"
#endif

#if (MOTOR_ENCODER_SAMPLE_DIVIDER == 0U) || \
    (MOTOR_ENCODER_SAMPLE_DIVIDER > 255U)
#error "Encoder sample divider must fit in uint8_t"
#endif

#if (MOTOR_ENCODER_PREDICTION_MAX_CYCLES * \
     MOTOR_ENCODER_MAX_TRACKING_SPEED_RPM) >= \
    (30UL * MOTOR_TIMER_CLOCK_HZ)
#error "Encoder sample gap can make the wrapped delta ambiguous"
#endif

#if ((64LL * MOTOR_SPEED_MRPM_CYCLE_NUMERATOR) / \
     (MOTOR_ENCODER_COUNTS_PER_REV * \
      MOTOR_SPEED_ESTIMATE_WINDOW_CYCLES)) != 11718LL
#error "20 ms speed conversion test must produce 11718 mRPM for 64 counts"
#endif

#if ((MOTOR_SPEED_HISTORY_SIZE & MOTOR_SPEED_HISTORY_MASK) != 0U)
#error "MOTOR_SPEED_HISTORY_SIZE must be a power of two"
#endif

/* Phase values are half of the specified line-to-line R/L. Preserve the
 * UE9017 300 Hz tuning, scaling Kp by L and Ki by R for the UE6815. All
 * nominal gains are referenced to 15 V and normalized to the live bus. */
#define MOTOR_CURRENT_GAIN_NOMINAL_BUS_MV             15000U
#define MOTOR_CURRENT_GAIN_BUS_HISTORY_SIZE               3U
#define MOTOR_CURRENT_GAIN_BUS_FALL_SLEW_MV              500U
#define MOTOR_UE9017_CURRENT_KP_Q20                19400
#define MOTOR_UE9017_CURRENT_KI_Q20                 2432
#define MOTOR_UE6815_CURRENT_KP_Q20 \
    ((MOTOR_UE9017_CURRENT_KP_Q20 * 500L + 74L) / 148L)
#define MOTOR_UE6815_CURRENT_KI_Q20 \
    ((MOTOR_UE9017_CURRENT_KI_Q20 * 1100L + 184L) / 369L)
#define MOTOR_CURRENT_PI_LIMIT_DEFAULT_PERMILLE \
    MOTOR_VOLTAGE_LIMIT_DEFAULT_PERMILLE
#define MOTOR_CURRENT_PI_LIMIT_MIN_PERMILLE \
    MOTOR_VOLTAGE_LIMIT_MIN_PERMILLE
#define MOTOR_CURRENT_PI_LIMIT_MAX_PERMILLE \
    MOTOR_VOLTAGE_LIMIT_MAX_PERMILLE
#define MOTOR_INV_SQRT3_Q15                   18919
#define MOTOR_SQRT3_Q15                       56756

typedef struct
{
    motor_type_t type;
    uint8_t gear_ratio;
    uint8_t pole_pairs;
    uint16_t half_electrical_counts;
    int32_t nominal_current_kp_q20;
    int32_t nominal_current_ki_q20;
    uint16_t max_speed_rpm;
    uint16_t max_voltage_permille;
} motor_profile_t;

/* UE9017: 21 pole pairs, line R=0.369 ohm, L=0.148 mH, Ke=15.8 V/krpm.
 * UE6815: 13 pole pairs, line R=1.1 ohm, L=0.5 mH, Ke=13.4 V/krpm.
 * Encoder and controller units are motor-side; joint interfaces use the
 * reported gear ratio to convert output-shaft position and speed.
 * Precompute half-turn shifts so no profile division enters the 20 kHz ISR. */
static const motor_profile_t g_motor_profiles[] = {
    {MOTOR_TYPE_100_6, 6U, 21U, MOTOR_HALF_ELECTRICAL_COUNTS(21U),
     MOTOR_UE9017_CURRENT_KP_Q20, MOTOR_UE9017_CURRENT_KI_Q20,
     3020U, MOTOR_CURRENT_PI_LIMIT_MAX_PERMILLE},
    {MOTOR_TYPE_100_36, 36U, 21U, MOTOR_HALF_ELECTRICAL_COUNTS(21U),
     MOTOR_UE9017_CURRENT_KP_Q20, MOTOR_UE9017_CURRENT_KI_Q20,
     3020U, MOTOR_CURRENT_PI_LIMIT_MAX_PERMILLE},
    {MOTOR_TYPE_68_6, 6U, 13U, MOTOR_HALF_ELECTRICAL_COUNTS(13U),
     MOTOR_UE6815_CURRENT_KP_Q20, MOTOR_UE6815_CURRENT_KI_Q20,
     3570U, MOTOR_VOLTAGE_LINEAR_LIMIT_PERMILLE},
    {MOTOR_TYPE_68_36, 36U, 13U, MOTOR_HALF_ELECTRICAL_COUNTS(13U),
     MOTOR_UE6815_CURRENT_KP_Q20, MOTOR_UE6815_CURRENT_KI_Q20,
     3570U, MOTOR_VOLTAGE_LINEAR_LIMIT_PERMILLE}
};
static const motor_profile_t * volatile g_motor_profile = &g_motor_profiles[2];
static volatile motor_loop_config_t g_loop_config = MOTOR_LOOP_CONFIG_DEFAULT;
static volatile motor_position_hold_config_t g_position_hold_config = MOTOR_POSITION_HOLD_DEFAULT;
extern volatile uint32_t g_milliseconds;
static bool configuration_stopped(void);

static volatile motor_current_config_t g_current_config = MOTOR_CURRENT_CONFIG_DEFAULT;
static volatile motor_current_budget_t g_current_budget;
static uint16_t g_current_rise_remainder, g_current_fall_remainder;
static calibration_record_t g_saved_calibration;
static uint32_t g_saved_calibration_state;
static void refresh_saved_calibration(void);
static parameter_record_t g_saved_parameters;
static uint32_t g_saved_parameter_state;
static bool g_profile_boot_enabled, g_profile_restore_pending;
static void initialize_saved_parameters(void);
static void restore_selected_parameters(void);
static uint32_t g_sampling_voltage_scale_q15 = 32768U;
static uint16_t g_measurement_angle_u16;
static uint32_t g_current_hold_cycle;
static uint32_t g_voltage_center_cycle;
static uint16_t g_sample_ccr[4];
static uint16_t g_sample_write_tick;
static uint16_t g_pwm_write_tick = 0xFFFFU;
static volatile bool g_motor_confirmed;
static volatile bool g_encoder_zero_configured;
static volatile bool g_calibration_verified;
static volatile bool g_performance_mode;
static volatile bool g_position_limits_enabled;
static volatile int32_t g_position_min_counts = -MOTOR_POSITION_TARGET_LIMIT_COUNTS;
static volatile int32_t g_position_max_counts = MOTOR_POSITION_TARGET_LIMIT_COUNTS;
static volatile uint16_t g_position_max_speed_rpm = MOTOR_POSITION_MAX_SPEED_RPM;
static volatile uint16_t g_host_age_ms;
static volatile uint16_t g_host_timeout_ms = MOTOR_HOST_TIMEOUT_MS;
static volatile uint16_t g_position_reached_ms;
static volatile bool g_position_holding;
static int16_t g_position_reached_minimum, g_position_reached_maximum;
static uint16_t g_stall_ms, g_overspeed_ms, g_thermal_ms;
static int32_t g_current_q_reference_filtered_q12; /* mA * 4096: +-524 A fits int32 */
static bool g_sampling_voltage_saturated;

static volatile uint32_t g_phase_accumulator;
static volatile uint32_t g_phase_increment;
static volatile uint16_t g_open_loop_modulation;
static volatile int32_t g_open_loop_current_d_ma;
static int32_t g_open_loop_current_d_ramped_ma;
static uint8_t g_open_loop_current_ramp_divider;
/* IFSPEED (if_speed.h): target and ramped field speed, motor shaft. */
static volatile int32_t g_if_target_mrpm;
static volatile int32_t g_if_speed_mrpm;
static uint16_t g_if_align_ms;
static uint16_t g_if_slip_count;
static bool g_if_enable_request; /* the enable in progress needs no encoder */
static volatile motor_mode_t g_control_mode;
static volatile bool g_enable_request;
static volatile uint32_t g_fault_flags;
static volatile joint_fault_snapshot_t g_fault_snapshot;
static volatile bool g_pb10_protection_armed;
static volatile uint16_t g_pb10_startup_guard_ms;

static volatile bool g_adc_sample_ready;
static volatile motor_adc_sample_t g_latest_sample;
static volatile uint16_t g_current_adc1_dma[2];
static volatile uint16_t g_current_adc2_dma[2];
static uint16_t g_adc_v_late_raw;
static uint16_t g_adc_w_measured_raw;
static uint32_t g_adc_pair_fault_sequence;
static uint32_t g_adc_pair_fault_dma_flags;
static uint32_t g_adc_pair_fault_adc1;
static uint32_t g_adc_pair_fault_adc2;
static uint16_t g_adc_pair_fault_remaining;
static uint16_t g_adc_pair_fault_timer;
static uint8_t g_adc_pair_fault_reason;
static uint32_t g_adc_pair_fault_monitor;
static uint32_t g_adc_pair_fault_timer_cr1;
static volatile motor_adc_window_accumulator_t g_adc_windows[2];
static volatile uint8_t g_adc_window_active_index;
static volatile bool g_current_offsets_ready;
static volatile uint16_t g_adc_u_offset;
static volatile uint16_t g_adc_v_offset;
static volatile uint16_t g_adc_u_run_offset;
static volatile uint16_t g_adc_v_run_offset;
static uint32_t g_pwm_on_u_offset_sum;
static uint32_t g_pwm_on_v_offset_sum;
static uint64_t g_pwm_on_u_offset_sum_squares;
static uint64_t g_pwm_on_v_offset_sum_squares;
static uint16_t g_pwm_on_u_offset_min;
static uint16_t g_pwm_on_u_offset_max;
static uint16_t g_pwm_on_v_offset_min;
static uint16_t g_pwm_on_v_offset_max;
static volatile uint8_t g_pwm_on_offset_samples;
static volatile uint16_t g_pwm_on_u_span_mv;
static volatile uint16_t g_pwm_on_v_span_mv;
static volatile uint16_t g_pwm_on_u_rms_counts;
static volatile uint16_t g_pwm_on_v_rms_counts;
static volatile uint16_t g_pwm_on_u_shift_mv;
static volatile uint16_t g_pwm_on_v_shift_mv;
static uint64_t g_adc_u_offset_sum;
static uint64_t g_adc_v_offset_sum;
static uint64_t g_adc_u_offset_sum_squares;
static uint64_t g_adc_v_offset_sum_squares;
static volatile uint32_t g_adc_offset_samples;
static uint16_t g_adc_u_offset_min;
static uint16_t g_adc_u_offset_max;
static uint16_t g_adc_v_offset_min;
static uint16_t g_adc_v_offset_max;
static int16_t g_adc_u_offset_history[5];
static int16_t g_adc_v_offset_history[5];
static uint8_t g_adc_offset_history_index;
static uint8_t g_adc_offset_history_count;
static int16_t g_pwm_zero_u_history[5];
static int16_t g_pwm_zero_v_history[5];
static uint8_t g_pwm_zero_history_index;
static uint8_t g_pwm_zero_history_count;
static volatile uint16_t g_zero_u_span_mv;
static volatile uint16_t g_zero_v_span_mv;
static volatile uint16_t g_zero_u_rms_counts;
static volatile uint16_t g_zero_v_rms_counts;
static volatile uint32_t g_zero_test_failures;
static volatile uint8_t g_adc_offset_drift_samples;
static volatile uint32_t g_adc_error_flags;
static volatile uint32_t g_offset_recalibration_count;
static volatile uint32_t g_adc_isr_cycles_last;
static volatile uint32_t g_adc_isr_cycles_max;
static uint32_t g_previous_regular_isr_cycles;
static bool g_encoder_deferred_for_outer;
static uint32_t g_foc_self_test_cycles;
static volatile bool g_vref_adc_ready;
static volatile bool g_vref_conversion_active;
static volatile bool g_vdda_valid;
static volatile bool g_vref_stable;
static volatile uint8_t g_vref_stable_samples;
static uint8_t g_vref_invalid_samples;
static uint16_t g_vref_stable_min_mv;
static uint16_t g_vref_stable_max_mv;
static volatile uint16_t g_vref_stable_span_mv;
static volatile uint8_t g_vref_sample_countdown_ms;
static volatile uint16_t g_vref_age_ms;
static volatile uint16_t g_vrefint_adc;
static uint16_t g_vrefint_cal;
static volatile uint16_t g_vdda_mv;
static volatile uint16_t g_supply_12v_adc;
static volatile uint16_t g_supply_12v_mv;
static volatile uint16_t g_bus_adc;
static volatile uint16_t g_bus_mv;
static uint16_t g_current_gain_bus_history_mv[
    MOTOR_CURRENT_GAIN_BUS_HISTORY_SIZE];
static uint8_t g_current_gain_bus_history_index;
static uint8_t g_current_gain_bus_history_count;
static volatile uint16_t g_current_gain_bus_mv =
    MOTOR_CURRENT_GAIN_NOMINAL_BUS_MV;
static volatile uint16_t g_mos_ntc_adc;
static volatile uint16_t g_motor_ntc_adc;
static volatile uint16_t g_motor_ntc_filtered_adc;
static volatile uint16_t g_motor_ntc_sample_span_adc;
static volatile int32_t g_mos_temperature_mc;
static volatile int32_t g_motor_temperature_mc;
static volatile bool g_mos_ntc_valid;
static volatile bool g_motor_ntc_valid;
static volatile bool g_motor_ntc_present;
static volatile bool g_motor_ntc_sample_live;
static motor_ntc_filter_state_t g_motor_ntc_filter;
static volatile bool g_power_monitor_valid;
static volatile uint16_t g_power_monitor_age_ms;
static volatile uint8_t g_power_monitor_good_samples;
static volatile uint8_t g_power_monitor_bad_samples;
static volatile uint32_t g_power_fault_flags;
/* Diagnostic only: label the source of the shared TIMEOUT flag. These
 * counters never participate in protection, readiness or ADC scheduling. */
static volatile uint32_t g_mon_late,g_mon_no_done,g_mon_queue,g_mon_stale;
static volatile bool g_mon_done_in_time,g_mon_stale_episode;
static volatile uint8_t g_power_monitor_countdown_ms;
static volatile bool g_power_monitor_due;
static volatile bool g_power_monitor_conversion_active;
static volatile uint32_t g_power_monitor_sequence;
static volatile uint8_t g_power_monitor_conversion_age_ms;
static volatile bool g_power_monitor_adc1_done;
static volatile bool g_power_monitor_adc2_done;
static volatile bool g_power_monitor_motor_ntc_active;
static volatile uint32_t g_current_ma_per_code_q16;
static volatile int32_t g_current_u_ma;
static volatile int32_t g_current_v_ma;
static volatile int32_t g_current_w_ma;
static int32_t g_current_control_u_ma;
static int32_t g_current_control_v_ma;
static int16_t g_current_u_delta_history[5];
static int16_t g_current_v_delta_history[5];
static uint8_t g_current_history_index;
static uint8_t g_current_history_count;
static volatile uint8_t g_current_trip_samples;
static uint8_t g_current_trip_blanking_samples;
static volatile int32_t g_overcurrent_trip_u_ma;
static volatile int32_t g_overcurrent_trip_v_ma;
static volatile int32_t g_overcurrent_trip_w_ma;
static volatile uint16_t g_overcurrent_trip_adc_u;
static volatile uint16_t g_overcurrent_trip_adc_v;
static volatile uint8_t g_overcurrent_trip_phase_mask;
static volatile uint8_t g_overcurrent_trip_qualifier_samples;
static volatile uint32_t g_overcurrent_trip_sequence;
static volatile int32_t g_overcurrent_trip_speed_mrpm;
static volatile int32_t g_overcurrent_trip_current_q_reference_ma;
static volatile uint16_t g_overcurrent_trip_voltage_magnitude_permille;
static volatile uint16_t g_overcurrent_trip_bus_mv;
static volatile uint16_t g_overcurrent_trip_gain_bus_mv;
static volatile uint16_t g_overcurrent_trip_electrical_angle_u16;
static volatile uint16_t g_overcurrent_trip_pwm_ccr1;
static volatile uint16_t g_overcurrent_trip_pwm_ccr2;
static volatile uint16_t g_overcurrent_trip_pwm_ccr3;
static volatile uint16_t g_overcurrent_trip_encoder_gap_us;
static volatile uint16_t g_overcurrent_trip_encoder_age_us;
static volatile uint32_t g_overcurrent_trip_encoder_reject_count;

static volatile uint16_t g_encoder_raw_angle;
static volatile bool g_encoder_valid;
static volatile bool g_encoder_no_magnet;
static volatile uint32_t g_encoder_error_count;
static volatile uint32_t g_encoder_prediction_reject_count;
static volatile int32_t g_encoder_last_rejected_delta_counts;
static volatile int32_t g_encoder_last_rejected_residual_counts;
static uint16_t g_encoder_valid_samples;
static uint8_t g_encoder_invalid_samples;
static uint8_t g_encoder_velocity_valid_samples;
static volatile uint8_t g_encoder_sample_divider;
static volatile uint16_t g_encoder_sample_pending;
static volatile bool g_encoder_capture_pending;
static motor_encoder_capture_t g_encoder_capture;
static volatile uint32_t g_encoder_sample_backlog_count;
static volatile bool g_encoder_sampling_enabled;
static volatile bool g_encoder_tracking_valid;
static uint16_t g_encoder_previous_angle;
static volatile int32_t g_encoder_velocity_counts_per_cycle_q24;
static volatile uint32_t g_encoder_control_ticks;
static volatile uint32_t g_encoder_last_sample_tick;
static volatile uint32_t g_encoder_last_sample_cycle;
static uint32_t g_encoder_first_frame_cycle;
static uint32_t g_encoder_low_frame_cycle;
static volatile uint32_t g_encoder_sample_interval_cycles;
static volatile uint32_t g_encoder_sample_max_interval_cycles;
static uint16_t g_speed_divider;
static int32_t g_speed_measurement_history[3];
static uint8_t g_speed_measurement_history_count;
static uint8_t g_speed_measurement_history_index;
static int64_t g_speed_position_history[MOTOR_SPEED_HISTORY_SIZE];
static uint32_t g_speed_cycle_history[MOTOR_SPEED_HISTORY_SIZE];
static uint8_t g_speed_history_start;
static uint8_t g_speed_history_count;
static volatile bool g_speed_feedback_valid;
static volatile uint32_t g_speed_feedback_last_tick;

static volatile uint16_t g_encoder_zero_angle;
static volatile int64_t g_position_counts;
/* No power-loss memory (2026-12-14): every power-up starts the coordinates
 * at 0. PVD only stops the bridge when VDD dips. */
static volatile bool g_position_valid, g_position_power_lost;
static void initialize_power_loss_detector(void);
static void service_position(void);
static volatile int32_t g_target_position_counts;
static volatile int64_t g_position_error_counts;
static volatile int32_t g_position_speed_reference_mrpm;
static volatile int32_t g_speed_mrpm;
static volatile int32_t g_target_speed_mrpm;
static volatile int32_t g_ramped_target_speed_mrpm;
static uint32_t g_position_ramp_step; /* joint_soft_ramp: the soft start of a position move */
static int64_t g_speed_integrator_accumulator;
static int8_t g_speed_integrator_direction;
static volatile uint16_t g_speed_current_limit_ma;
/* Swing-arm mode (ARM.md). g_arm is shared with the ISR: the foreground
 * touches it only inside critical sections. The brake keeps the bridge on
 * after STOP or a soft fault: FOC damping, or all low sides on (static). */
static arm_t g_arm;
static volatile bool g_arm_brake, g_arm_brake_static;
/* The bridge may carry current: a normal run, or the swing-arm brake after
 * STOP or a fault (g_enable_request is already false then). */
static inline bool bridge_active(void) { return g_enable_request || g_arm_brake; }
static uint32_t g_arm_save_retry_ms;
static void arm_brake_begin(bool static_short);
static void initialize_arm_store(void);
static void arm_motor_profile(arm_motor_t *m);
static void refresh_arm_current(void);
static void service_arm_store(void);
static volatile int32_t g_speed_phase_advance_mdeg;
static volatile uint16_t g_speed_field_command_permille;
static volatile uint16_t g_speed_field_modulation_permille;
static volatile bool g_speed_current_limited;
static bool g_speed_outer_saturated;
static volatile int32_t g_current_d_ma;
static volatile int32_t g_current_q_ma;
static volatile int32_t g_current_d_reference_ma;
static volatile int32_t g_current_q_reference_ma;
static volatile int32_t g_direction_probe_current_ma;
static volatile uint16_t g_speed_start_modulation_permille =
    MOTOR_SPEED_START_MOD_DEFAULT_PERMILLE;
static volatile bool g_speed_kick_active;
static volatile uint16_t g_speed_kick_elapsed_updates;
static volatile uint16_t g_speed_kick_exit_qualify_updates;
static volatile uint16_t g_speed_rekick_qualify_updates;
static int32_t g_current_d_integrator_q20_permille;
static int32_t g_current_q_integrator_q20_permille;
static volatile int16_t g_voltage_d_permille;
static volatile int16_t g_voltage_q_permille;
static volatile uint16_t g_voltage_magnitude_permille;
static volatile uint16_t g_current_pi_limit_permille;
static int16_t g_applied_voltage_d_permille;
static int16_t g_applied_voltage_q_permille;
static volatile bool g_current_pi_saturated;
static volatile int16_t g_q_modulation_permille;
static volatile int32_t g_current_kp_q20_permille_per_ma =
    MOTOR_UE6815_CURRENT_KP_Q20;
static volatile int32_t g_current_ki_q20_permille_per_ma_sample =
    MOTOR_UE6815_CURRENT_KI_Q20;

static const int16_t sine_q15[64] = {
    0, 3212, 6393, 9512, 12539, 15446, 18204, 20787,
    23170, 25329, 27245, 28898, 30273, 31356, 32137, 32609,
    32767, 32609, 32137, 31356, 30273, 28898, 27245, 25329,
    23170, 20787, 18204, 15446, 12539, 9512, 6393, 3212,
    0, -3212, -6393, -9512, -12539, -15446, -18204, -20787,
    -23170, -25329, -27245, -28898, -30273, -31356, -32137, -32609,
    -32767, -32609, -32137, -31356, -30273, -28898, -27245, -25329,
    -23170, -20787, -18204, -15446, -12539, -9512, -6393, -3212
};

static uint32_t critical_enter(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void critical_exit(uint32_t primask)
{
    if (primask == 0U) {
        __enable_irq();
    }
}

static void reset_adc_window_accumulator(
    volatile motor_adc_window_accumulator_t *window,
    uint8_t current_qualifier)
{
    window->u_min = 0xFFFFU;
    window->u_max = 0U;
    window->v_min = 0xFFFFU;
    window->v_max = 0U;
    window->samples = 0U;
    window->current_abs_sum_ma = 0U;
    window->current_peak_ma = 0U;
    window->current_control_peak_ma = 0U;
    window->current_raw_peak_ma = 0U;
    window->overcurrent_qualifier_peak = current_qualifier;
    window->speed_min_mrpm = 0;
    window->speed_max_mrpm = 0;
    window->current_d_min_ma = 0;
    window->current_d_max_ma = 0;
    window->current_q_min_ma = 0;
    window->current_q_max_ma = 0;
    window->current_q_reference_min_ma = 0;
    window->current_q_reference_max_ma = 0;
    window->current_d_sum_ma = 0;
    window->current_q_sum_ma = 0;
}

static int32_t clamp_i32(int32_t value, int32_t minimum, int32_t maximum)
{
    if (value < minimum) { return minimum; }
    if (value > maximum) { return maximum; }
    return value;
}

static int32_t slew_i32(int32_t current, int32_t target, int32_t step)
{
    if (step <= 0) {
        return target;
    }
    if (target > current) {
        int32_t delta = target - current;
        return (delta > step) ? current + step : target;
    }
    if (target < current) {
        int32_t delta = current - target;
        return (delta > step) ? current - step : target;
    }
    return current;
}

static bool fast_outer_mode(void)
{
    return g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP ||
        g_control_mode == MOTOR_MODE_ARM || g_arm_brake;
}

static int32_t slew_speed_current_reference(int32_t current, int32_t target)
{
    bool closed = g_control_mode == MOTOR_MODE_SPEED_CLOSED_LOOP ||
                  g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP;
    unsigned frequency = fast_outer_mode() ?
        MOTOR_POSITION_CONTROL_RATE_HZ : 100U;
    unsigned rise_sum = g_current_config.rise_ma_s + g_current_rise_remainder;
    unsigned fall_sum = g_current_config.fall_ma_s + g_current_fall_remainder;
    int32_t rise = closed ? (int32_t)(rise_sum / frequency) : 50;
    int32_t fall = closed ? (int32_t)(fall_sum / frequency) : 50;
    g_current_rise_remainder = closed ? rise_sum % frequency : 0U;
    g_current_fall_remainder = closed ? fall_sum % frequency : 0U;
    bool reversing = ((current > 0) && (target < 0)) || ((current < 0) && (target > 0));
    if (reversing) { return fall ? slew_i32(current, 0, fall) : current; }
    bool unloading = current_magnitude(target) < current_magnitude(current);
    int32_t step = unloading ? fall : rise;
    return step ? slew_i32(current, target, step) : current;
}

static int32_t limit_speed_current_to_drive_direction(int32_t current_ma,
                                                       int8_t direction)
{
    if ((direction > 0) && (current_ma < 0)) {
        return 0;
    }
    if ((direction < 0) && (current_ma > 0)) {
        return 0;
    }
    if (direction == 0) {
        return 0;
    }
    return current_ma;
}

static int32_t absolute_i32(int32_t value)
{
    if (value == (int32_t)0x80000000L) {
        return 0x7FFFFFFF;
    }
    return (value < 0) ? -value : value;
}

static int64_t absolute_i64(int64_t value)
{
    if (value == (-0x7FFFFFFFFFFFFFFFLL - 1LL)) {
        return 0x7FFFFFFFFFFFFFFFLL;
    }
    return (value < 0) ? -value : value;
}

static int32_t divide_round_i32(int32_t value, int32_t divisor)
{
    if (value >= 0) {
        return (value + (divisor / 2)) / divisor;
    }
    return -(((-value) + (divisor / 2)) / divisor);
}

static int32_t divide_round_i64(int64_t value, int32_t divisor)
{
    int64_t half = divisor / 2;
    int64_t result;
    if (value >= 0) {
        result = (value + half) / divisor;
    } else {
        result = -(((-value) + half) / divisor);
    }
    if (result > 0x7FFFFFFFLL) {
        return 0x7FFFFFFF;
    }
    if (result < -0x80000000LL) {
        return (int32_t)0x80000000L;
    }
    return (int32_t)result;
}

static int32_t speed_current_reference_limit_ma(int32_t target_mrpm)
{
    (void)target_mrpm; /* Available torque is independent of speed, including hold. */
    int32_t budget = motor_current_budget_limit(&g_current_config, &g_current_budget);
    return budget;
}

static int32_t speed_integrator_current_ma(void)
{
    return divide_round_i64(g_speed_integrator_accumulator,
                            MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR);
}

static int32_t speed_proportional_ma(int32_t error_mrpm)
{
    return divide_round_i64((int64_t)error_mrpm * g_loop_config.speed_kp, 1000000);
}

static int64_t speed_integral_step(int32_t error_mrpm)
{
    if (g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP) {
        return divide_round_i64((int64_t)error_mrpm * g_loop_config.speed_ki,
            MOTOR_POSITION_CONTROL_RATE_HZ * 5U);
    }
    return divide_round_i64((int64_t)error_mrpm * g_loop_config.speed_ki, 5000U);
}

static int64_t clamp_speed_integrator_accumulator(int64_t accumulator,
                                                  int8_t direction,
                                                  int32_t current_limit_ma)
{
    int64_t limit = (int64_t)current_limit_ma *
                    MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR;
    if (direction > 0) {
        if (accumulator < 0) {
            return 0;
        }
        return (accumulator > limit) ? limit : accumulator;
    }
    if (direction < 0) {
        if (accumulator > 0) {
            return 0;
        }
        return (accumulator < -limit) ? -limit : accumulator;
    }
    return 0;
}

static void reset_speed_integrator(int8_t direction)
{
    g_speed_integrator_accumulator = 0;
    g_speed_integrator_direction = direction;
}

static int32_t multiply_q15(int32_t value, int32_t coefficient_q15)
{
    int64_t product = (int64_t)value * coefficient_q15;
    return divide_round_i64(product, 32768);
}

static int32_t q20_i64_to_i32(int64_t value_q20)
{
    int64_t rounded;
    if (value_q20 >= 0) {
        rounded = (value_q20 + (1LL << 19)) >> 20;
    } else {
        rounded = -(((-value_q20) + (1LL << 19)) >> 20);
    }
    if (rounded > 0x7FFFFFFFLL) {
        return 0x7FFFFFFF;
    }
    if (rounded < -0x80000000LL) {
        return (int32_t)0x80000000L;
    }
    return (int32_t)rounded;
}

static uint16_t cycles_to_us_u16(uint32_t cycles)
{
    const uint32_t maximum_cycles =
        0xFFFFUL * MOTOR_TIMER_CYCLES_PER_US;
    if (cycles >= maximum_cycles) {
        return 0xFFFFU;
    }
    return (uint16_t)((cycles + (MOTOR_TIMER_CYCLES_PER_US / 2U)) /
                      MOTOR_TIMER_CYCLES_PER_US);
}

static uint16_t integer_sqrt_u32(uint32_t value)
{
    uint32_t remainder = value;
    uint32_t root = 0U;
    uint32_t bit = 1UL << 30;

    while (bit > remainder) {
        bit >>= 2;
    }
    while (bit != 0U) {
        if (remainder >= (root + bit)) {
            remainder -= root + bit;
            root = (root >> 1) + bit;
        } else {
            root >>= 1;
        }
        bit >>= 2;
    }
    return (uint16_t)root;
}

static void sort_pair_i16(int16_t *left, int16_t *right)
{
    if (*left > *right) {
        int16_t swap = *left;
        *left = *right;
        *right = swap;
    }
}

static int32_t median5_i16(const int16_t values[5])
{
    int16_t sorted[5] = {
        values[0], values[1], values[2], values[3], values[4]
    };

    sort_pair_i16(&sorted[0], &sorted[1]);
    sort_pair_i16(&sorted[3], &sorted[4]);
    sort_pair_i16(&sorted[2], &sorted[4]);
    sort_pair_i16(&sorted[2], &sorted[3]);
    sort_pair_i16(&sorted[1], &sorted[4]);
    sort_pair_i16(&sorted[0], &sorted[3]);
    sort_pair_i16(&sorted[0], &sorted[2]);
    sort_pair_i16(&sorted[1], &sorted[3]);
    sort_pair_i16(&sorted[1], &sorted[2]);
    return sorted[2];
}

static int16_t median3_i16(int16_t first, int16_t second, int16_t third)
{
    sort_pair_i16(&first, &second);
    sort_pair_i16(&second, &third);
    sort_pair_i16(&first, &second);
    return second;
}

static int32_t median3_i32(int32_t first, int32_t second, int32_t third)
{
    if (first > second) {
        int32_t swap = first;
        first = second;
        second = swap;
    }
    if (second > third) {
        int32_t swap = second;
        second = third;
        third = swap;
    }
    if (first > second) {
        int32_t swap = first;
        first = second;
        second = swap;
    }
    return second;
}

static uint16_t median3_u16(uint16_t first,
                            uint16_t second,
                            uint16_t third)
{
    if (first > second) {
        uint16_t swap = first;
        first = second;
        second = swap;
    }
    if (second > third) {
        uint16_t swap = second;
        second = third;
        third = swap;
    }
    if (first > second) {
        uint16_t swap = first;
        first = second;
        second = swap;
    }
    return second;
}

static void reset_dual_adc_median5(int16_t u_history[5],
                                   int16_t v_history[5],
                                   uint8_t *history_index,
                                   uint8_t *history_count)
{
    for (uint8_t index = 0U; index < 5U; ++index) {
        u_history[index] = 0;
        v_history[index] = 0;
    }
    *history_index = 0U;
    *history_count = 0U;
}

static bool filter_dual_adc_median5(int16_t u_history[5],
                                    int16_t v_history[5],
                                    uint8_t *history_index,
                                    uint8_t *history_count,
                                    uint16_t raw_u,
                                    uint16_t raw_v,
                                    uint16_t *filtered_u,
                                    uint16_t *filtered_v)
{
    uint8_t index = *history_index;
    u_history[index] = (int16_t)raw_u;
    v_history[index] = (int16_t)raw_v;
    *history_index = (uint8_t)((index + 1U) % 5U);

    if (*history_count < 5U) {
        ++*history_count;
        if (*history_count < 5U) {
            return false;
        }
    }

    *filtered_u = (uint16_t)median5_i16(u_history);
    *filtered_v = (uint16_t)median5_i16(v_history);
    return true;
}

static int32_t encoder_delta(uint16_t current, uint16_t previous)
{
    int32_t delta = (int32_t)current - (int32_t)previous;
    if (delta > 8191) {
        delta -= 16384;
    } else if (delta < -8192) {
        delta += 16384;
    }
    return delta;
}

static int64_t accumulate_position_counts(int64_t position,
                                          int32_t raw_delta_counts)
{
    int64_t directed_delta = (int64_t)raw_delta_counts *
                             MOTOR_ENCODER_DIRECTION;
    if ((directed_delta > 0) &&
        (position > (0x7FFFFFFFFFFFFFFFLL - directed_delta))) {
        return 0x7FFFFFFFFFFFFFFFLL;
    }
    if ((directed_delta < 0) &&
        (position < ((-0x7FFFFFFFFFFFFFFFLL - 1LL) - directed_delta))) {
        return -0x7FFFFFFFFFFFFFFFLL - 1LL;
    }
    return position + directed_delta;
}

static int64_t position_error_from_target(int32_t target_position,
                                          int64_t measured_position)
{
    int64_t target = target_position;
    if ((measured_position > 0) &&
        (target < ((-0x7FFFFFFFFFFFFFFFLL - 1LL) +
                   measured_position))) {
        return -0x7FFFFFFFFFFFFFFFLL - 1LL;
    }
    if ((measured_position < 0) &&
        (target > (0x7FFFFFFFFFFFFFFFLL + measured_position))) {
        return 0x7FFFFFFFFFFFFFFFLL;
    }
    return target - measured_position;
}

static bool position_accumulator_self_test(void)
{
    volatile int32_t positive_raw_delta = 2 * MOTOR_ENCODER_DIRECTION;
    volatile int32_t negative_raw_delta = -2 * MOTOR_ENCODER_DIRECTION;
    volatile int64_t old_positive_limit = 999999LL;
    volatile int64_t old_negative_limit = -999999LL;
    volatile int64_t above_i32_start = 0x80000000LL;
    volatile int64_t positive_endpoint_start = 0x7FFFFFFFFFFFFFFELL;
    volatile int64_t negative_endpoint_start = -0x7FFFFFFFFFFFFFFFLL;
    int64_t above_old_limit = accumulate_position_counts(
        old_positive_limit, positive_raw_delta);
    int64_t below_old_limit = accumulate_position_counts(
        old_negative_limit, negative_raw_delta);
    int64_t above_i32 = accumulate_position_counts(
        above_i32_start, positive_raw_delta);
    int64_t saturated_positive = accumulate_position_counts(
        positive_endpoint_start, positive_raw_delta);
    int64_t saturated_negative = accumulate_position_counts(
        negative_endpoint_start, negative_raw_delta);

    return (above_old_limit == 1000001LL) &&
           (below_old_limit == -1000001LL) &&
           (above_i32 == 0x80000002LL) &&
           (saturated_positive == 0x7FFFFFFFFFFFFFFFLL) &&
           (saturated_negative == (-0x7FFFFFFFFFFFFFFFLL - 1LL));
}

static uint32_t encoder_max_step_counts(uint32_t elapsed_cycles)
{
    uint64_t numerator = (uint64_t)elapsed_cycles *
                         MOTOR_ENCODER_MAX_TRACKING_SPEED_RPM *
                         MOTOR_ENCODER_COUNTS_PER_REV;
    uint64_t denominator = 60ULL * MOTOR_TIMER_CLOCK_HZ;
    uint64_t rate_limit = (numerator + denominator - 1ULL) / denominator;
    rate_limit += MOTOR_ENCODER_STEP_MARGIN_COUNTS;

    if (rate_limit < MOTOR_ENCODER_MIN_STEP_COUNTS) {
        return MOTOR_ENCODER_MIN_STEP_COUNTS;
    }
    /* Keep the wrapped-angle delta unambiguous. A longer sample gap is
     * handled by re-anchoring before this limit is checked. */
    if (rate_limit > 8191ULL) {
        return 8191U;
    }
    return (uint32_t)rate_limit;
}

static int32_t encoder_velocity_q24(int32_t delta_counts,
                                    uint32_t elapsed_cycles)
{
    if (elapsed_cycles == 0U) {
        elapsed_cycles = 1U;
    }
    return divide_round_i64(
        (int64_t)delta_counts * (1LL << MOTOR_ENCODER_VELOCITY_Q_SHIFT),
        (int32_t)elapsed_cycles);
}

static int32_t encoder_predicted_delta_counts(int32_t velocity_q24,
                                              uint32_t elapsed_cycles)
{
    return divide_round_i64(
        (int64_t)velocity_q24 * elapsed_cycles,
        (1L << MOTOR_ENCODER_VELOCITY_Q_SHIFT));
}

static int32_t encoder_predicted_delta_counts_signed(int32_t velocity_q24,
                                                     int32_t cycle_delta)
{
    return divide_round_i64(
        (int64_t)velocity_q24 * cycle_delta,
        (1L << MOTOR_ENCODER_VELOCITY_Q_SHIFT));
}

static void reset_encoder_velocity_filter(void)
{
    g_encoder_velocity_counts_per_cycle_q24 = 0;
    g_encoder_velocity_valid_samples = 0U;
}

static int32_t encoder_velocity_filter_step(int32_t previous_velocity_q24,
                                            int32_t measured_velocity_q24)
{
    int64_t correction = (int64_t)measured_velocity_q24 -
                         previous_velocity_q24;
    return previous_velocity_q24 + divide_round_i64(
        correction, 1L << MOTOR_ENCODER_VELOCITY_FILTER_SHIFT);
}

static void update_encoder_velocity_filter(int32_t measured_velocity_q24)
{
    if (g_encoder_velocity_valid_samples == 0U) {
        g_encoder_velocity_counts_per_cycle_q24 = measured_velocity_q24;
    } else {
        g_encoder_velocity_counts_per_cycle_q24 =
            encoder_velocity_filter_step(
                g_encoder_velocity_counts_per_cycle_q24,
                measured_velocity_q24);
    }

    if (g_encoder_velocity_valid_samples < 0xFFU) {
        ++g_encoder_velocity_valid_samples;
    }
}

static uint32_t encoder_prediction_residual_limit(uint32_t elapsed_cycles)
{
    if (elapsed_cycles > MOTOR_ENCODER_PREDICTION_MAX_CYCLES) {
        elapsed_cycles = MOTOR_ENCODER_PREDICTION_MAX_CYCLES;
    }
    uint64_t elapsed_us =
        ((uint64_t)elapsed_cycles * 1000000ULL +
         (MOTOR_TIMER_CLOCK_HZ / 2U)) / MOTOR_TIMER_CLOCK_HZ;
    uint64_t numerator = (uint64_t)MOTOR_ENCODER_MAX_ACCEL_RPM_PER_SECOND *
                         MOTOR_ENCODER_COUNTS_PER_REV * elapsed_us *
                         elapsed_us;
    uint64_t denominator = 120ULL * 1000000ULL * 1000000ULL;
    uint64_t acceleration_margin =
        (numerator + denominator - 1ULL) / denominator;
    uint64_t limit = MOTOR_ENCODER_PREDICTION_BASE_MARGIN_COUNTS +
                     acceleration_margin;
    return (limit > 8191ULL) ? 8191U : (uint32_t)limit;
}

static bool encoder_prediction_self_test(void)
{
    const uint32_t one_ms_cycles = MOTOR_TIMER_CLOCK_HZ / 1000U;
    const uint32_t two_ms_cycles = MOTOR_TIMER_CLOCK_HZ / 500U;
    const uint32_t sample_cycles =
        MOTOR_TIMER_CLOCK_HZ / MOTOR_ENCODER_SAMPLE_RATE_HZ;
    int32_t velocity_q24 = encoder_velocity_q24(314, one_ms_cycles);
    int32_t sample_velocity_q24 = encoder_velocity_q24(102, sample_cycles);
    int32_t predicted = encoder_predicted_delta_counts(
        velocity_q24, one_ms_cycles);
    int32_t predicted_negative = encoder_predicted_delta_counts(
        -velocity_q24, one_ms_cycles);
    int32_t predicted_backwards = encoder_predicted_delta_counts_signed(
        velocity_q24, -(int32_t)one_ms_cycles);
    uint32_t one_ms_limit = encoder_prediction_residual_limit(
        one_ms_cycles);
    uint32_t two_ms_limit = encoder_prediction_residual_limit(
        two_ms_cycles);
    int32_t filtered_positive = encoder_velocity_filter_step(100, 140);
    int32_t filtered_negative = encoder_velocity_filter_step(-100, -140);

    return (predicted == 314) &&
           (predicted_negative == -314) &&
           (predicted_backwards == -314) &&
           (MOTOR_SPEED_ESTIMATE_WINDOW_CYCLES == 3000000UL) &&
           (encoder_predicted_delta_counts(sample_velocity_q24,
                                            sample_cycles) == 102) &&
           (cycles_to_us_u16(sample_cycles) == 250U) &&
           (encoder_max_step_counts(sample_cycles) == 340U) &&
           (encoder_prediction_residual_limit(sample_cycles) == 17U) &&
           (one_ms_limit == 30U) &&
           (two_ms_limit == 71U) &&
           (filtered_positive == 110) &&
           (filtered_negative == -110) &&
           ((uint32_t)absolute_i32(320 - predicted) <= one_ms_limit) &&
           ((uint32_t)absolute_i32(400 - predicted) > one_ms_limit);
}

static void reset_speed_measurement_filter(void)
{
    g_speed_mrpm = 0;
    g_speed_feedback_valid = false;
    g_speed_feedback_last_tick = g_encoder_control_ticks;
    g_speed_measurement_history[0] = 0;
    g_speed_measurement_history[1] = 0;
    g_speed_measurement_history[2] = 0;
    g_speed_measurement_history_count = 0U;
    g_speed_measurement_history_index = 0U;
    g_speed_history_start = 0U;
    g_speed_history_count = 0U;
}

static void push_speed_history(int64_t position, uint32_t cycle)
{
    if (g_speed_history_count >= MOTOR_SPEED_HISTORY_SIZE) {
        g_speed_history_start =
            (uint8_t)((g_speed_history_start + 1U) &
                      MOTOR_SPEED_HISTORY_MASK);
        --g_speed_history_count;
    }

    uint8_t write_index =
        (uint8_t)((g_speed_history_start + g_speed_history_count) &
                  MOTOR_SPEED_HISTORY_MASK);
    g_speed_position_history[write_index] = position;
    g_speed_cycle_history[write_index] = cycle;
    ++g_speed_history_count;
}

static int32_t encoder_speed_from_delta(int64_t delta_counts,
                                        uint32_t elapsed_cycles)
{
    if (elapsed_cycles == 0U) {
        elapsed_cycles = 1U;
    }

    /* TIM2 timestamps avoid one-PWM-tick quantization when the SPI read is
     * preempted by the current-control interrupt. */
    int64_t numerator = delta_counts * MOTOR_SPEED_MRPM_CYCLE_NUMERATOR;
    int64_t denominator = MOTOR_ENCODER_COUNTS_PER_REV *
                          (int64_t)elapsed_cycles;
    int64_t magnitude = (numerator >= 0) ? numerator : -numerator;
    int64_t result = (magnitude + (denominator / 2LL)) / denominator;
    if (numerator < 0) {
        result = -result;
    }
    if (result > 0x7FFFFFFFLL) {
        return 0x7FFFFFFF;
    }
    if (result < -0x80000000LL) {
        return (int32_t)0x80000000L;
    }
    return (int32_t)result;
}

static void update_encoder_speed_measurement(uint32_t now_cycles,
                                              uint32_t now_ticks)
{
    /* The configurable 10..40 ms speed-mode window is too slow for
     * endpoint damping. Position regulation needs a bounded 2 ms window. */
    uint32_t window_ms = fast_outer_mode() ?
        MOTOR_POSITION_SPEED_WINDOW_MS : g_loop_config.speed_window_ms;
    uint32_t window_cycles = MOTOR_TIMER_CYCLES_PER_MS * window_ms;
    int64_t current_position = g_position_counts;
    if (g_speed_history_count == 0U) {
        push_speed_history(current_position, now_cycles);
        return;
    }

    uint8_t newest_index = (uint8_t)(
        (g_speed_history_start + g_speed_history_count - 1U) &
        MOTOR_SPEED_HISTORY_MASK);
    uint32_t history_cycles = fast_outer_mode() ?
        MOTOR_TIMER_CLOCK_HZ / MOTOR_POSITION_CONTROL_RATE_HZ :
        MOTOR_ENCODER_SPEED_HISTORY_CYCLES;
    if ((uint32_t)(now_cycles - g_speed_cycle_history[newest_index]) < history_cycles) {
        return;
    }

    /* Keep the closest available sample that is at least one full window
     * old. This gives a rolling estimate on every encoder read rather than
     * a bursty sequence of independent short windows. */
    while (g_speed_history_count > 1U) {
        uint8_t next_index =
            (uint8_t)((g_speed_history_start + 1U) &
                      MOTOR_SPEED_HISTORY_MASK);
        uint32_t next_age_cycles = now_cycles -
                                   g_speed_cycle_history[next_index];
        if (next_age_cycles < window_cycles) {
            break;
        }
        g_speed_history_start = next_index;
        --g_speed_history_count;
    }

    uint8_t anchor_index = g_speed_history_start;
    uint32_t elapsed_cycles = now_cycles -
                              g_speed_cycle_history[anchor_index];
    if (elapsed_cycles >= window_cycles) {
        int64_t delta_counts = current_position -
                               g_speed_position_history[anchor_index];
        int32_t measured_mrpm = encoder_speed_from_delta(delta_counts,
                                                         elapsed_cycles);

        if (g_speed_measurement_history_count == 0U) {
            /* Prime with a real window so startup never sees two fabricated
             * zero samples. */
            g_speed_measurement_history[0] = measured_mrpm;
            g_speed_measurement_history[1] = measured_mrpm;
            g_speed_measurement_history[2] = measured_mrpm;
            g_speed_measurement_history_index = 0U;
            g_speed_measurement_history_count = 3U;
        } else {
            g_speed_measurement_history[g_speed_measurement_history_index] =
                measured_mrpm;
            g_speed_measurement_history_index =
                (uint8_t)((g_speed_measurement_history_index + 1U) % 3U);
        }

        /* The position loop already averages a complete encoder window.
         * A second three-window median delays braking by another history
         * interval. Keep it for the slower speed-only mode. */
        g_speed_mrpm = fast_outer_mode() ?
            measured_mrpm : median3_i32(g_speed_measurement_history[0],
                g_speed_measurement_history[1], g_speed_measurement_history[2]);
        g_speed_feedback_last_tick = now_ticks;
        g_speed_feedback_valid = true;
    }

    push_speed_history(current_position, now_cycles);
}

static uint16_t adc_code_to_mv(uint16_t adc_code, uint16_t vdda_mv)
{
    return (uint16_t)(((uint32_t)adc_code * vdda_mv +
                      (MOTOR_ADC_FULL_SCALE / 2UL)) /
                     MOTOR_ADC_FULL_SCALE);
}

static uint16_t adc_code_to_divided_mv(uint16_t adc_code,
                                       uint16_t vdda_mv,
                                       uint32_t divider_top_ohm,
                                       uint32_t divider_bottom_ohm)
{
    if ((vdda_mv == 0U) || (divider_bottom_ohm == 0U)) {
        return 0U;
    }

    uint64_t numerator = (uint64_t)adc_code * vdda_mv *
                         (divider_top_ohm + divider_bottom_ohm) +
                         ((uint64_t)MOTOR_ADC_FULL_SCALE *
                          divider_bottom_ohm / 2ULL);
    uint64_t denominator = (uint64_t)MOTOR_ADC_FULL_SCALE *
                           divider_bottom_ohm;
    uint64_t result = numerator / denominator;
    return (result <= 0xFFFFULL) ? (uint16_t)result : 0xFFFFU;
}

typedef struct
{
    uint16_t adc;
    int16_t temperature_c;
} motor_ntc_lookup_point_t;

/* R59 is the populated 10 kOhm B3950 board NTC. */
static const motor_ntc_lookup_point_t board_ntc_table[] = {
    {3996U, -40}, {3955U, -35}, {3900U, -30}, {3830U, -25},
    {3740U, -20}, {3629U, -15}, {3495U, -10}, {3337U, -5},
    {3156U,   0}, {2955U,   5}, {2738U,  10}, {2510U,  15},
    {2278U,  20}, {2048U,  25}, {1825U,  30}, {1614U,  35},
    {1419U,  40}, {1241U,  45}, {1081U,  50}, { 940U,  55},
    { 815U,  60}, { 707U,  65}, { 613U,  70}, { 532U,  75},
    { 462U,  80}, { 401U,  85}, { 350U,  90}, { 305U,  95},
    { 267U, 100}, { 234U, 105}, { 206U, 110}, { 181U, 115},
    { 160U, 120}, { 142U, 125}, { 126U, 130}, { 112U, 135},
    { 100U, 140}, {  89U, 145}, {  80U, 150}
};

/* The external motor sensor measures about 92.5 kOhm at room temperature:
 * 2.96 V with 3.28 V VDDA and the board's 10 kOhm pull-up. That identifies a
 * 100 kOhm-class sensor, not the 10 kOhm R59 part. Keep a separate B3950 table
 * so the two physically different dividers cannot silently share a scale. */
static const motor_ntc_lookup_point_t motor_ntc_table[] = {
    {4085U, -40}, {4081U, -35}, {4075U, -30}, {4067U, -25},
    {4057U, -20}, {4043U, -15}, {4026U, -10}, {4004U,  -5},
    {3977U,   0}, {3943U,   5}, {3902U,  10}, {3852U,  15},
    {3792U,  20}, {3723U,  25}, {3642U,  30}, {3549U,  35},
    {3445U,  40}, {3329U,  45}, {3202U,  50}, {3066U,  55},
    {2920U,  60}, {2768U,  65}, {2611U,  70}, {2452U,  75},
    {2291U,  80}, {2133U,  85}, {1977U,  90}, {1827U,  95},
    {1683U, 100}, {1546U, 105}, {1417U, 110}, {1297U, 115},
    {1185U, 120}, {1081U, 125}, { 986U, 130}, { 899U, 135},
    { 820U, 140}, { 747U, 145}, { 682U, 150}
};

static int32_t ntc_table_adc_to_mc(
    uint16_t adc_code,
    const motor_ntc_lookup_point_t *table,
    uint32_t point_count)
{
    if (adc_code >= table[0].adc) {
        return (int32_t)table[0].temperature_c * 1000L;
    }
    for (uint32_t index = 0U; index + 1U < point_count; ++index) {
        uint16_t high_adc = table[index].adc;
        uint16_t low_adc = table[index + 1U].adc;
        if ((adc_code <= high_adc) && (adc_code >= low_adc)) {
            int32_t high_temp_mc =
                (int32_t)table[index].temperature_c * 1000L;
            int32_t temperature_step_mc =
                (int32_t)(table[index + 1U].temperature_c -
                          table[index].temperature_c) * 1000L;
            int32_t adc_position = (int32_t)high_adc - adc_code;
            return high_temp_mc +
                   (adc_position * temperature_step_mc) /
                   ((int32_t)high_adc - low_adc);
        }
    }
    return (int32_t)table[point_count - 1U].temperature_c * 1000L;
}

static int32_t board_ntc_adc_to_mc(uint16_t adc_code,
                                   bool *valid,
                                   bool *present)
{
    *valid = false;
    *present = false;
    if (adc_code >= MOTOR_BOARD_NTC_OPEN_ADC) {
        return 0;
    }
    *present = true;
    if (adc_code <= MOTOR_NTC_SHORT_ADC) {
        return 0;
    }
    *valid = true;
    return ntc_table_adc_to_mc(
        adc_code, board_ntc_table,
        (uint32_t)(sizeof(board_ntc_table) / sizeof(board_ntc_table[0])));
}

static uint16_t median9_u16(const uint16_t samples[MOTOR_NTC_HISTORY_SIZE])
{
    uint16_t sorted[MOTOR_NTC_HISTORY_SIZE];
    for (uint32_t index = 0U; index < MOTOR_NTC_HISTORY_SIZE; ++index) {
        sorted[index] = samples[index];
    }
    for (uint32_t index = 1U; index < MOTOR_NTC_HISTORY_SIZE; ++index) {
        uint16_t value = sorted[index];
        uint32_t insert = index;
        while ((insert != 0U) && (sorted[insert - 1U] > value)) {
            sorted[insert] = sorted[insert - 1U];
            --insert;
        }
        sorted[insert] = value;
    }
    return sorted[MOTOR_NTC_HISTORY_SIZE / 2U];
}

static motor_ntc_state_t motor_ntc_classify(uint16_t adc_code)
{
    if (adc_code >= MOTOR_MOTOR_NTC_OPEN_ADC) {
        return MOTOR_NTC_STATE_OPEN;
    }
    if (adc_code <= MOTOR_NTC_SHORT_ADC) {
        return MOTOR_NTC_STATE_SHORT;
    }
    return MOTOR_NTC_STATE_VALID;
}

static void motor_ntc_qualify_state(motor_ntc_filter_state_t *filter,
                                    motor_ntc_state_t candidate)
{
    if (candidate != filter->candidate_state) {
        filter->candidate_state = candidate;
        filter->candidate_count = 1U;
    } else if (filter->candidate_count < 0xFFU) {
        ++filter->candidate_count;
    }

    if ((filter->candidate_count >= MOTOR_NTC_STATE_QUALIFY_SAMPLES) &&
        (candidate != filter->qualified_state)) {
        filter->qualified_state = candidate;
        filter->temperature_initialized = false;
    }
}

static void motor_ntc_filter_step(motor_ntc_filter_state_t *filter,
                                  uint16_t adc_code,
                                  uint16_t *filtered_adc,
                                  int32_t *temperature_mc,
                                  bool *valid,
                                  bool *present)
{
    filter->history[filter->history_index] = adc_code;
    filter->history_index = (uint8_t)(
        (filter->history_index + 1U) % MOTOR_NTC_HISTORY_SIZE);
    if (filter->history_count < MOTOR_NTC_HISTORY_SIZE) {
        ++filter->history_count;
    }

    *filtered_adc = 0U;
    *temperature_mc = 0;
    *valid = false;
    *present = false;
    if (filter->history_count < MOTOR_NTC_HISTORY_SIZE) {
        return;
    }

    uint16_t median_adc = median9_u16(filter->history);
    *filtered_adc = median_adc;
    motor_ntc_qualify_state(filter, motor_ntc_classify(median_adc));

    if (filter->qualified_state == MOTOR_NTC_STATE_OPEN) {
        return;
    }
    if (filter->qualified_state == MOTOR_NTC_STATE_SHORT) {
        *present = true;
        return;
    }
    if (filter->qualified_state != MOTOR_NTC_STATE_VALID) {
        return;
    }

    *present = true;
    *valid = true;
    int32_t candidate_temperature_mc = ntc_table_adc_to_mc(
        median_adc, motor_ntc_table,
        (uint32_t)(sizeof(motor_ntc_table) / sizeof(motor_ntc_table[0])));
    if (!filter->temperature_initialized) {
        filter->temperature_mc = candidate_temperature_mc;
        filter->temperature_initialized = true;
    } else {
        int32_t delta_mc = candidate_temperature_mc -
                           filter->temperature_mc;
        if (delta_mc > MOTOR_NTC_RATE_GATE_MC) {
            delta_mc = MOTOR_NTC_RATE_GATE_MC;
        } else if (delta_mc < -MOTOR_NTC_RATE_GATE_MC) {
            delta_mc = -MOTOR_NTC_RATE_GATE_MC;
        }
        filter->temperature_mc += divide_round_i32(
            delta_mc, 1L << MOTOR_NTC_TEMPERATURE_FILTER_SHIFT);
    }
    *temperature_mc = filter->temperature_mc;
}

static bool motor_ntc_filter_self_test(void)
{
    motor_ntc_filter_state_t filter = {0};
    uint16_t filtered_adc = 0U;
    int32_t temperature_mc = 0;
    bool valid = false;
    bool present = false;
    uint32_t prime_samples = MOTOR_NTC_HISTORY_SIZE +
                             MOTOR_NTC_STATE_QUALIFY_SAMPLES - 1U;

    if ((ntc_table_adc_to_mc(
             2048U, board_ntc_table,
             (uint32_t)(sizeof(board_ntc_table) /
                        sizeof(board_ntc_table[0]))) != 25000L) ||
        (ntc_table_adc_to_mc(
             3723U, motor_ntc_table,
             (uint32_t)(sizeof(motor_ntc_table) /
                        sizeof(motor_ntc_table[0]))) != 25000L)) {
        return false;
    }

    for (uint32_t index = 0U; index < prime_samples; ++index) {
        motor_ntc_filter_step(&filter, 3695U, &filtered_adc,
                              &temperature_mc, &valid, &present);
    }
    if (!valid || !present || (filtered_adc != 3695U) ||
        (temperature_mc < 26000L) || (temperature_mc > 28000L)) {
        return false;
    }

    int32_t baseline_temperature_mc = temperature_mc;
    motor_ntc_filter_step(&filter, 2500U, &filtered_adc,
                          &temperature_mc, &valid, &present);
    if (!valid || !present || (filtered_adc != 3695U) ||
        (temperature_mc != baseline_temperature_mc)) {
        return false;
    }

    for (uint32_t index = 0U; index <
         (MOTOR_NTC_HISTORY_SIZE + MOTOR_NTC_STATE_QUALIFY_SAMPLES); ++index) {
        motor_ntc_filter_step(&filter, MOTOR_ADC_FULL_SCALE,
                              &filtered_adc, &temperature_mc,
                              &valid, &present);
    }
    return !valid && !present &&
           (filter.qualified_state == MOTOR_NTC_STATE_OPEN);
}

static uint32_t evaluate_power_status(uint16_t bus_mv,
                                      uint16_t supply_12v_mv,
                                      int32_t mos_temperature_mc,
                                      bool mos_ntc_valid,
                                      bool motor_ntc_present,
                                      bool motor_ntc_valid,
                                      int32_t motor_temperature_mc,
                                      bool vdda_valid)
{
    uint32_t flags = MOTOR_POWER_STATUS_NONE;
    if (!vdda_valid) {
        flags |= MOTOR_POWER_STATUS_NOT_READY;
    }
    if (bus_mv < MOTOR_BUS_MIN_MV) {
        flags |= MOTOR_POWER_STATUS_BUS_UNDERVOLT;
    } else if (bus_mv > MOTOR_BUS_MAX_MV) {
        flags |= MOTOR_POWER_STATUS_BUS_OVERVOLT;
    }
    if (supply_12v_mv < MOTOR_AUXILIARY_MIN_MV) {
        flags |= MOTOR_POWER_STATUS_AUX_UNDERVOLT;
    } else if (supply_12v_mv > MOTOR_AUXILIARY_MAX_MV) {
        flags |= MOTOR_POWER_STATUS_AUX_OVERVOLT;
    }
    if (!mos_ntc_valid) {
        flags |= MOTOR_POWER_STATUS_MOS_NTC;
    } else if (mos_temperature_mc > MOTOR_MOS_TEMP_LIMIT_MC) {
        flags |= MOTOR_POWER_STATUS_MOS_OVERTEMP;
    }
    if (motor_ntc_present && !motor_ntc_valid) {
        flags |= MOTOR_POWER_STATUS_MOTOR_NTC;
    } else if (motor_ntc_present &&
               (motor_temperature_mc > MOTOR_MOTOR_TEMP_LIMIT_MC)) {
        flags |= MOTOR_POWER_STATUS_MOTOR_OVERTEMP;
    }
    return flags;
}

static int32_t current_gain_for_bus(int32_t nominal_gain,
                                    uint16_t bus_mv)
{
    uint32_t effective_bus_mv = bus_mv;
    if ((effective_bus_mv < MOTOR_BUS_MIN_MV) ||
        (effective_bus_mv > MOTOR_BUS_MAX_MV)) {
        effective_bus_mv = MOTOR_CURRENT_GAIN_NOMINAL_BUS_MV;
    }

    return (int32_t)(((int64_t)nominal_gain *
                      MOTOR_CURRENT_GAIN_NOMINAL_BUS_MV +
                      (effective_bus_mv / 2U)) /
                     effective_bus_mv);
}

static uint16_t current_gain_bus_slew(uint16_t previous_bus_mv,
                                      uint16_t candidate_bus_mv,
                                      bool pwm_enabled)
{
    if (!pwm_enabled ||
        (previous_bus_mv < MOTOR_BUS_MIN_MV) ||
        (previous_bus_mv > MOTOR_BUS_MAX_MV) ||
        (candidate_bus_mv >= previous_bus_mv)) {
        return candidate_bus_mv;
    }

    uint16_t minimum_bus_mv =
        (previous_bus_mv > MOTOR_CURRENT_GAIN_BUS_FALL_SLEW_MV) ?
        (uint16_t)(previous_bus_mv -
                   MOTOR_CURRENT_GAIN_BUS_FALL_SLEW_MV) : 0U;
    return (candidate_bus_mv < minimum_bus_mv) ?
        minimum_bus_mv : candidate_bus_mv;
}

static bool update_current_gain_bus_filter(uint16_t bus_mv,
                                           uint16_t *filtered_bus_mv)
{
    uint8_t index = g_current_gain_bus_history_index;
    g_current_gain_bus_history_mv[index] = bus_mv;
    g_current_gain_bus_history_index = (uint8_t)(
        (index + 1U) % MOTOR_CURRENT_GAIN_BUS_HISTORY_SIZE);
    if (g_current_gain_bus_history_count <
        MOTOR_CURRENT_GAIN_BUS_HISTORY_SIZE) {
        ++g_current_gain_bus_history_count;
    }
    if (g_current_gain_bus_history_count <
        MOTOR_CURRENT_GAIN_BUS_HISTORY_SIZE) {
        return false;
    }

    *filtered_bus_mv = median3_u16(
        g_current_gain_bus_history_mv[0],
        g_current_gain_bus_history_mv[1],
        g_current_gain_bus_history_mv[2]);
    return true;
}

static bool current_gain_scaling_self_test(void)
{
    for (uint32_t index = 0U;
         index < sizeof(g_motor_profiles) / sizeof(g_motor_profiles[0]);
         ++index) {
        const motor_profile_t *profile = &g_motor_profiles[index];
        if ((current_gain_for_bus(profile->nominal_current_kp_q20, 15000U) !=
             profile->nominal_current_kp_q20) ||
            (current_gain_for_bus(profile->nominal_current_kp_q20, 30000U) !=
             (profile->nominal_current_kp_q20 + 1) / 2) ||
            (current_gain_for_bus(profile->nominal_current_ki_q20, 30000U) !=
             (profile->nominal_current_ki_q20 + 1) / 2) ||
            (current_gain_for_bus(profile->nominal_current_kp_q20, 4000U) !=
             profile->nominal_current_kp_q20)) {
            return false;
        }
    }
    return (current_gain_for_bus(
                MOTOR_UE9017_CURRENT_KP_Q20, 15000U) == 19400) &&
           (current_gain_for_bus(
                MOTOR_UE9017_CURRENT_KP_Q20, 30000U) == 9700) &&
           (current_gain_for_bus(
                MOTOR_UE9017_CURRENT_KI_Q20, 30000U) == 1216) &&
           (current_gain_for_bus(
                MOTOR_UE6815_CURRENT_KP_Q20, 15000U) == 65541) &&
           (current_gain_for_bus(
                MOTOR_UE6815_CURRENT_KI_Q20, 15000U) == 7250) &&
           (median3_u16(30000U, 9000U, 30100U) == 30000U) &&
           (current_gain_bus_slew(30000U, 10000U, true) == 29500U) &&
           (current_gain_bus_slew(15000U, 30000U, true) == 30000U) &&
           (current_gain_bus_slew(30000U, 15000U, false) == 15000U);
}

/* A JEOS observed before the conversion deadline means this sequence's
 * data registers are stable: no new injected sequence can start until it is
 * consumed/cancelled. Give the foreground at most the current 10 ms period
 * to publish it. A late or missing JEOS still expires at 2 ms. Call locked. */
static bool monitor_result_expired(void)
{
    return g_power_monitor_conversion_age_ms >=
        (g_mon_done_in_time ? MOTOR_POWER_MONITOR_PERIOD_MS : MOTOR_POWER_MONITOR_CONVERSION_TIMEOUT_MS);
}

static void update_power_monitor(uint16_t raw_supply_12v,
                                 uint16_t raw_bus,
                                 uint16_t raw_mos_ntc,
                                 uint16_t raw_motor_ntc,
                                 uint16_t motor_ntc_sample,
                                 uint16_t motor_ntc_sample_span,
                                 bool motor_ntc_sampled,
                                 uint32_t monitor_sequence)
{
    uint16_t vdda_mv = g_vdda_mv;
    bool vdda_valid = g_vdda_valid;
    uint16_t supply_12v_mv = adc_code_to_divided_mv(
        raw_supply_12v, vdda_mv,
        MOTOR_12V_DIVIDER_TOP_OHM, MOTOR_12V_DIVIDER_BOTTOM_OHM);
    uint16_t bus_mv = adc_code_to_divided_mv(
        raw_bus, vdda_mv,
        MOTOR_BUS_DIVIDER_TOP_OHM, MOTOR_BUS_DIVIDER_BOTTOM_OHM);
    bool mos_ntc_valid;
    bool mos_ntc_present;
    bool motor_ntc_valid = g_motor_ntc_valid;
    bool motor_ntc_present = g_motor_ntc_present;
    uint16_t motor_ntc_filtered_adc = g_motor_ntc_filtered_adc;
    int32_t mos_temperature_mc = board_ntc_adc_to_mc(
        raw_mos_ntc, &mos_ntc_valid, &mos_ntc_present);
    int32_t motor_temperature_mc = g_motor_temperature_mc;
    if (motor_ntc_sampled) {
        motor_ntc_filter_step(&g_motor_ntc_filter, motor_ntc_sample,
                              &motor_ntc_filtered_adc,
                              &motor_temperature_mc,
                              &motor_ntc_valid, &motor_ntc_present);
    }
    uint32_t sample_flags = evaluate_power_status(
        bus_mv, supply_12v_mv, mos_temperature_mc, mos_ntc_valid,
        motor_ntc_present, motor_ntc_valid, motor_temperature_mc,
        vdda_valid);
    uint32_t blocking_flags =
        sample_flags & ~MOTOR_POWER_TEMPERATURE_FLAGS;
    bool gain_update = false;
    uint16_t gain_bus_mv = g_current_gain_bus_mv;
    int32_t current_kp = g_current_kp_q20_permille_per_ma;
    int32_t current_ki = g_current_ki_q20_permille_per_ma_sample;
    bool bus_sample_valid = vdda_valid &&
                            (bus_mv >= MOTOR_BUS_MIN_MV) &&
                            (bus_mv <= MOTOR_BUS_MAX_MV);
    uint16_t median_bus_mv;
    if (bus_sample_valid &&
        update_current_gain_bus_filter(bus_mv, &median_bus_mv)) {
        gain_bus_mv = current_gain_bus_slew(
            g_current_gain_bus_mv, median_bus_mv, g_enable_request);
        current_kp = current_gain_for_bus(
            g_motor_profile->nominal_current_kp_q20, gain_bus_mv);
        current_ki = current_gain_for_bus(
            g_motor_profile->nominal_current_ki_q20, gain_bus_mv);
        gain_update = true;
    }

    uint32_t primask = critical_enter();
    /* A queue error can cancel this conversion while the main-loop math is
     * preempted. Never replace that error with a stale healthy result. */
    if (!g_power_monitor_conversion_active || !g_power_monitor_adc1_done ||
        !g_power_monitor_adc2_done ||
        g_power_monitor_sequence != monitor_sequence || !g_mon_done_in_time || monitor_result_expired()) {
        critical_exit(primask);
        return;
    }
    g_supply_12v_adc = raw_supply_12v;
    g_supply_12v_mv = supply_12v_mv;
    g_bus_adc = raw_bus;
    g_bus_mv = bus_mv;
    if (gain_update) {
        g_current_gain_bus_mv = gain_bus_mv;
        g_current_kp_q20_permille_per_ma = current_kp;
        g_current_ki_q20_permille_per_ma_sample = current_ki;
    }
    g_mos_ntc_adc = raw_mos_ntc;
    if (motor_ntc_sampled) {
        g_motor_ntc_adc = raw_motor_ntc;
        g_motor_ntc_filtered_adc = motor_ntc_filtered_adc;
        g_motor_ntc_sample_span_adc = motor_ntc_sample_span;
    }
    g_mos_temperature_mc = mos_temperature_mc;
    g_motor_temperature_mc = motor_temperature_mc;
    g_mos_ntc_valid = mos_ntc_valid;
    g_motor_ntc_valid = motor_ntc_valid;
    g_motor_ntc_present = motor_ntc_present;
    g_motor_ntc_sample_live = motor_ntc_sampled;
    /* Age from conversion START (conservative), not foreground publication. */
    g_power_monitor_age_ms = g_power_monitor_conversion_age_ms;
    g_mon_stale_episode=false;
    if (blocking_flags == MOTOR_POWER_STATUS_NONE) {
        g_power_monitor_bad_samples = 0U;
        if (g_power_monitor_good_samples <
            MOTOR_POWER_MONITOR_GOOD_SAMPLES) {
            ++g_power_monitor_good_samples;
        }
        g_power_monitor_valid =
            g_power_monitor_good_samples >= MOTOR_POWER_MONITOR_GOOD_SAMPLES;
        g_power_fault_flags = sample_flags;
        if (!g_power_monitor_valid) {
            g_power_fault_flags |= MOTOR_POWER_STATUS_NOT_READY;
        }
        g_adc_error_flags &= ~MOTOR_ADC_ERROR_POWER_MONITOR;
    } else {
        g_power_monitor_good_samples = 0U;
        g_power_monitor_valid = false;
        if (g_power_monitor_bad_samples < 0xFFU) {
            ++g_power_monitor_bad_samples;
        }
        g_power_fault_flags = sample_flags;
        g_adc_error_flags |= MOTOR_ADC_ERROR_POWER_MONITOR;
    }
    g_power_monitor_conversion_active = false;
    g_power_monitor_conversion_age_ms = 0U;
    g_power_monitor_adc1_done = false;
    g_power_monitor_adc2_done = false;
    g_power_monitor_motor_ntc_active = false;
    critical_exit(primask);

    (void)mos_ntc_present;
}

static void service_completed_power_monitor(void)
{
    /* Leave conversion_active set until the result is committed, so the
     * current ISR cannot start another injected sequence and replace JDR.
     * Only copy registers here; divisions and NTC lookup remain preemptible. */
    uint32_t primask = critical_enter();
    if (!g_power_monitor_conversion_active || !g_power_monitor_adc1_done ||
        !g_power_monitor_adc2_done || !g_mon_done_in_time || monitor_result_expired()) {
        critical_exit(primask);
        return;
    }
    bool motor_ntc_sampled = g_power_monitor_motor_ntc_active &&
                             !g_enable_request &&
                             ((TIM1->BDTR & TIM_BDTR_MOE) == 0U);
    uint32_t monitor_sequence = g_power_monitor_sequence;
    uint16_t raw_supply_12v = (uint16_t)ADC1->JDR1;
    uint16_t raw_bus = (uint16_t)ADC1->JDR2;
    uint16_t raw_mos_ntc = (uint16_t)ADC1->JDR3;
    uint16_t raw_motor_ntc = motor_ntc_sampled ?
        (uint16_t)ADC2->JDR1 : g_motor_ntc_adc;
    uint16_t raw_motor_ntc_2 = motor_ntc_sampled ?
        (uint16_t)ADC2->JDR2 : raw_motor_ntc;
    uint16_t raw_motor_ntc_3 = motor_ntc_sampled ?
        (uint16_t)ADC2->JDR3 : raw_motor_ntc;
    critical_exit(primask);

    uint16_t motor_ntc_sample = median3_u16(
        raw_motor_ntc, raw_motor_ntc_2, raw_motor_ntc_3);
    uint16_t motor_ntc_min = raw_motor_ntc;
    uint16_t motor_ntc_max = raw_motor_ntc;
    if (raw_motor_ntc_2 < motor_ntc_min) { motor_ntc_min = raw_motor_ntc_2; }
    if (raw_motor_ntc_3 < motor_ntc_min) { motor_ntc_min = raw_motor_ntc_3; }
    if (raw_motor_ntc_2 > motor_ntc_max) { motor_ntc_max = raw_motor_ntc_2; }
    if (raw_motor_ntc_3 > motor_ntc_max) { motor_ntc_max = raw_motor_ntc_3; }
    update_power_monitor(raw_supply_12v, raw_bus, raw_mos_ntc,
                         raw_motor_ntc, motor_ntc_sample,
                         (uint16_t)(motor_ntc_max - motor_ntc_min),
                         motor_ntc_sampled, monitor_sequence);
}

static bool power_monitor_ready(void)
{
    return g_power_monitor_valid &&
           !(g_mos_ntc_valid && g_mos_temperature_mc >= MOTOR_MOS_TEMP_LIMIT_MC) &&
           (g_power_monitor_age_ms <= MOTOR_POWER_MONITOR_TIMEOUT_MS) &&
           ((g_power_fault_flags & ~MOTOR_POWER_TEMPERATURE_FLAGS) ==
            MOTOR_POWER_STATUS_NONE);
}

static bool start_power_monitor_conversion(void)
{
    if (!g_power_monitor_due || g_power_monitor_conversion_active ||
        ((ADC1->CR & (ADC_CR_JADSTART | ADC_CR_JADSTP |
                      ADC_CR_ADDIS)) != 0U) ||
        ((ADC2->CR & (ADC_CR_JADSTART | ADC_CR_JADSTP |
                      ADC_CR_ADDIS)) != 0U)) {
        return false;
    }

    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC | ADC_ISR_JQOVF;
    ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC | ADC_ISR_JQOVF;
    bool sample_motor_ntc = !g_enable_request &&
                            ((TIM1->BDTR & TIM_BDTR_MOE) == 0U);
    g_power_monitor_adc1_done = false;
    g_power_monitor_adc2_done = !sample_motor_ntc;
    g_mon_done_in_time=false;
    g_power_monitor_motor_ntc_active = sample_motor_ntc;
    g_power_monitor_conversion_age_ms = 0U;
    g_power_monitor_conversion_active = true;
    ++g_power_monitor_sequence;
    g_power_monitor_due = false;
    if (sample_motor_ntc) {
        ADC2->CR |= ADC_CR_JADSTART;
    }
    ADC1->CR |= ADC_CR_JADSTART;
    return true;
}

static void stop_active_injected_conversion(ADC_TypeDef *adc)
{
    uint32_t cr = adc->CR;
    if (((cr & ADC_CR_JADSTART) != 0U) &&
        ((cr & (ADC_CR_JADSTP | ADC_CR_ADDIS)) == 0U)) {
        adc->CR |= ADC_CR_JADSTP;
    }
}

static int32_t adc_delta_to_ma(int32_t adc_delta)
{
    /* VDDA service code precomputes mA/ADC-code in Q16 so the 20 kHz ADC
     * interrupt needs only a multiply and a shift. The transfer slope is
     * centralized in MOTOR_CURRENT_SENSE_UV_PER_A for shunt calibration. */
    int64_t scaled = (int64_t)adc_delta *
                     (int64_t)g_current_ma_per_code_q16;
    if (scaled >= 0) {
        return (int32_t)((scaled + 0x8000LL) >> 16);
    }
    return -(int32_t)(((-scaled) + 0x8000LL) >> 16);
}

static void gpio_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN;

    /* PA0 = ADC1_IN1 (bus), PA1 = ADC1_IN2 (V current),
     * PA2 = ADC1_IN3 (12 V monitor), PA6 = ADC2_IN3 (U current),
     * PA4 = ADC2_IN17 (W current, second-rank diagnostic only). */
    GPIOA->MODER |= (3UL << (0U * 2U)) | (3UL << (1U * 2U)) |
                    (3UL << (2U * 2U)) | (3UL << (4U * 2U)) | (3UL << (6U * 2U));
    GPIOA->PUPDR &= ~((3UL << (0U * 2U)) | (3UL << (1U * 2U)) |
                      (3UL << (2U * 2U)) | (3UL << (4U * 2U)) | (3UL << (6U * 2U)));

    /* TIM1 CH1/2/3 and CH1N/2N/3N use AF6. */
    GPIOA->MODER &= ~((3UL << 14) | (3UL << 16) | (3UL << 18) | (3UL << 20));
    GPIOA->MODER |= (2UL << 14) | (2UL << 16) | (2UL << 18) | (2UL << 20);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFUL << 28)) | (6UL << 28);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~0xFFFUL) |
                    (6UL << 0) | (6UL << 4) | (6UL << 8);

    GPIOB->MODER &= ~((3UL << 0) | (3UL << 2) | (3UL << 4) |
                      (3UL << 20) | (3UL << 22));
    GPIOB->MODER |= (2UL << 0) | (2UL << 2) | (3UL << 4) |
                    (2UL << 20) | (3UL << 22);
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~0xFFUL) | (6UL << 0) | (6UL << 4);
    GPIOB->PUPDR &= ~((3UL << 4) | (3UL << 22));

    /* PB10 = TIM1_BKIN, AF12. The pull-up keeps an open input inactive. */
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~(0xFUL << 8)) | (12UL << 8);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3UL << 20)) | (1UL << 20);
}

static void fault_input_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    SYSCFG->EXTICR[2] = (SYSCFG->EXTICR[2] & ~(0xFUL << 8)) | (1UL << 8);
    EXTI->IMR1 |= EXTI_IMR1_IM10;
    EXTI->FTSR1 |= EXTI_FTSR1_FT10;
    EXTI->PR1 = EXTI_PR1_PIF10;

    NVIC_SetPriority(EXTI15_10_IRQn, 0U);
    NVIC_ClearPendingIRQ(EXTI15_10_IRQn);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}

static void encoder_service_irq_init(void)
{
    /* ADC1_2 pends this lower-priority software IRQ every fifth PWM sample.
     * Keeping SPI work outside the current ISR preserves its timing while
     * making encoder service independent of main-loop and UART latency. */
    NVIC_SetPriority(TIM6_DAC_IRQn, 2U);
    NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
}

static bool cycle_counter_init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    (void)RCC->APB1ENR1;
    RCC->APB1RSTR1 |= RCC_APB1RSTR1_TIM2RST;
    RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_TIM2RST;

    /* TIM2 is a 32-bit free-running counter. Keep it independent of the
     * debugger so a J-Link detach cannot stop encoder timestamps. */
    DBGMCU->APB1FZR1 &= ~DBGMCU_APB1FZR1_DBG_TIM2_STOP;
    TIM2->CR1 = 0U;
    TIM2->PSC = 0U;
    TIM2->ARR = 0xFFFFFFFFUL;
    TIM2->CNT = 0U;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;
    TIM2->CR1 = TIM_CR1_CEN;

    uint32_t started = TIM2->CNT;
    for (volatile uint32_t count = 0U; count < 64U; ++count) {
        __NOP();
    }
    return ((TIM2->CR1 & TIM_CR1_CEN) != 0U) &&
           ((TIM2->CNT - started) != 0U);
}

static void timer_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

    /* Keep PWM/ADC timing coherent while the debugger has the core halted. */
    DBGMCU->APB2FZ |= DBGMCU_APB2FZ_DBG_TIM1_STOP;

    TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CMS_0;
    TIM1->CR2 = MOTOR_TIM_TRGO2_OC4REF;
    TIM1->PSC = 0U;
    TIM1->ARR = MOTOR_PWM_ARR;
    TIM1->RCR = 0U;
    TIM1->CCMR1 = MOTOR_TIM_CH1_PWM_MODE | TIM_CCMR1_OC1PE |
                  MOTOR_TIM_CH2_PWM_MODE | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = MOTOR_TIM_CH3_PWM_MODE | TIM_CCMR2_OC3PE |
                  MOTOR_TIM_CH4_PWM2_MODE | TIM_CCMR2_OC4PE;
    TIM1->CCER = MOTOR_TIM_ALL_OUTPUTS | MOTOR_TIM_ADC_TRIGGER_ENABLE;
    TIM1->CCR1 = MOTOR_PWM_ARR / 2U;
    TIM1->CCR2 = MOTOR_PWM_ARR / 2U;
    TIM1->CCR3 = MOTOR_PWM_ARR / 2U;
    TIM1->CCR4 = MOTOR_ADC_TRIGGER_AFTER_ZERO_TICKS;

    /* PB10 break protection is armed by motor_control_1ms_irq() after the
     * startup guard. This prevents a power-up transient from latching BIF. */
    TIM1->BDTR = (MOTOR_DEADTIME_DTG & TIM_BDTR_DTG_Msk);
    TIM1->DIER = 0U;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 |= TIM_CR1_CEN;
}

static bool adc_enable_and_calibrate(ADC_TypeDef *adc)
{
    adc->CR &= ~ADC_CR_ADEN;
    adc->CR &= ~ADC_CR_DEEPPWD;
    adc->CR |= ADC_CR_ADVREGEN;
    uint32_t regulator_start = TIM2->CNT;
    while ((TIM2->CNT - regulator_start) <
           (MOTOR_TIMER_CLOCK_HZ / 50000UL)) { }

    adc->CR &= ~ADC_CR_ADCALDIF;
    adc->CR |= ADC_CR_ADCAL;
    for (uint32_t count = 0U; count < MOTOR_ADC_INIT_POLL_LIMIT; ++count) {
        if ((adc->CR & ADC_CR_ADCAL) == 0U) {
            return true;
        }
    }
    return false;
}

static bool adc_init(void)
{
    RCC->CCIPR = (RCC->CCIPR & ~(RCC_CCIPR_ADC12SEL_Msk |
                                  RCC_CCIPR_ADC345SEL_Msk)) |
                 MOTOR_ADC_KERNEL_CLOCK_SYSCLK |
                 MOTOR_ADC345_KERNEL_CLOCK_SYSCLK;
    RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN | RCC_AHB2ENR_ADC345EN;

    ADC1->CR &= ~ADC_CR_ADEN;
    ADC2->CR &= ~ADC_CR_ADEN;
    ADC3->CR &= ~ADC_CR_ADEN;
    if (!adc_enable_and_calibrate(ADC1) ||
        !adc_enable_and_calibrate(ADC2) ||
        !adc_enable_and_calibrate(ADC3)) {
        return false;
    }

    /* RM0440 regular simultaneous mode with two DMA channels (MDMA=00).
     * Read each ADC's DR at its own EOC, retaining both equal-length ranks.
     * The current ISR accepts a sample only after both DMAs have completed. */
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMAMUX1EN;
    (void)RCC->AHB1ENR;
    DMA1_Channel1->CCR = 0U;
    DMA1_Channel2->CCR = 0U;
    DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
    DMAMUX1_Channel0->CCR = MOTOR_ADC_DMAMUX_REQUEST;
    DMAMUX1_Channel1->CCR = MOTOR_ADC2_DMAMUX_REQUEST;
    DMA1_Channel1->CPAR = (uint32_t)(uintptr_t)&ADC1->DR;
    DMA1_Channel1->CMAR = (uint32_t)(uintptr_t)g_current_adc1_dma;
    DMA1_Channel1->CNDTR = 2U;
    DMA1_Channel2->CPAR = (uint32_t)(uintptr_t)&ADC2->DR;
    DMA1_Channel2->CMAR = (uint32_t)(uintptr_t)g_current_adc2_dma;
    DMA1_Channel2->CNDTR = 2U;
    g_current_adc1_dma[0] = g_current_adc1_dma[1] = 0U;
    g_current_adc2_dma[0] = g_current_adc2_dma[1] = 0U;
    DMA1_Channel1->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_PSIZE_0 |
                         DMA_CCR_MSIZE_0 | DMA_CCR_PL_1 | DMA_CCR_EN;
    DMA1_Channel2->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_PSIZE_0 |
                         DMA_CCR_MSIZE_0 | DMA_CCR_PL_1 | DMA_CCR_EN;
    ADC12_COMMON->CCR = MOTOR_ADC_CLOCK_PCLK_DIV4 | MOTOR_ADC_DUAL_REG_SIMULT;
    ADC345_COMMON->CCR = MOTOR_ADC_CLOCK_PCLK_DIV4 | ADC_CCR_VREFEN;
    ADC1->CFGR = MOTOR_ADC_EXTSEL_TIM1_TRGO2 | MOTOR_ADC_EXTEN_RISING |
                 ADC_CFGR_JQDIS | ADC_CFGR_DMAEN | ADC_CFGR_DMACFG;
    ADC2->CFGR = ADC_CFGR_JQDIS | ADC_CFGR_DMAEN | ADC_CFGR_DMACFG;
    ADC3->CFGR = 0U;
    ADC1->SMPR1 = (MOTOR_ADC_MONITOR_SAMPLE_TIME << ADC_SMPR1_SMP1_Pos) |
                  (MOTOR_ADC_SAMPLE_TIME << ADC_SMPR1_SMP2_Pos) |
                  (MOTOR_ADC_MONITOR_SAMPLE_TIME << ADC_SMPR1_SMP3_Pos);
    ADC1->SMPR2 = (MOTOR_ADC_MONITOR_SAMPLE_TIME << ADC_SMPR2_SMP14_Pos);
    ADC2->SMPR1 = (MOTOR_ADC_SAMPLE_TIME << ADC_SMPR1_SMP3_Pos);
    ADC2->SMPR2 = (MOTOR_ADC_MONITOR_SAMPLE_TIME << ADC_SMPR2_SMP12_Pos) |
                  (MOTOR_ADC_SAMPLE_TIME << ADC_SMPR2_SMP17_Pos);
    ADC3->SMPR2 = (MOTOR_ADC_VREF_SAMPLE_TIME << ADC_SMPR2_SMP18_Pos);
    ADC1->SQR1 = (1UL << ADC_SQR1_L_Pos) | (2UL << ADC_SQR1_SQ1_Pos) |
                 (2UL << ADC_SQR1_SQ2_Pos);
    ADC2->SQR1 = (1UL << ADC_SQR1_L_Pos) | (3UL << ADC_SQR1_SQ1_Pos) |
                 (MOTOR_ADC_W_CHANNEL << ADC_SQR1_SQ2_Pos);
    ADC3->SQR1 = (MOTOR_ADC_VREFINT_CHANNEL << ADC_SQR1_SQ1_Pos);
    ADC1->JSQR = ADC_JSQR_JL_1 |
                 (MOTOR_ADC_12V_CHANNEL << ADC_JSQR_JSQ1_Pos) |
                 (MOTOR_ADC_BUS_CHANNEL << ADC_JSQR_JSQ2_Pos) |
                 (MOTOR_ADC_MOS_NTC_CHANNEL << ADC_JSQR_JSQ3_Pos);
    ADC2->JSQR = ADC_JSQR_JL_1 |
                 (MOTOR_ADC_MOTOR_NTC_CHANNEL << ADC_JSQR_JSQ1_Pos) |
                 (MOTOR_ADC_MOTOR_NTC_CHANNEL << ADC_JSQR_JSQ2_Pos) |
                 (MOTOR_ADC_MOTOR_NTC_CHANNEL << ADC_JSQR_JSQ3_Pos);
    ADC1->IER = ADC_IER_EOSIE | ADC_IER_OVRIE | ADC_IER_JEOSIE |
                ADC_IER_JQOVFIE;
    ADC2->IER = ADC_IER_OVRIE | ADC_IER_JEOSIE | ADC_IER_JQOVFIE;
    ADC3->IER = 0U;

    ADC1->ISR = ADC_ISR_ADRDY | ADC_ISR_EOS | ADC_ISR_EOC |
                ADC_ISR_JEOS | ADC_ISR_JEOC | ADC_ISR_JQOVF;
    ADC2->ISR = ADC_ISR_ADRDY | ADC_ISR_EOS | ADC_ISR_EOC |
                ADC_ISR_JEOS | ADC_ISR_JEOC | ADC_ISR_JQOVF;
    ADC3->ISR = ADC_ISR_ADRDY | ADC_ISR_EOS | ADC_ISR_EOC | ADC_ISR_OVR;
    ADC1->CR |= ADC_CR_ADEN;
    ADC2->CR |= ADC_CR_ADEN;
    ADC3->CR |= ADC_CR_ADEN;
    bool ready = false;
    for (uint32_t count = 0U; count < MOTOR_ADC_INIT_POLL_LIMIT; ++count) {
        if (((ADC1->ISR & ADC_ISR_ADRDY) != 0U) &&
            ((ADC2->ISR & ADC_ISR_ADRDY) != 0U) &&
            ((ADC3->ISR & ADC_ISR_ADRDY) != 0U)) {
            ready = true;
            break;
        }
    }
    if (!ready) {
        return false;
    }
    ADC1->ISR = ADC_ISR_ADRDY;
    ADC2->ISR = ADC_ISR_ADRDY;
    ADC3->ISR = ADC_ISR_ADRDY;
    ADC1->CR |= ADC_CR_ADSTART;
    g_vref_adc_ready = true;

    NVIC_SetPriority(ADC1_2_IRQn, 1U);
    NVIC_ClearPendingIRQ(ADC1_2_IRQn);
    NVIC_EnableIRQ(ADC1_2_IRQn);
    return true;
}

static uint16_t duty_from_sine(int16_t sine, uint16_t modulation_permille)
{
    int32_t center = (int32_t)(MOTOR_PWM_ARR / 2U);
    int32_t amplitude = (center * (int32_t)modulation_permille) / 1000;
    /* TIM1 CHx drives LIN and CHxN drives HIN. A smaller CCR therefore
     * increases high-side duty and raises the physical phase voltage. */
    int32_t duty = center - (amplitude * (int32_t)sine) / 32767;

    if (duty < 1) { duty = 1; }
    if (duty > ((int32_t)MOTOR_PWM_ARR - 1)) {
        duty = (int32_t)MOTOR_PWM_ARR - 1;
    }
    return (uint16_t)duty;
}

static int16_t sine_interpolated_q15(uint16_t angle_u16)
{
    uint8_t index = (uint8_t)(angle_u16 >> 10);
    uint16_t fraction = angle_u16 & 0x03FFU;
    int32_t first = sine_q15[index];
    int32_t second = sine_q15[(uint8_t)(index + 1U) & 0x3FU];
    int32_t interpolation = ((second - first) * fraction) / 1024;
    return (int16_t)(first + interpolation);
}

static uint16_t electrical_angle_for_poles(int32_t raw_angle,
                                          uint16_t zero_angle,
                                          uint8_t pole_pairs)
{
    int32_t relative_angle = raw_angle - (int32_t)zero_angle;
    int32_t electrical_angle = relative_angle * MOTOR_ENCODER_DIRECTION *
                               (int32_t)pole_pairs;
    return (uint16_t)(((uint16_t)electrical_angle & 0x3FFFU) << 2);
}

static uint16_t electrical_angle_from_raw(int32_t raw_angle,
                                          uint16_t zero_angle)
{
    return electrical_angle_for_poles(raw_angle, zero_angle,
                                      g_motor_profile->pole_pairs);
}

static bool electrical_zero_flip_self_test(void)
{
    const uint16_t raw_angle = 1234U;
    const uint16_t zero_angle = 5678U;
    for (uint32_t index = 0U;
         index < sizeof(g_motor_profiles) / sizeof(g_motor_profiles[0]);
         ++index) {
        const motor_profile_t *profile = &g_motor_profiles[index];
        uint16_t flipped_zero = (uint16_t)(
            (zero_angle + profile->half_electrical_counts) & 0x3FFFU);
        uint16_t before = electrical_angle_for_poles(
            raw_angle, zero_angle, profile->pole_pairs);
        uint16_t after = electrical_angle_for_poles(
            raw_angle, flipped_zero, profile->pole_pairs);
        uint16_t delta = (uint16_t)(after - before);
        uint16_t half_turn_error = (delta >= 0x8000U) ?
            (uint16_t)(delta - 0x8000U) :
            (uint16_t)(0x8000U - delta);

        /* An integer encoder count rounds the ideal half-electrical turn. */
        if (half_turn_error > (2U * profile->pole_pairs)) {
            return false;
        }
    }
    return true;
}

static uint16_t electrical_angle_u16_at_cycle(uint32_t target_cycle)
{
    int32_t prediction_cycles = 0;
    if (g_encoder_tracking_valid) {
        /* Use the successful first 0x03 frame's hardware-clock timestamp.
         * Transfer completion and earlier retries are not measurement time. */
        prediction_cycles = (int32_t)(target_cycle -
                                      g_encoder_last_sample_cycle);
    }
    prediction_cycles = clamp_i32(
        prediction_cycles,
        -(int32_t)MOTOR_ENCODER_PREDICTION_MAX_CYCLES,
        (int32_t)MOTOR_ENCODER_PREDICTION_MAX_CYCLES);
    int32_t predicted_delta_counts = encoder_predicted_delta_counts_signed(
        g_encoder_velocity_counts_per_cycle_q24, prediction_cycles);
    int32_t predicted_raw_angle = (int32_t)g_encoder_raw_angle +
                                  predicted_delta_counts;
    return electrical_angle_from_raw(predicted_raw_angle,
                                     g_encoder_zero_angle);
}

static uint16_t electrical_angle_u16(void)
{
    return electrical_angle_u16_at_cycle(TIM2->CNT);
}

static uint16_t duty_from_phase_voltage(int32_t voltage_permille)
{
    int32_t center = (int32_t)(MOTOR_PWM_ARR / 2U);
    int32_t duty = center - (center * voltage_permille) / 1000;

    if (duty < 1) { duty = 1; }
    if (duty > ((int32_t)MOTOR_PWM_ARR - 1)) {
        duty = (int32_t)MOTOR_PWM_ARR - 1;
    }
    return (uint16_t)duty;
}

static void center_phase_voltages(int32_t *voltage_u,
                                  int32_t *voltage_v,
                                  int32_t *voltage_w)
{
    int32_t maximum = *voltage_u;
    int32_t minimum = *voltage_u;
    if (*voltage_v > maximum) { maximum = *voltage_v; }
    if (*voltage_w > maximum) { maximum = *voltage_w; }
    if (*voltage_v < minimum) { minimum = *voltage_v; }
    if (*voltage_w < minimum) { minimum = *voltage_w; }

    /* Min/max common-mode injection preserves line voltage and centers the
     * available PWM range. */
    int32_t common_mode = -divide_round_i32(maximum + minimum, 2);
    *voltage_u += common_mode;
    *voltage_v += common_mode;
    *voltage_w += common_mode;
}

static bool overmodulation_enabled(void)
{
    return g_performance_mode && g_motor_confirmed &&
           g_motor_profile->max_voltage_permille > MOTOR_VOLTAGE_LINEAR_LIMIT_PERMILLE &&
           g_current_pi_limit_permille > MOTOR_VOLTAGE_LINEAR_LIMIT_PERMILLE;
}

static void constrain_phase_voltages_for_current_sampling(
    int32_t *voltage_u,
    int32_t *voltage_v,
    int32_t *voltage_w)
{
    int32_t maximum_uv = *voltage_u, minimum = *voltage_u;
    if (*voltage_v > maximum_uv) { maximum_uv = *voltage_v; }
    if (*voltage_v < minimum) { minimum = *voltage_v; }
    if (*voltage_w < minimum) { minimum = *voltage_w; }
    const int32_t upper = MOTOR_CURRENT_SAMPLE_PHASE_LIMIT_PERMILLE;
    const int32_t lower = -998;
    /* Only U/V are used by control and protection. W is reconstructed;
     * its second-rank diagnostic must never reduce the usable voltage.
     * Find one common scale satisfying the separate UV and W bounds. */
    const int32_t w_upper = 998;
    if (overmodulation_enabled()) {
        /* Shift into the middle of the feasible common-mode interval.
         * If the requested vector exceeds it, clip individual phases.
         * Unlike radial clipping, this changes vector direction slightly:
         * anti-windup must therefore track the actual d/q vector below. */
        int32_t shift_min = lower - minimum;
        int32_t shift_max = upper - maximum_uv;
        if (w_upper - *voltage_w < shift_max) {
            shift_max = w_upper - *voltage_w;
        }
        int32_t shift = divide_round_i32(shift_min + shift_max, 2);
        int32_t requested_u = *voltage_u + shift;
        int32_t requested_v = *voltage_v + shift;
        int32_t requested_w = *voltage_w + shift;
        *voltage_u = clamp_i32(requested_u, lower, upper);
        *voltage_v = clamp_i32(requested_v, lower, upper);
        *voltage_w = clamp_i32(requested_w, lower, w_upper);
        g_sampling_voltage_saturated = *voltage_u != requested_u ||
            *voltage_v != requested_v || *voltage_w != requested_w;
        g_sampling_voltage_scale_q15 = 32768U; /* Not used for this vector. */
        return;
    }
    int32_t uv_span = maximum_uv - minimum;
    int32_t w_span = *voltage_w - minimum;
    int32_t numerator = 1, denominator = 1;
    if (uv_span > upper - lower) {
        numerator = upper - lower;
        denominator = uv_span;
    }
    if (w_span > w_upper - lower &&
        (w_upper - lower) * denominator < numerator * w_span) {
        numerator = w_upper - lower;
        denominator = w_span;
    }
    g_sampling_voltage_scale_q15 = 32768U;
    g_sampling_voltage_saturated = numerator != denominator;
    if (g_sampling_voltage_saturated) {
        g_sampling_voltage_scale_q15 = (uint32_t)(numerator * 32768L / denominator);
        /* Preserve voltage-vector direction at the sampling boundary. */
        *voltage_u = *voltage_u * numerator / denominator;
        *voltage_v = *voltage_v * numerator / denominator;
        *voltage_w = *voltage_w * numerator / denominator;
        maximum_uv = maximum_uv * numerator / denominator;
        minimum = minimum * numerator / denominator;
    }
    int32_t shift = maximum_uv > upper ? upper - maximum_uv : 0;
    if (*voltage_w + shift > w_upper) { shift = w_upper - *voltage_w; }
    if (minimum + shift < lower) { shift = lower - minimum; }
    *voltage_u += shift;
    *voltage_v += shift;
    *voltage_w += shift;
}

static bool phase_voltage_centering_self_test(void)
{
    int32_t voltage_u = 1000;
    int32_t voltage_v = -500;
    int32_t voltage_w = -500;
    center_phase_voltages(&voltage_u, &voltage_v, &voltage_w);
    if ((voltage_u != 750) || (voltage_v != -750) ||
        (voltage_w != -750)) {
        return false;
    }

    voltage_u = -1000;
    voltage_v = 500;
    voltage_w = 500;
    center_phase_voltages(&voltage_u, &voltage_v, &voltage_w);
    if ((voltage_u != -750) || (voltage_v != 750) ||
        (voltage_w != 750)) {
        return false;
    }

    voltage_u = MOTOR_CURRENT_SAMPLE_PHASE_LIMIT_PERMILLE + 30;
    voltage_v = -voltage_u;
    voltage_w = 0;
    constrain_phase_voltages_for_current_sampling(
        &voltage_u, &voltage_v, &voltage_w);
    uint16_t minimum_ccr = duty_from_phase_voltage(voltage_u);
    return (voltage_u == MOTOR_CURRENT_SAMPLE_PHASE_LIMIT_PERMILLE) &&
           (voltage_v == -MOTOR_CURRENT_SAMPLE_PHASE_LIMIT_PERMILLE - 60) &&
           (voltage_w == -30) &&
           (minimum_ccr >= MOTOR_CURRENT_SAMPLE_MIN_CCR_TICKS);
}

static void update_pwm_voltage_dq(uint16_t angle_u16,
                                  int16_t voltage_d_permille,
                                  int16_t voltage_q_permille)
{
    int32_t sine = sine_interpolated_q15(angle_u16);
    int32_t cosine = sine_interpolated_q15(
        (uint16_t)(angle_u16 + 0x4000U));
    int32_t voltage_alpha =
        multiply_q15(voltage_d_permille, sine) +
        multiply_q15(voltage_q_permille, cosine);
    int32_t voltage_beta =
        multiply_q15(voltage_d_permille, cosine) -
        multiply_q15(voltage_q_permille, sine);
    int32_t voltage_u = voltage_alpha;
    int32_t voltage_v = divide_round_i32(
        -voltage_alpha + multiply_q15(voltage_beta, MOTOR_SQRT3_Q15), 2);
    int32_t voltage_w = -voltage_u - voltage_v;
    joint_phase_to_bridge(&voltage_u, &voltage_v, &voltage_w);
    center_phase_voltages(&voltage_u, &voltage_v, &voltage_w);
    constrain_phase_voltages_for_current_sampling(
        &voltage_u, &voltage_v, &voltage_w);

    TIM1->CCR1 = duty_from_phase_voltage(voltage_u);
    TIM1->CCR2 = duty_from_phase_voltage(voltage_v);
    TIM1->CCR3 = duty_from_phase_voltage(voltage_w);
    /* A command must finish before ARR to apply symmetrically around the
     * next zero. Log completion, not just ISR duration (which also includes
     * encoder processing after this write). No control policy changes here. */
    uint32_t write_tick = TIM2->CNT -
        (g_current_hold_cycle - MOTOR_ADC_HOLD_AFTER_ZERO_TICKS);
    g_pwm_write_tick = write_tick < 0xFFFFU ? (uint16_t)write_tick : 0xFFFFU;

    /* Compute this after the time-critical PWM write. Undo common mode and
     * transform the constrained phase vector for independent d/q tracking.
     * Id reference stays zero; this is voltage overmodulation, not weakening. */
    if (overmodulation_enabled()) {
        joint_phase_from_bridge(&voltage_u, &voltage_v, &voltage_w);
        int32_t applied_alpha = divide_round_i32(
            2 * voltage_u - voltage_v - voltage_w, 3);
        int32_t applied_beta = multiply_q15(voltage_v - voltage_w, MOTOR_INV_SQRT3_Q15);
        g_applied_voltage_d_permille = (int16_t)(multiply_q15(applied_alpha, sine) +
                                                multiply_q15(applied_beta, cosine));
        g_applied_voltage_q_permille = (int16_t)(multiply_q15(applied_alpha, cosine) -
                                                multiply_q15(applied_beta, sine));
    } else {
        g_applied_voltage_d_permille = (int16_t)((int32_t)voltage_d_permille *
                                                        (int32_t)g_sampling_voltage_scale_q15 / 32768);
        g_applied_voltage_q_permille = (int16_t)((int32_t)voltage_q_permille *
                                                        (int32_t)g_sampling_voltage_scale_q15 / 32768);
    }
}

static void update_pwm_duty(uint32_t phase, uint16_t modulation_permille)
{
    uint8_t phase_u = (uint8_t)(phase >> 24);
    uint8_t phase_v = (uint8_t)(phase_u + 85U);
    uint8_t phase_w = (uint8_t)(phase_u + 171U);

    int32_t u=duty_from_sine(sine_q15[phase_u >> 2], modulation_permille);
    int32_t v=duty_from_sine(sine_q15[phase_v >> 2], modulation_permille);
    int32_t w=duty_from_sine(sine_q15[phase_w >> 2], modulation_permille);
    joint_phase_to_bridge(&u,&v,&w);
    TIM1->CCR1 = (uint32_t)u;
    TIM1->CCR2 = (uint32_t)v;
    TIM1->CCR3 = (uint32_t)w;
}

static void set_neutral_pwm(void)
{
    g_pwm_write_tick = 0xFFFFU;
    TIM1->CCR1 = MOTOR_PWM_ARR / 2U;
    TIM1->CCR2 = MOTOR_PWM_ARR / 2U;
    TIM1->CCR3 = MOTOR_PWM_ARR / 2U;
}

static void reset_current_pi_state(void)
{
    g_current_d_integrator_q20_permille = 0;
    g_current_q_integrator_q20_permille = 0;
    g_current_q_reference_filtered_q12 = 0;
    g_sampling_voltage_saturated = false;
    g_sampling_voltage_scale_q15 = 32768U;
    g_voltage_d_permille = 0;
    g_voltage_q_permille = 0;
    g_applied_voltage_d_permille = 0;
    g_applied_voltage_q_permille = 0;
    g_voltage_magnitude_permille = 0U;
    g_current_pi_saturated = false;
    g_q_modulation_permille = 0;
}

static void reset_speed_assist_state(void)
{
    /* The host still receives these fields for protocol compatibility. */
    g_speed_kick_active = false;
    g_speed_kick_elapsed_updates = 0U;
    g_speed_kick_exit_qualify_updates = 0U;
    g_speed_rekick_qualify_updates = 0U;
}

static void reset_speed_outer_state(void)
{
    g_position_holding = false;
    g_position_ramp_step = 0U;
    g_current_rise_remainder = g_current_fall_remainder = 0U;
    reset_speed_integrator(0);
    g_speed_current_limit_ma = 0U;
    g_speed_phase_advance_mdeg = 0;
    g_speed_field_command_permille = 0U;
    g_speed_field_modulation_permille = 0U;
    g_speed_current_limited = false;
    g_speed_outer_saturated = false;
    g_current_d_reference_ma = 0;
    g_current_q_reference_ma = 0;
    reset_speed_assist_state();
}

static void reset_current_controller(void)
{
    g_current_d_ma = 0;
    g_current_q_ma = 0;
    g_current_d_reference_ma = 0;
    g_current_q_reference_ma = 0;
    reset_speed_assist_state();
    reset_current_pi_state();
}

static void reset_speed_controller(void)
{
    reset_speed_outer_state();
    reset_current_controller();
    reset_speed_measurement_filter();
}

static void update_current_dq(uint16_t angle_u16)
{
    int32_t current_alpha = clamp_i32(g_current_control_u_ma,
                                      -MOTOR_UE9017_SOFT_CURRENT_LIMIT_MA * 2,
                                      MOTOR_UE9017_SOFT_CURRENT_LIMIT_MA * 2);
    int32_t current_v = clamp_i32(g_current_control_v_ma,
                                  -MOTOR_UE9017_SOFT_CURRENT_LIMIT_MA * 2,
                                  MOTOR_UE9017_SOFT_CURRENT_LIMIT_MA * 2);
    int32_t current_w = -current_alpha - current_v;
    joint_phase_from_bridge(&current_alpha, &current_v, &current_w);
    int32_t current_beta = multiply_q15(
        current_alpha + (2 * current_v), MOTOR_INV_SQRT3_Q15);
    int32_t sine = sine_interpolated_q15(angle_u16);
    int32_t cosine = sine_interpolated_q15(
        (uint16_t)(angle_u16 + 0x4000U));

    g_current_d_ma = multiply_q15(current_alpha, sine) +
                     multiply_q15(current_beta, cosine);
    g_current_q_ma = multiply_q15(current_alpha, cosine) -
                     multiply_q15(current_beta, sine);
}

static bool limit_current_voltage(int32_t d_command, int32_t q_command,
                                  int16_t *d_out, int16_t *q_out,
                                  uint16_t *magnitude_out)
{
    /* Preserve d-axis regulation when q reaches the voltage ceiling. A common
     * freeze of both integrators let positive Id persist at maximum speed. */
    int32_t limit = g_current_pi_limit_permille;
    int32_t d = clamp_i32(d_command, -limit, limit);
    int32_t q_limit = integer_sqrt_u32((uint32_t)(limit * limit - d * d));
    int32_t q = clamp_i32(q_command, -q_limit, q_limit);
    *d_out = (int16_t)d;
    *q_out = (int16_t)q;
    *magnitude_out = integer_sqrt_u32((uint32_t)(d * d + q * q));
    return d != d_command || q != q_command;
}

static int32_t current_integrator_bounded(int64_t value)
{
    int64_t limit = (int64_t)g_current_pi_limit_permille * (1LL << 20);
    if (value > limit) { value = limit; }
    if (value < -limit) { value = -limit; }
    return (int32_t)value;
}

static void update_current_controller(uint16_t measurement_angle_u16,
                                      uint16_t output_angle_u16)
{
    (void)output_angle_u16;
    g_measurement_angle_u16 = measurement_angle_u16;
    update_current_dq(measurement_angle_u16);
    /* Position references already have a physical current slew limit. The 1.6 ms
     * speed-mode filter delayed counter-torque after the braking decision;
     * use 0.2 ms here while retaining the inner PI and current limits. */
    int32_t reference_filter_divisor =
        fast_outer_mode() ? 4 : 32;
    /* int64: the step of a full reversal does not fit int32 at every ceiling. */
    g_current_q_reference_filtered_q12 += (int32_t)(
        (((int64_t)g_current_q_reference_ma * 4096) - g_current_q_reference_filtered_q12) /
        reference_filter_divisor);
    int32_t error_d = g_current_d_reference_ma - g_current_d_ma;
    int32_t error_q = g_current_q_reference_filtered_q12 / 4096 - g_current_q_ma;
    int32_t kp = g_current_kp_q20_permille_per_ma;
    int32_t ki = g_current_ki_q20_permille_per_ma_sample;
    /* Commissioning candidate: 600 Hz inner current bandwidth in position
     * mode, using the same R/L-derived ratio and bus normalization. */
    if (fast_outer_mode()) { kp *= 2; ki *= 2; }
    int32_t integral_d = current_integrator_bounded(
        (int64_t)g_current_d_integrator_q20_permille + (int64_t)error_d * ki);
    int32_t integral_q = current_integrator_bounded(
        (int64_t)g_current_q_integrator_q20_permille + (int64_t)error_q * ki);
    int64_t command_d_q20 = (int64_t)error_d * kp + integral_d;
    int64_t command_q_q20 = (int64_t)error_q * kp + integral_q;
    int16_t d, q;
    uint16_t magnitude;
    bool saturated = limit_current_voltage(q20_i64_to_i32(command_d_q20),
        q20_i64_to_i32(command_q_q20), &d, &q, &magnitude);
    update_pwm_voltage_dq(output_angle_u16, d, q);
    /* Track the actually available voltage after BOTH vector and sampling
     * limits, independently on each axis.
     * Do not feed normal integer voltage rounding back into the integrator. */
    bool clipped = saturated || g_sampling_voltage_saturated;
    if (clipped) {
        int64_t applied_d_q20 = (int64_t)d * g_sampling_voltage_scale_q15 * 32;
        int64_t applied_q_q20 = (int64_t)q * g_sampling_voltage_scale_q15 * 32;
        if (overmodulation_enabled()) {
            applied_d_q20 = (int64_t)g_applied_voltage_d_permille * (1LL << 20);
            applied_q_q20 = (int64_t)g_applied_voltage_q_permille * (1LL << 20);
        }
        int64_t d_tracking = (applied_d_q20 - command_d_q20) / 16;
        int64_t q_tracking = (applied_q_q20 - command_q_q20) / 16;
        if (overmodulation_enabled()) {
            /* Intentional phase clipping needs a slower tracking term to
             * enter overmodulation. Fast 0.8 ms hardware-voltage tracking
             * also biases Id: the mean clipping loss cancels its integral
             * correction even while d has voltage headroom. Keep the hard
             * requested-vector limit at 0.8 ms on both axes, and track
             * intentional phase clipping at 6.4 ms. Current PI gains,
             * references and protection are unchanged. */
            int64_t limited_d_q20 = (int64_t)d * (1LL << 20);
            int64_t limited_q_q20 = (int64_t)q * (1LL << 20);
            d_tracking = (limited_d_q20 - command_d_q20) / 16 +
                         (applied_d_q20 - limited_d_q20) / 128;
            q_tracking = (limited_q_q20 - command_q_q20) / 16 +
                         (applied_q_q20 - limited_q_q20) / 128;
        }
        integral_d = current_integrator_bounded((int64_t)integral_d + d_tracking);
        integral_q = current_integrator_bounded((int64_t)integral_q + q_tracking);
    }
    g_current_d_integrator_q20_permille = integral_d;
    g_current_q_integrator_q20_permille = integral_q;
    g_voltage_d_permille = d;
    g_voltage_q_permille = q;
    g_voltage_magnitude_permille = magnitude;
    g_q_modulation_permille = q;
    g_current_pi_saturated = clipped;
    if (g_control_mode == MOTOR_MODE_SPEED_CLOSED_LOOP ||
        g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP) {
        g_speed_current_limited = g_speed_outer_saturated || clipped;
    }
}

static void run_foc_timing_self_test(void)
{
    uint32_t primask = critical_enter();
    g_current_control_u_ma = MOTOR_SOFT_CURRENT_LIMIT_MA * 2;
    g_current_control_v_ma = -MOTOR_SOFT_CURRENT_LIMIT_MA * 2;
    g_current_d_reference_ma = 0;
    g_current_q_reference_ma = 1000;

    uint32_t cycles_start = TIM2->CNT;
    update_current_controller(0x1234U, 0x1234U);
    g_foc_self_test_cycles = TIM2->CNT - cycles_start;

    g_current_control_u_ma = 0;
    g_current_control_v_ma = 0;
    reset_current_controller();
    set_neutral_pwm();
    critical_exit(primask);
}

static void trip_from_irq(uint32_t fault)
{
    uint32_t primask = critical_enter();
    /* A hanging arm must not fall: every fault except a hardware break or an
     * overcurrent keeps the bridge braking (encoder, ADC or bus: static short). */
    bool arm_soft = (g_control_mode == MOTOR_MODE_ARM || g_arm_brake) &&
        !(fault & (MOTOR_FAULT_BREAK | MOTOR_FAULT_OVERCURRENT)) &&
        !(g_fault_flags & (MOTOR_FAULT_BREAK | MOTOR_FAULT_OVERCURRENT));
    bool arm_static = (fault & (MOTOR_FAULT_ENCODER | MOTOR_FAULT_ADC | MOTOR_FAULT_POWER |
        MOTOR_FAULT_CPU)) != 0U || g_arm_brake_static;
    if (arm_soft && !g_arm_brake) { arm_brake_begin(arm_static); }
    else if (arm_soft) { g_arm_brake_static = arm_static; }
    else if (g_arm_brake || g_control_mode == MOTOR_MODE_ARM) {
        joint_arm_leave(&g_arm, true);
        g_arm_brake = false;
        joint_arm_brake_end(&g_arm);
    }
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    /* Keep the first event before stopping the loops clears their references. */
    if (!g_fault_flags && fault) {
        g_fault_snapshot.faults = fault;
        g_fault_snapshot.mode = g_control_mode;
        g_fault_snapshot.speed_mrpm = g_speed_mrpm;
        g_fault_snapshot.target_mrpm = g_ramped_target_speed_mrpm;
        g_fault_snapshot.iq_ma = g_current_q_ma;
        g_fault_snapshot.iq_reference_ma = g_current_q_reference_ma;
        g_fault_snapshot.u_ma = (fault & MOTOR_FAULT_OVERCURRENT) ? g_overcurrent_trip_u_ma : g_current_u_ma;
        g_fault_snapshot.v_ma = (fault & MOTOR_FAULT_OVERCURRENT) ? g_overcurrent_trip_v_ma : g_current_v_ma;
        g_fault_snapshot.w_ma = (fault & MOTOR_FAULT_OVERCURRENT) ? g_overcurrent_trip_w_ma : g_current_w_ma;
        g_fault_snapshot.bus_mv = g_bus_mv;
        g_fault_snapshot.vd_permille = g_voltage_d_permille;
        g_fault_snapshot.vq_permille = g_voltage_q_permille;
        g_fault_snapshot.encoder_angle = g_encoder_raw_angle;
        g_fault_snapshot.encoder_zero = g_encoder_zero_angle;
        g_fault_snapshot.electrical_angle = electrical_angle_u16();
        g_fault_snapshot.position_counts = g_position_counts;
    }
    g_fault_flags |= fault;
    g_calibration_verified = false;
    g_enable_request = false;
    g_control_mode = MOTOR_MODE_DISABLED;
    g_direction_probe_current_ma = 0;
    g_open_loop_current_d_ramped_ma = 0;
    g_open_loop_current_ramp_divider = 0U;
    g_current_trip_samples = 0U;
    g_current_trip_blanking_samples = 0U;
    reset_speed_controller();
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    critical_exit(primask);
}

static void trip_adc_from_irq(uint32_t adc_error)
{
    g_adc_error_flags |= adc_error;
    trip_from_irq(MOTOR_FAULT_ADC);
}

static void reset_current_filter_history(void)
{
    g_current_u_ma = 0;
    g_current_v_ma = 0;
    g_current_w_ma = 0;
    g_current_control_u_ma = 0;
    g_current_control_v_ma = 0;
    g_current_u_delta_history[0] = 0;
    g_current_u_delta_history[1] = 0;
    g_current_u_delta_history[2] = 0;
    g_current_u_delta_history[3] = 0;
    g_current_u_delta_history[4] = 0;
    g_current_v_delta_history[0] = 0;
    g_current_v_delta_history[1] = 0;
    g_current_v_delta_history[2] = 0;
    g_current_v_delta_history[3] = 0;
    g_current_v_delta_history[4] = 0;
    g_current_history_index = 0U;
    g_current_history_count = 0U;
}

static void clear_overcurrent_trip_snapshot(void)
{
    g_overcurrent_trip_u_ma = 0;
    g_overcurrent_trip_v_ma = 0;
    g_overcurrent_trip_w_ma = 0;
    g_overcurrent_trip_adc_u = 0U;
    g_overcurrent_trip_adc_v = 0U;
    g_overcurrent_trip_phase_mask = 0U;
    g_overcurrent_trip_qualifier_samples = 0U;
    g_overcurrent_trip_sequence = 0U;
    g_overcurrent_trip_speed_mrpm = 0;
    g_overcurrent_trip_current_q_reference_ma = 0;
    g_overcurrent_trip_voltage_magnitude_permille = 0U;
    g_overcurrent_trip_bus_mv = 0U;
    g_overcurrent_trip_gain_bus_mv = 0U;
    g_overcurrent_trip_electrical_angle_u16 = 0U;
    g_overcurrent_trip_pwm_ccr1 = 0U;
    g_overcurrent_trip_pwm_ccr2 = 0U;
    g_overcurrent_trip_pwm_ccr3 = 0U;
    g_overcurrent_trip_encoder_gap_us = 0U;
    g_overcurrent_trip_encoder_age_us = 0U;
    g_overcurrent_trip_encoder_reject_count = 0U;
}

static void reset_current_offset_calibration(void)
{
    g_current_offsets_ready = false;
    g_adc_u_offset = 0U;
    g_adc_v_offset = 0U;
    g_adc_u_run_offset = 0U;
    g_adc_v_run_offset = 0U;
    g_pwm_on_u_offset_sum = 0U;
    g_pwm_on_v_offset_sum = 0U;
    g_pwm_on_u_offset_sum_squares = 0U;
    g_pwm_on_v_offset_sum_squares = 0U;
    g_pwm_on_u_offset_min = 0xFFFFU;
    g_pwm_on_u_offset_max = 0U;
    g_pwm_on_v_offset_min = 0xFFFFU;
    g_pwm_on_v_offset_max = 0U;
    g_pwm_on_offset_samples = 0U;
    g_pwm_on_u_span_mv = 0U;
    g_pwm_on_v_span_mv = 0U;
    g_pwm_on_u_rms_counts = 0U;
    g_pwm_on_v_rms_counts = 0U;
    g_pwm_on_u_shift_mv = 0U;
    g_pwm_on_v_shift_mv = 0U;
    g_adc_u_offset_sum = 0U;
    g_adc_v_offset_sum = 0U;
    g_adc_u_offset_sum_squares = 0U;
    g_adc_v_offset_sum_squares = 0U;
    g_adc_offset_samples = 0U;
    g_adc_u_offset_min = 0xFFFFU;
    g_adc_u_offset_max = 0U;
    g_adc_v_offset_min = 0xFFFFU;
    g_adc_v_offset_max = 0U;
    reset_dual_adc_median5(g_adc_u_offset_history,
                           g_adc_v_offset_history,
                           &g_adc_offset_history_index,
                           &g_adc_offset_history_count);
    g_zero_u_span_mv = 0U;
    g_zero_v_span_mv = 0U;
    g_zero_u_rms_counts = 0U;
    g_zero_v_rms_counts = 0U;
    g_adc_offset_drift_samples = 0U;
    reset_current_filter_history();
    g_current_trip_samples = 0U;
    g_adc_windows[g_adc_window_active_index].overcurrent_qualifier_peak = 0U;
    g_current_trip_blanking_samples = 0U;
}

static void update_current_offsets(uint16_t raw_u, uint16_t raw_v)
{
    /* Idle offsets only with no current in the shunts: never while the arm
     * brake drives or shorts the bridge. */
    if (bridge_active()) {
        return;
    }

    uint16_t filtered_u;
    uint16_t filtered_v;
    if (!filter_dual_adc_median5(g_adc_u_offset_history,
                                 g_adc_v_offset_history,
                                 &g_adc_offset_history_index,
                                 &g_adc_offset_history_count,
                                 raw_u,
                                 raw_v,
                                 &filtered_u,
                                 &filtered_v)) {
        return;
    }
    raw_u = filtered_u;
    raw_v = filtered_v;

    if (g_current_offsets_ready) {
        uint16_t vdda_mv = g_vdda_mv;
        uint16_t raw_u_mv = adc_code_to_mv(raw_u, vdda_mv);
        uint16_t raw_v_mv = adc_code_to_mv(raw_v, vdda_mv);
        uint16_t offset_u_mv = adc_code_to_mv(g_adc_u_offset, vdda_mv);
        uint16_t offset_v_mv = adc_code_to_mv(g_adc_v_offset, vdda_mv);
        uint16_t u_drift_mv = (raw_u_mv > offset_u_mv) ?
            (uint16_t)(raw_u_mv - offset_u_mv) :
            (uint16_t)(offset_u_mv - raw_u_mv);
        uint16_t v_drift_mv = (raw_v_mv > offset_v_mv) ?
            (uint16_t)(raw_v_mv - offset_v_mv) :
            (uint16_t)(offset_v_mv - raw_v_mv);

        if ((u_drift_mv > MOTOR_ADC_OFFSET_RECALIBRATE_MV) ||
            (v_drift_mv > MOTOR_ADC_OFFSET_RECALIBRATE_MV)) {
            if (++g_adc_offset_drift_samples >=
                MOTOR_ADC_OFFSET_DRIFT_SAMPLES) {
                ++g_offset_recalibration_count;
                reset_current_offset_calibration();
            }
        } else {
            g_adc_offset_drift_samples = 0U;
        }
        return;
    }

    if (!g_vdda_valid || !g_vref_stable) {
        return;
    }

    uint16_t vdda_mv = g_vdda_mv;
    uint16_t raw_u_mv = adc_code_to_mv(raw_u, vdda_mv);
    uint16_t raw_v_mv = adc_code_to_mv(raw_v, vdda_mv);
    uint16_t raw_difference_mv = (raw_u_mv > raw_v_mv) ?
        (uint16_t)(raw_u_mv - raw_v_mv) :
        (uint16_t)(raw_v_mv - raw_u_mv);

    if ((raw_u_mv < MOTOR_ADC_OFFSET_MIN_MV) ||
        (raw_u_mv > MOTOR_ADC_OFFSET_MAX_MV) ||
        (raw_v_mv < MOTOR_ADC_OFFSET_MIN_MV) ||
        (raw_v_mv > MOTOR_ADC_OFFSET_MAX_MV) ||
        (raw_difference_mv > MOTOR_ADC_OFFSET_MAX_DIFFERENCE_MV)) {
        g_adc_error_flags |= MOTOR_ADC_ERROR_OFFSET;
        reset_current_offset_calibration();
        return;
    }
    g_adc_error_flags &= ~MOTOR_ADC_ERROR_OFFSET;

    g_adc_u_offset_sum += raw_u;
    g_adc_v_offset_sum += raw_v;
    g_adc_u_offset_sum_squares += (uint32_t)raw_u * raw_u;
    g_adc_v_offset_sum_squares += (uint32_t)raw_v * raw_v;
    if (raw_u < g_adc_u_offset_min) { g_adc_u_offset_min = raw_u; }
    if (raw_u > g_adc_u_offset_max) { g_adc_u_offset_max = raw_u; }
    if (raw_v < g_adc_v_offset_min) { g_adc_v_offset_min = raw_v; }
    if (raw_v > g_adc_v_offset_max) { g_adc_v_offset_max = raw_v; }
    ++g_adc_offset_samples;
    if (g_adc_offset_samples >= MOTOR_ADC_OFFSET_SAMPLES) {
        g_adc_u_offset = (uint16_t)(g_adc_u_offset_sum >>
                                    MOTOR_ADC_OFFSET_SAMPLE_SHIFT);
        g_adc_v_offset = (uint16_t)(g_adc_v_offset_sum >>
                                    MOTOR_ADC_OFFSET_SAMPLE_SHIFT);
        uint16_t u_offset_mv = adc_code_to_mv(g_adc_u_offset, vdda_mv);
        uint16_t v_offset_mv = adc_code_to_mv(g_adc_v_offset, vdda_mv);
        uint16_t offset_difference_mv =
            (u_offset_mv > v_offset_mv) ?
            (uint16_t)(u_offset_mv - v_offset_mv) :
            (uint16_t)(v_offset_mv - u_offset_mv);
        uint16_t u_span_mv = adc_code_to_mv(
            (uint16_t)(g_adc_u_offset_max - g_adc_u_offset_min), vdda_mv);
        uint16_t v_span_mv = adc_code_to_mv(
            (uint16_t)(g_adc_v_offset_max - g_adc_v_offset_min), vdda_mv);
        uint64_t u_squared_error_sum = g_adc_u_offset_sum_squares +
            ((uint64_t)MOTOR_ADC_OFFSET_SAMPLES * g_adc_u_offset *
             g_adc_u_offset) -
            (2ULL * g_adc_u_offset * g_adc_u_offset_sum);
        uint64_t v_squared_error_sum = g_adc_v_offset_sum_squares +
            ((uint64_t)MOTOR_ADC_OFFSET_SAMPLES * g_adc_v_offset *
             g_adc_v_offset) -
            (2ULL * g_adc_v_offset * g_adc_v_offset_sum);
        uint16_t u_rms_counts = integer_sqrt_u32((uint32_t)(
            u_squared_error_sum >> MOTOR_ADC_OFFSET_SAMPLE_SHIFT));
        uint16_t v_rms_counts = integer_sqrt_u32((uint32_t)(
            v_squared_error_sum >> MOTOR_ADC_OFFSET_SAMPLE_SHIFT));
        g_zero_u_span_mv = u_span_mv;
        g_zero_v_span_mv = v_span_mv;
        g_zero_u_rms_counts = u_rms_counts;
        g_zero_v_rms_counts = v_rms_counts;

        if (!g_vdda_valid || !g_vref_stable ||
            (u_offset_mv < MOTOR_ADC_OFFSET_MIN_MV) ||
            (u_offset_mv > MOTOR_ADC_OFFSET_MAX_MV) ||
            (v_offset_mv < MOTOR_ADC_OFFSET_MIN_MV) ||
            (v_offset_mv > MOTOR_ADC_OFFSET_MAX_MV) ||
            (offset_difference_mv > MOTOR_ADC_OFFSET_MAX_DIFFERENCE_MV)) {
            g_adc_error_flags |= MOTOR_ADC_ERROR_OFFSET;
            ++g_zero_test_failures;
            reset_current_offset_calibration();
            g_zero_u_span_mv = u_span_mv;
            g_zero_v_span_mv = v_span_mv;
            g_zero_u_rms_counts = u_rms_counts;
            g_zero_v_rms_counts = v_rms_counts;
        } else if ((u_span_mv > MOTOR_ADC_ZERO_MAX_SPAN_MV) ||
                   (v_span_mv > MOTOR_ADC_ZERO_MAX_SPAN_MV) ||
                   (u_rms_counts > MOTOR_ADC_ZERO_MAX_RMS_COUNTS) ||
                   (v_rms_counts > MOTOR_ADC_ZERO_MAX_RMS_COUNTS)) {
            g_adc_error_flags |= MOTOR_ADC_ERROR_ZERO_NOISE;
            ++g_zero_test_failures;
            reset_current_offset_calibration();
            g_zero_u_span_mv = u_span_mv;
            g_zero_v_span_mv = v_span_mv;
            g_zero_u_rms_counts = u_rms_counts;
            g_zero_v_rms_counts = v_rms_counts;
        } else {
            g_adc_error_flags &= ~(MOTOR_ADC_ERROR_OFFSET |
                                   MOTOR_ADC_ERROR_ZERO_NOISE);
            g_adc_u_run_offset = g_adc_u_offset;
            g_adc_v_run_offset = g_adc_v_offset;
            g_current_offsets_ready = true;
        }
    }
}

static void update_current_measurement(
    uint16_t raw_u,
    uint16_t raw_v,
    volatile motor_adc_window_accumulator_t *window)
{
    if (!g_current_offsets_ready) {
        g_current_u_ma = 0;
        g_current_v_ma = 0;
        g_current_w_ma = 0;
        g_current_control_u_ma = 0;
        g_current_control_v_ma = 0;
        return;
    }

    if (g_enable_request &&
        (g_current_trip_blanking_samples >
         MOTOR_CURRENT_FILTER_PRIME_SAMPLES)) {
        uint8_t remaining = g_current_trip_blanking_samples;
        uint16_t filtered_u;
        uint16_t filtered_v;
        bool filtered_ready = filter_dual_adc_median5(
            g_pwm_zero_u_history,
            g_pwm_zero_v_history,
            &g_pwm_zero_history_index,
            &g_pwm_zero_history_count,
            raw_u,
            raw_v,
            &filtered_u,
            &filtered_v);
        if (remaining <= (MOTOR_PWM_ON_OFFSET_SAMPLES +
                          MOTOR_CURRENT_FILTER_PRIME_SAMPLES) &&
            filtered_ready) {
            g_pwm_on_u_offset_sum += filtered_u;
            g_pwm_on_v_offset_sum += filtered_v;
            g_pwm_on_u_offset_sum_squares =
                g_pwm_on_u_offset_sum_squares +
                (uint32_t)filtered_u * filtered_u;
            g_pwm_on_v_offset_sum_squares =
                g_pwm_on_v_offset_sum_squares +
                (uint32_t)filtered_v * filtered_v;
            if (filtered_u < g_pwm_on_u_offset_min) {
                g_pwm_on_u_offset_min = filtered_u;
            }
            if (filtered_u > g_pwm_on_u_offset_max) {
                g_pwm_on_u_offset_max = filtered_u;
            }
            if (filtered_v < g_pwm_on_v_offset_min) {
                g_pwm_on_v_offset_min = filtered_v;
            }
            if (filtered_v > g_pwm_on_v_offset_max) {
                g_pwm_on_v_offset_max = filtered_v;
            }
            ++g_pwm_on_offset_samples;
        }
        --g_current_trip_blanking_samples;
        if (g_current_trip_blanking_samples ==
            MOTOR_CURRENT_FILTER_PRIME_SAMPLES) {
            if (g_pwm_on_offset_samples != MOTOR_PWM_ON_OFFSET_SAMPLES) {
                g_adc_error_flags |= MOTOR_ADC_ERROR_RUN_ZERO;
                trip_adc_from_irq(MOTOR_ADC_ERROR_RUN_ZERO);
                return;
            }

            uint16_t run_u_offset = (uint16_t)(
                    (g_pwm_on_u_offset_sum +
                     (MOTOR_PWM_ON_OFFSET_SAMPLES / 2U)) /
                    MOTOR_PWM_ON_OFFSET_SAMPLES);
            uint16_t run_v_offset = (uint16_t)(
                    (g_pwm_on_v_offset_sum +
                     (MOTOR_PWM_ON_OFFSET_SAMPLES / 2U)) /
                    MOTOR_PWM_ON_OFFSET_SAMPLES);
            uint16_t vdda_mv = g_vdda_mv;
            uint64_t u_squared_error_sum =
                g_pwm_on_u_offset_sum_squares +
                ((uint64_t)MOTOR_PWM_ON_OFFSET_SAMPLES * run_u_offset *
                 run_u_offset) -
                (2ULL * run_u_offset * g_pwm_on_u_offset_sum);
            uint64_t v_squared_error_sum =
                g_pwm_on_v_offset_sum_squares +
                ((uint64_t)MOTOR_PWM_ON_OFFSET_SAMPLES * run_v_offset *
                 run_v_offset) -
                (2ULL * run_v_offset * g_pwm_on_v_offset_sum);
            uint16_t u_span_mv = adc_code_to_mv(
                (uint16_t)(g_pwm_on_u_offset_max -
                           g_pwm_on_u_offset_min), vdda_mv);
            uint16_t v_span_mv = adc_code_to_mv(
                (uint16_t)(g_pwm_on_v_offset_max -
                           g_pwm_on_v_offset_min), vdda_mv);
            uint16_t u_rms_counts = integer_sqrt_u32((uint32_t)(
                u_squared_error_sum / MOTOR_PWM_ON_OFFSET_SAMPLES));
            uint16_t v_rms_counts = integer_sqrt_u32((uint32_t)(
                v_squared_error_sum / MOTOR_PWM_ON_OFFSET_SAMPLES));
            uint16_t u_shift_counts = (run_u_offset > g_adc_u_offset) ?
                (uint16_t)(run_u_offset - g_adc_u_offset) :
                (uint16_t)(g_adc_u_offset - run_u_offset);
            uint16_t v_shift_counts = (run_v_offset > g_adc_v_offset) ?
                (uint16_t)(run_v_offset - g_adc_v_offset) :
                (uint16_t)(g_adc_v_offset - run_v_offset);
            uint16_t run_difference_counts =
                (run_u_offset > run_v_offset) ?
                (uint16_t)(run_u_offset - run_v_offset) :
                (uint16_t)(run_v_offset - run_u_offset);
            uint16_t u_shift_mv = adc_code_to_mv(u_shift_counts, vdda_mv);
            uint16_t v_shift_mv = adc_code_to_mv(v_shift_counts, vdda_mv);
            uint16_t run_difference_mv = adc_code_to_mv(
                run_difference_counts, vdda_mv);

            g_pwm_on_u_span_mv = u_span_mv;
            g_pwm_on_v_span_mv = v_span_mv;
            g_pwm_on_u_rms_counts = u_rms_counts;
            g_pwm_on_v_rms_counts = v_rms_counts;
            g_pwm_on_u_shift_mv = u_shift_mv;
            g_pwm_on_v_shift_mv = v_shift_mv;

            if (!g_vdda_valid || !g_vref_stable ||
                (u_span_mv > MOTOR_PWM_ON_OFFSET_MAX_SPAN_MV) ||
                (v_span_mv > MOTOR_PWM_ON_OFFSET_MAX_SPAN_MV) ||
                (u_rms_counts > MOTOR_PWM_ON_OFFSET_MAX_RMS_COUNTS) ||
                (v_rms_counts > MOTOR_PWM_ON_OFFSET_MAX_RMS_COUNTS) ||
                (u_shift_mv > MOTOR_PWM_ON_OFFSET_MAX_SHIFT_MV) ||
                (v_shift_mv > MOTOR_PWM_ON_OFFSET_MAX_SHIFT_MV) ||
                (run_difference_mv >
                 MOTOR_PWM_ON_OFFSET_MAX_DIFFERENCE_MV)) {
                g_adc_error_flags |= MOTOR_ADC_ERROR_RUN_ZERO;
                trip_adc_from_irq(MOTOR_ADC_ERROR_RUN_ZERO);
                return;
            }

            g_adc_error_flags &= ~MOTOR_ADC_ERROR_RUN_ZERO;
            g_adc_u_run_offset = run_u_offset;
            g_adc_v_run_offset = run_v_offset;
            reset_current_filter_history();
        }
        g_current_u_ma = 0;
        g_current_v_ma = 0;
        g_current_w_ma = 0;
        g_current_control_u_ma = 0;
        g_current_control_v_ma = 0;
        g_current_trip_samples = 0U;
        return;
    }

    /* Each shunt is below its low-side MOSFET. An ADC increase means current
     * flows from the motor terminal down to ground, opposite to the FOC
     * convention of positive current flowing from inverter to motor. */
    uint16_t u_offset = bridge_active() ?
        g_adc_u_run_offset : g_adc_u_offset;
    uint16_t v_offset = bridge_active() ?
        g_adc_v_run_offset : g_adc_v_offset;
    int16_t raw_u_delta = (int16_t)((int32_t)u_offset - raw_u);
    int16_t raw_v_delta = (int16_t)((int32_t)v_offset - raw_v);
    int32_t raw_current_u_ma = adc_delta_to_ma(raw_u_delta);
    int32_t raw_current_v_ma = adc_delta_to_ma(raw_v_delta);
    int32_t raw_current_w_ma = -raw_current_u_ma - raw_current_v_ma;

    uint8_t latest_index = g_current_history_index;
    g_current_u_delta_history[latest_index] = raw_u_delta;
    g_current_v_delta_history[latest_index] = raw_v_delta;
    g_current_history_index = (uint8_t)((latest_index + 1U) % 5U);
    if (g_current_history_count < 5U) {
        ++g_current_history_count;
    }

    int32_t control_current_u_ma = raw_current_u_ma;
    int32_t control_current_v_ma = raw_current_v_ma;
    if (g_current_history_count >= 3U) {
        uint8_t previous_index = (uint8_t)((latest_index + 4U) % 5U);
        uint8_t third_index = (uint8_t)((latest_index + 3U) % 5U);
        control_current_u_ma = adc_delta_to_ma(median3_i16(
            g_current_u_delta_history[latest_index],
            g_current_u_delta_history[previous_index],
            g_current_u_delta_history[third_index]));
        control_current_v_ma = adc_delta_to_ma(median3_i16(
            g_current_v_delta_history[latest_index],
            g_current_v_delta_history[previous_index],
            g_current_v_delta_history[third_index]));
    }

    int32_t protection_current_u_ma;
    int32_t protection_current_v_ma;
    if (g_current_history_count < 3U) {
        protection_current_u_ma = raw_current_u_ma;
        protection_current_v_ma = raw_current_v_ma;
        g_current_u_ma = raw_current_u_ma;
        g_current_v_ma = raw_current_v_ma;
    } else if (g_current_history_count < 5U) {
        protection_current_u_ma = control_current_u_ma;
        protection_current_v_ma = control_current_v_ma;
        g_current_u_ma = raw_current_u_ma;
        g_current_v_ma = raw_current_v_ma;
    } else {
        g_current_u_ma = adc_delta_to_ma(median5_i16(
            g_current_u_delta_history));
        g_current_v_ma = adc_delta_to_ma(median5_i16(
            g_current_v_delta_history));
        protection_current_u_ma = g_current_u_ma;
        protection_current_v_ma = g_current_v_ma;
    }
    g_current_w_ma = -g_current_u_ma - g_current_v_ma;
    /* Three samples retain single-spike rejection while halving the current
     * loop's measurement delay. Protection and telemetry keep the quieter
     * five-sample median once the history is full. */
    g_current_control_u_ma = control_current_u_ma;
    g_current_control_v_ma = control_current_v_ma;

    uint32_t peak_ma = (uint32_t)absolute_i32(g_current_u_ma);
    uint32_t v_absolute_ma = (uint32_t)absolute_i32(g_current_v_ma);
    uint32_t w_absolute_ma = (uint32_t)absolute_i32(g_current_w_ma);
    if (v_absolute_ma > peak_ma) { peak_ma = v_absolute_ma; }
    if (w_absolute_ma > peak_ma) { peak_ma = w_absolute_ma; }
    window->current_abs_sum_ma += peak_ma;
    if (peak_ma > window->current_peak_ma) {
        window->current_peak_ma = peak_ma;
    }

    uint32_t raw_peak_ma = (uint32_t)absolute_i32(raw_current_u_ma);
    uint32_t raw_v_absolute_ma = (uint32_t)absolute_i32(raw_current_v_ma);
    uint32_t raw_w_absolute_ma = (uint32_t)absolute_i32(raw_current_w_ma);
    if (raw_v_absolute_ma > raw_peak_ma) { raw_peak_ma = raw_v_absolute_ma; }
    if (raw_w_absolute_ma > raw_peak_ma) { raw_peak_ma = raw_w_absolute_ma; }
    if (raw_peak_ma > window->current_raw_peak_ma) {
        window->current_raw_peak_ma = raw_peak_ma;
    }

    int32_t protection_current_w_ma = -protection_current_u_ma -
                                      protection_current_v_ma;
    uint32_t control_peak_ma =
        (uint32_t)absolute_i32(protection_current_u_ma);
    uint32_t control_v_absolute_ma =
        (uint32_t)absolute_i32(protection_current_v_ma);
    uint32_t control_w_absolute_ma =
        (uint32_t)absolute_i32(protection_current_w_ma);
    if (control_v_absolute_ma > control_peak_ma) {
        control_peak_ma = control_v_absolute_ma;
    }
    if (control_w_absolute_ma > control_peak_ma) {
        control_peak_ma = control_w_absolute_ma;
    }
    if (control_peak_ma > window->current_control_peak_ma) {
        window->current_control_peak_ma = control_peak_ma;
    }
    bool ue9017 = motor_type_is_ue9017(g_motor_profile->type);
    uint32_t current_limit_ma;
    switch (g_control_mode) {
    case MOTOR_MODE_OPEN_LOOP_CURRENT:
        current_limit_ma = MOTOR_STARTUP_SOFT_CURRENT_LIMIT_MA;
        break;
    case MOTOR_MODE_SPEED_CLOSED_LOOP:
    case MOTOR_MODE_POSITION_CLOSED_LOOP:
    case MOTOR_MODE_ARM:
    case MOTOR_MODE_IF_SPEED:
        /* Current-regulated up to the motor's ceiling. */
        current_limit_ma = ue9017 ? MOTOR_UE9017_SOFT_CURRENT_LIMIT_MA : MOTOR_SOFT_CURRENT_LIMIT_MA;
        break;
    default:
        current_limit_ma = ue9017 ? MOTOR_UE9017_AUX_SOFT_CURRENT_LIMIT_MA : MOTOR_AUX_SOFT_CURRENT_LIMIT_MA;
        break;
    }

    if (!bridge_active()) {
        g_current_trip_samples = 0U;
        g_current_trip_blanking_samples = 0U;
    } else if (g_current_trip_blanking_samples != 0U) {
        --g_current_trip_blanking_samples;
        g_current_trip_samples = 0U;
    } else if (control_peak_ma > current_limit_ma) {
        ++g_current_trip_samples;
        if (g_current_trip_samples > window->overcurrent_qualifier_peak) {
            window->overcurrent_qualifier_peak = g_current_trip_samples;
        }
        if (g_current_trip_samples >= MOTOR_CURRENT_TRIP_SAMPLES) {
            uint8_t phase_mask = 0U;
            if ((uint32_t)absolute_i32(protection_current_u_ma) >
                current_limit_ma) {
                phase_mask |= 1U;
            }
            if (control_v_absolute_ma > current_limit_ma) {
                phase_mask |= 2U;
            }
            if (control_w_absolute_ma > current_limit_ma) {
                phase_mask |= 4U;
            }
            g_overcurrent_trip_u_ma = protection_current_u_ma;
            g_overcurrent_trip_v_ma = protection_current_v_ma;
            g_overcurrent_trip_w_ma = protection_current_w_ma;
            g_overcurrent_trip_adc_u = raw_u;
            g_overcurrent_trip_adc_v = raw_v;
            g_overcurrent_trip_phase_mask = phase_mask;
            g_overcurrent_trip_qualifier_samples = g_current_trip_samples;
            g_overcurrent_trip_sequence = g_latest_sample.sequence;
            g_overcurrent_trip_speed_mrpm = g_speed_mrpm;
            g_overcurrent_trip_current_q_reference_ma =
                g_current_q_reference_ma;
            g_overcurrent_trip_voltage_magnitude_permille =
                g_voltage_magnitude_permille;
            g_overcurrent_trip_bus_mv = g_bus_mv;
            g_overcurrent_trip_gain_bus_mv = g_current_gain_bus_mv;
            g_overcurrent_trip_electrical_angle_u16 =
                electrical_angle_u16();
            g_overcurrent_trip_pwm_ccr1 = (uint16_t)TIM1->CCR1;
            g_overcurrent_trip_pwm_ccr2 = (uint16_t)TIM1->CCR2;
            g_overcurrent_trip_pwm_ccr3 = (uint16_t)TIM1->CCR3;
            g_overcurrent_trip_encoder_gap_us = cycles_to_us_u16(
                g_encoder_sample_interval_cycles);
            g_overcurrent_trip_encoder_age_us = cycles_to_us_u16(
                TIM2->CNT - g_encoder_last_sample_cycle);
            g_overcurrent_trip_encoder_reject_count =
                g_encoder_prediction_reject_count;
            trip_from_irq(MOTOR_FAULT_OVERCURRENT);
        }
    } else {
        g_current_trip_samples = 0U;
    }
}

static void mark_encoder_sample_valid(void)
{
    g_encoder_valid = true;
    g_encoder_invalid_samples = 0U;
    if (g_encoder_valid_samples < 0xFFFFU) {
        ++g_encoder_valid_samples;
    }
}

static void process_encoder_capture(const motor_encoder_capture_t *capture)
{
    const mt6816_sample_t *sample = &capture->sample;
    bool valid = capture->valid;
    uint32_t sample_cycles = capture->sample_cycles;
    uint32_t now_ticks = g_encoder_control_ticks;

    g_encoder_no_magnet = sample->no_magnet;
    if (!valid) {
        g_encoder_valid = false;
        ++g_encoder_error_count;
        g_encoder_valid_samples = 0U;
        if (g_encoder_invalid_samples < 0xFFU) {
            ++g_encoder_invalid_samples;
        }
        if (g_encoder_invalid_samples >= 5U) { g_calibration_verified = false; }
        if (g_enable_request && g_control_mode != MOTOR_MODE_IF_SPEED &&
            (g_encoder_invalid_samples >= MOTOR_ENCODER_FAULT_SAMPLES)) {
            trip_from_irq(MOTOR_FAULT_ENCODER);
        }
        return;
    }

    if (!g_encoder_tracking_valid) {
        mark_encoder_sample_valid();
        g_encoder_raw_angle = sample->raw_angle;
        g_encoder_first_frame_cycle = sample->first_frame_cycle;
        g_encoder_low_frame_cycle = sample->low_frame_cycle;
        g_encoder_previous_angle = sample->raw_angle;
        g_encoder_tracking_valid = true;
        reset_encoder_velocity_filter();
        g_encoder_last_sample_tick = now_ticks;
        g_encoder_last_sample_cycle = sample_cycles;
        g_encoder_sample_interval_cycles = 0U;
        update_encoder_speed_measurement(sample_cycles, now_ticks);
        return;
    }

    uint32_t elapsed_cycles = sample_cycles - g_encoder_last_sample_cycle;
    if (elapsed_cycles == 0U) {
        elapsed_cycles = 1U;
    }
    g_encoder_sample_interval_cycles = elapsed_cycles;
    if (elapsed_cycles > g_encoder_sample_max_interval_cycles) {
        g_encoder_sample_max_interval_cycles = elapsed_cycles;
    }

    if (elapsed_cycles > MOTOR_ENCODER_PREDICTION_MAX_CYCLES) {
        /* A wrapped 14-bit angle cannot reveal how many turns occurred over
         * a long scheduling gap. Keep the valid sensor sample, but discard
         * the ambiguous displacement and restart the speed window. */
        mark_encoder_sample_valid();
        g_encoder_raw_angle = sample->raw_angle;
        g_encoder_first_frame_cycle = sample->first_frame_cycle;
        g_encoder_low_frame_cycle = sample->low_frame_cycle;
        g_encoder_previous_angle = sample->raw_angle;
        reset_encoder_velocity_filter();
        g_encoder_last_sample_tick = now_ticks;
        g_encoder_last_sample_cycle = sample_cycles;
        reset_speed_measurement_filter();
        return;
    }

    int32_t delta_counts = encoder_delta(sample->raw_angle,
                                         g_encoder_previous_angle);
    bool prediction_checked =
        (g_encoder_velocity_valid_samples >= 2U) &&
        ((g_control_mode == MOTOR_MODE_SPEED_CLOSED_LOOP) ||
         (g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP) ||
         (g_control_mode == MOTOR_MODE_ARM));
    int32_t prediction_residual_counts = 0;
    bool prediction_invalid = false;
    if (prediction_checked) {
        int32_t predicted_delta_counts = encoder_predicted_delta_counts(
            g_encoder_velocity_counts_per_cycle_q24, elapsed_cycles);
        prediction_residual_counts = delta_counts - predicted_delta_counts;
        prediction_invalid =
            (uint32_t)absolute_i32(prediction_residual_counts) >
            encoder_prediction_residual_limit(elapsed_cycles);
    }
    bool absolute_step_invalid =
        (uint32_t)absolute_i32(delta_counts) >
        encoder_max_step_counts(elapsed_cycles);
    if (absolute_step_invalid) {
        g_encoder_valid = false;
        ++g_encoder_error_count;
        g_encoder_last_rejected_delta_counts = delta_counts;
        g_encoder_last_rejected_residual_counts =
            prediction_residual_counts;
        g_encoder_valid_samples = 0U;
        if (g_encoder_invalid_samples < 0xFFU) {
            ++g_encoder_invalid_samples;
        }
        if (g_enable_request && g_control_mode != MOTOR_MODE_IF_SPEED &&
            (g_encoder_invalid_samples >= MOTOR_ENCODER_FAULT_SAMPLES)) {
            trip_from_irq(MOTOR_FAULT_ENCODER);
        }
        return;
    }

    int32_t velocity_counts_per_cycle_q24 = encoder_velocity_q24(
        delta_counts, elapsed_cycles);

    if (prediction_invalid) {
        /* The absolute sample already passed SPI consistency, parity, magnet
         * and physical-step checks. Reject only the stale prediction. A gap
         * spanning at least two nominal samples provides a robust velocity
         * re-anchor; shorter residuals converge through the 1 ms filter. */
        g_encoder_last_rejected_delta_counts = delta_counts;
        g_encoder_last_rejected_residual_counts =
            prediction_residual_counts;
        ++g_encoder_prediction_reject_count;
        if (elapsed_cycles >=
            MOTOR_ENCODER_VELOCITY_REANCHOR_CYCLES) {
            reset_encoder_velocity_filter();
        }
    }

    g_encoder_raw_angle = sample->raw_angle;
    g_encoder_first_frame_cycle = sample->first_frame_cycle;
    g_encoder_low_frame_cycle = sample->low_frame_cycle;
    mark_encoder_sample_valid();
    g_position_counts = accumulate_position_counts(g_position_counts,
                                                    delta_counts);
    g_encoder_previous_angle = sample->raw_angle;
    update_encoder_velocity_filter(velocity_counts_per_cycle_q24);
    g_encoder_last_sample_tick = now_ticks;
    g_encoder_last_sample_cycle = sample_cycles;
    update_encoder_speed_measurement(sample_cycles, now_ticks);
}

static void service_pending_encoder_capture(void)
{
    /* One outer-loop update and a fresh encoder/speed calculation
     * can overrun 50 us when TRACE is active. Keep the outer-loop cadence;
     * defer consuming the encoder mailbox by one PWM tick on that tick.
     * Its measured timestamp remains intact, so prediction accounts for
     * the extra 50 us. Normal encoder sampling is every 250 us. */
    g_encoder_deferred_for_outer = g_encoder_capture_pending &&
        g_speed_divider == (fast_outer_mode() ?
            MOTOR_POSITION_CONTROL_DIVIDER : MOTOR_SPEED_CONTROL_DIVIDER) - 1U;
    if (g_encoder_capture_pending && !g_encoder_deferred_for_outer) {
        __DMB();
        motor_encoder_capture_t capture = g_encoder_capture;
        g_encoder_capture_pending = false;
        process_encoder_capture(&capture);
    }
}

static void capture_encoder_sample(void)
{
    motor_encoder_capture_t capture = {0};
    capture.valid = mt6816_read(&capture.sample);
    capture.sample_cycles = capture.sample.sample_cycle;

    /* ADC1_2 consumes the capture on its next 20 kHz tick. Only this short
     * mailbox publication masks the current ISR; SPI and all encoder math
     * remain preemptible or execute inside the measured ADC ISR budget. */
    uint32_t primask = critical_enter();
    if (g_encoder_capture_pending) {
        ++g_encoder_sample_backlog_count;
    }
    g_encoder_capture = capture;
    __DMB();
    g_encoder_capture_pending = true;
    critical_exit(primask);
}

static arm_input_t arm_input(void)
{
    arm_input_t in;
    in.position_counts = g_position_counts;
    in.omega = (float)g_speed_mrpm * (6.28318531f / 60000.0f) /
        (float)g_motor_profile->gear_ratio;
    in.bus_v = (float)g_bus_mv / 1000.0f;
    in.feedback_valid = g_speed_feedback_valid && g_encoder_valid;
    return in;
}

static void arm_brake_release(void)
{
    g_arm_brake = false;
    g_arm_brake_static = false;
    joint_arm_brake_end(&g_arm);
    g_current_d_reference_ma = 0;
    g_current_q_reference_ma = 0;
    if (!g_enable_request) {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        set_neutral_pwm();
        reset_current_pi_state();
    }
}

/* Leave arm control without dropping the arm: damping brake (or a static
 * low-side short when the encoder or the bus cannot be trusted). */
static void arm_brake_begin(bool static_short)
{
    arm_input_t in = arm_input();
    joint_arm_leave(&g_arm, true);
    joint_arm_brake_start(&g_arm, &in);
    g_arm_brake_static = static_short || !g_encoder_valid || !g_encoder_zero_configured;
    g_arm_brake = true;
}

static void update_arm_controller(void)
{
    uint32_t age = g_encoder_control_ticks - g_speed_feedback_last_tick;
    if (g_speed_feedback_valid && age >= MOTOR_SPEED_FEEDBACK_TIMEOUT_TICKS) {
        g_speed_feedback_valid = false;
    }
    arm_input_t in = arm_input();
    arm_output_t out;
    if (g_arm_brake) {
        joint_arm_brake_step(&g_arm, &in, &out);
        if (out.release) { arm_brake_release(); return; }
    } else {
        joint_arm_step(&g_arm, &in, &out);
        if (out.fault) { trip_from_irq(out.fault); return; }
        /* A spent peak budget holds the arm to ICC, as in SPEED. */
        float budget = (float)motor_current_budget_limit(&g_current_config, &g_current_budget) / 1000.0f;
        if (out.iq > budget) { out.iq = budget; }
        if (out.iq < -budget) { out.iq = -budget; }
    }
    g_current_q_reference_ma = (int32_t)(out.iq * 1000.0f);
    g_current_d_reference_ma = (int32_t)(out.id * 1000.0f);
    g_speed_current_limit_ma = (uint16_t)(joint_arm_current_limit(&g_arm) * 1000.0f + 0.5f);
    g_speed_outer_saturated = false;
    g_speed_current_limited = false;
    g_position_holding = false;
    g_position_error_counts = 0;
    g_position_speed_reference_mrpm = 0;
    g_ramped_target_speed_mrpm = 0;
}

static void update_speed_controller(void)
{
    if (++g_speed_divider < (fast_outer_mode() ?
            MOTOR_POSITION_CONTROL_DIVIDER : MOTOR_SPEED_CONTROL_DIVIDER)) {
        return;
    }
    g_speed_divider = 0U;
    if (g_arm_brake || g_control_mode == MOTOR_MODE_ARM) {
        update_arm_controller();
        return;
    }

    int32_t ramp_destination_mrpm = g_target_speed_mrpm;
    const uint16_t position_accel = joint_position_accel(g_motor_profile->gear_ratio);
    bool position_speed_saturated = false;
    if (g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP) {
        int64_t position_error = position_error_from_target(
            g_target_position_counts, g_position_counts);
        g_position_holding = joint_position_hold_update(g_position_holding,
            g_position_reached_ms, position_error);
        if (absolute_i64(position_error) <=
            MOTOR_POSITION_DEADBAND_COUNTS) {
            position_error = 0;
        }
        g_position_error_counts = position_error;

        int32_t position_speed_mrpm = joint_position_velocity_gain(
            position_error, g_position_max_speed_rpm, g_loop_config.position_kp, position_accel);
        int32_t endpoint_speed = joint_position_stiffness_velocity(position_error,
            g_position_max_speed_rpm, g_position_hold_config.stiffness_ma_degree,
            g_position_hold_config.damping_ma_rpm, position_accel);
        position_speed_mrpm += (int32_t)((int64_t)(endpoint_speed - position_speed_mrpm) *
            joint_position_endpoint_weight(position_error) / 1000);
        if (g_position_holding) { position_speed_mrpm = 0; }
        position_speed_saturated = absolute_i32(position_speed_mrpm) >=
            g_position_max_speed_rpm * 1000L;
        g_position_speed_reference_mrpm = position_speed_mrpm;
        ramp_destination_mrpm = g_position_speed_reference_mrpm;
    } else {
        g_position_holding = false;
        g_position_error_counts = 0;
        g_position_speed_reference_mrpm = 0;
    }
    int32_t target_delta = ramp_destination_mrpm -
                           g_ramped_target_speed_mrpm;
    if (g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP) {
        target_delta = joint_soft_ramp(g_ramped_target_speed_mrpm, ramp_destination_mrpm,
            (int32_t)position_accel * 1000 / MOTOR_POSITION_CONTROL_RATE_HZ, &g_position_ramp_step) -
            g_ramped_target_speed_mrpm;
    } else {
        g_position_ramp_step = 0U;
        target_delta = clamp_i32(target_delta, -MOTOR_SPEED_TARGET_SLEW_MRPM, MOTOR_SPEED_TARGET_SLEW_MRPM);
    }
    bool target_releasing_torque =
        ((g_ramped_target_speed_mrpm > 0) && (target_delta < 0)) ||
        ((g_ramped_target_speed_mrpm < 0) && (target_delta > 0));
    g_ramped_target_speed_mrpm += target_delta;

    if (g_control_mode == MOTOR_MODE_DIRECTION_PROBE) {
        reset_speed_assist_state();
        reset_speed_integrator(0);
        g_speed_current_limit_ma = 0U;
        g_speed_phase_advance_mdeg = 0;
        g_speed_field_command_permille = 0U;
        g_speed_field_modulation_permille = 0U;
        g_speed_outer_saturated = false;
        g_speed_current_limited = false;
        g_current_d_reference_ma = 0;
        g_current_q_reference_ma = slew_speed_current_reference(
            g_current_q_reference_ma, g_direction_probe_current_ma);
        return;
    }

    if ((g_control_mode != MOTOR_MODE_SPEED_CLOSED_LOOP) &&
        (g_control_mode != MOTOR_MODE_POSITION_CLOSED_LOOP)) {
        /* Open-loop current alignment still needs the current PI integrator.
         * Reset only the inactive speed outer-loop state here; clearing the
         * current PI every 10 ms makes the alignment current oscillate. */
        reset_speed_outer_state();
        return;
    }

    /* Keep the bounded startup-assist timer until the next loop entry. */

    uint32_t feedback_age_ticks = g_encoder_control_ticks -
                                  g_speed_feedback_last_tick;
    if (g_speed_feedback_valid &&
        (feedback_age_ticks >= MOTOR_SPEED_FEEDBACK_TIMEOUT_TICKS)) {
        g_speed_feedback_valid = false;
    }
    if (!g_speed_feedback_valid) {
        g_position_holding = false;
        reset_speed_integrator(0);
        g_speed_current_limit_ma = 0U;
        g_current_d_reference_ma = 0;
        g_current_q_reference_ma = 0;
        g_speed_phase_advance_mdeg = 0;
        g_speed_field_command_permille = 0U;
        g_speed_field_modulation_permille = 0U;
        g_speed_outer_saturated = false;
        g_speed_current_limited = false;
        return;
    }

    if (g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP) {
        /* Preserve load compensation across the position target and a live
         * speed/position handoff. STOP and open-loop transitions reset it. */
        /* The approach already has a distance-based braking envelope. Near
         * the endpoint, remove the extra ramp lag from small reversals;
         * retain the user's PVEL bound and blend out of the travel ramp. */
        int32_t reference = g_ramped_target_speed_mrpm + (int32_t)(
            (int64_t)(g_position_speed_reference_mrpm - g_ramped_target_speed_mrpm) *
            joint_position_endpoint_weight(g_position_error_counts) / 1000);
        int32_t error = clamp_i32(reference - g_speed_mrpm,
            -MOTOR_SPEED_ERROR_LIMIT_MRPM, MOTOR_SPEED_ERROR_LIMIT_MRPM);
        int32_t proportional = divide_round_i64((int64_t)error *
            joint_position_speed_gain(g_loop_config.speed_kp,
                                      g_position_hold_config.damping_ma_rpm * 1000U,
                                      g_position_error_counts), 1000000);
        int32_t current_limit = speed_current_reference_limit_ma(0);
        if (current_limit > g_position_hold_config.current_ma) {
            current_limit -= (current_limit - g_position_hold_config.current_ma) *
                joint_position_endpoint_weight(g_position_error_counts) / 1000;
        }
        int64_t limit = (int64_t)current_limit * MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR;
        if (g_speed_integrator_accumulator > limit) { g_speed_integrator_accumulator = limit; }
        if (g_speed_integrator_accumulator < -limit) { g_speed_integrator_accumulator = -limit; }
        /* At a qualified stationary target, keep the learned holding torque
         * and velocity damping. Do not integrate encoder quantization into
         * a fresh breakaway pulse. An actual displacement releases hold. */
        int64_t candidate = g_speed_integrator_accumulator +
            (g_position_holding ? 0 : speed_integral_step(error));
        if (candidate > limit) { candidate = limit; }
        if (candidate < -limit) { candidate = -limit; }
        int32_t output = proportional + divide_round_i64(candidate,
            MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR);
        bool deepening = (output > current_limit && error > 0) || (output < -current_limit && error < 0);
        bool voltage_deepening = g_current_pi_saturated &&
            ((g_current_q_reference_ma > 0 && error > 0) ||
             (g_current_q_reference_ma < 0 && error < 0));
        if (!deepening && !voltage_deepening) { g_speed_integrator_accumulator = candidate; }
        output = clamp_i32(proportional + speed_integrator_current_ma(), -current_limit, current_limit);
        /* Reduce regenerative braking as the DC bus approaches its hard trip.
         * A power-stage brake resistor is still needed for sustained regen. */
        if (((int64_t)output * g_speed_mrpm < 0) && g_bus_mv > 50000U) {
            output = output * (g_bus_mv < 54000U ? 54000 - g_bus_mv : 0) / 4000;
        }
        g_current_d_reference_ma = 0;
        /* Position regulation uses the bounded PI continuously in both
         * torque directions. The target-speed ramp limits commanded motion;
         * the inner current PI and 0.2 ms reference filter handle actuation.
         * The speed-mode current rise/fall ramp must not delay feedback
         * corrections or switch paths on one-count velocity sign changes. */
        g_current_q_reference_ma = output;
        g_speed_current_limit_ma = (uint16_t)current_limit;
        g_speed_outer_saturated = deepening || position_speed_saturated;
        g_speed_current_limited = g_speed_outer_saturated;
        return;
    }

    int8_t drive_direction = (g_ramped_target_speed_mrpm > 0) ? 1 :
                             ((g_ramped_target_speed_mrpm < 0) ? -1 : 0);
    int32_t error_mrpm = clamp_i32(g_ramped_target_speed_mrpm -
                                   g_speed_mrpm,
                                   -MOTOR_SPEED_ERROR_LIMIT_MRPM,
                                   MOTOR_SPEED_ERROR_LIMIT_MRPM);
    int32_t proportional_ma = speed_proportional_ma(error_mrpm);
    int32_t current_limit_ma = speed_current_reference_limit_ma(
        g_ramped_target_speed_mrpm);
    g_speed_current_limit_ma = (uint16_t)current_limit_ma;

    if (drive_direction == 0) {
        reset_speed_integrator(0);
    } else {
        if ((g_speed_integrator_direction != drive_direction) ||
            target_releasing_torque) {
            reset_speed_integrator(drive_direction);
        }

        int32_t error_in_drive_direction = error_mrpm * drive_direction;
        g_speed_integrator_accumulator =
            clamp_speed_integrator_accumulator(
                g_speed_integrator_accumulator,
                drive_direction,
                current_limit_ma);
        int64_t candidate_accumulator =
            clamp_speed_integrator_accumulator(
                g_speed_integrator_accumulator + speed_integral_step(error_mrpm),
                drive_direction,
                current_limit_ma);
        int32_t candidate_integrator_ma = divide_round_i64(
            candidate_accumulator,
            MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR);
        int32_t candidate_command_ma = proportional_ma +
                                       candidate_integrator_ma;
        bool outer_limit_deepening =
            ((candidate_command_ma * drive_direction) >
             current_limit_ma) &&
            (error_in_drive_direction > 0);
        bool voltage_limit_deepening = g_current_pi_saturated &&
                                       (error_in_drive_direction > 0);

        if (!outer_limit_deepening && !voltage_limit_deepening) {
            g_speed_integrator_accumulator = candidate_accumulator;
        }
    }

    int32_t integral_ma = speed_integrator_current_ma();

    int32_t unconstrained_reference_ma = proportional_ma + integral_ma;
    if (absolute_i32(g_target_speed_mrpm) >= 10000 && absolute_i32(g_speed_mrpm) < 3000 &&
        g_speed_kick_elapsed_updates < 15U) {
        ++g_speed_kick_elapsed_updates;
        g_speed_kick_active = true;
        if (unconstrained_reference_ma * drive_direction < 400) {
            unconstrained_reference_ma = drive_direction * 400;
        }
    } else { g_speed_kick_active = false; }
    int32_t current_limited_reference_ma = clamp_i32(
        unconstrained_reference_ma,
        -current_limit_ma,
        current_limit_ma);
    int32_t q_reference_ma = limit_speed_current_to_drive_direction(
        current_limited_reference_ma, drive_direction);

    bool speed_current_saturated =
        q_reference_ma != unconstrained_reference_ma;

    g_current_d_reference_ma = 0;
    g_current_q_reference_ma = limit_speed_current_to_drive_direction(
        clamp_i32(slew_speed_current_reference(g_current_q_reference_ma,
                                     q_reference_ma), -current_limit_ma, current_limit_ma),
        drive_direction);
    g_speed_phase_advance_mdeg = 0;
    g_speed_field_command_permille = 0U;
    g_speed_field_modulation_permille = 0U;
    g_speed_outer_saturated = position_speed_saturated ||
                              speed_current_saturated;
    g_speed_current_limited = g_speed_outer_saturated;
}

static bool speed_outer_controller_self_test(void)
{
    motor_current_config_t saved_config = g_current_config;
    motor_current_budget_t saved_budget = g_current_budget;
    g_current_config = (motor_current_config_t){800, 800, 0, 2000, 5000, 5000};
    g_current_budget = (motor_current_budget_t){0};
    const int32_t test_error_mrpm = 10000;
    const int32_t proportional_ma = divide_round_i32(
        test_error_mrpm, MOTOR_SPEED_KP_CURRENT_DIVISOR);
    bool current_limit_schedule_ok =
        (speed_current_reference_limit_ma(0) == 800) &&
        (speed_current_reference_limit_ma(500000) == 800) &&
        (speed_current_reference_limit_ma(1500000) == 800) &&
        (speed_current_reference_limit_ma(2500000) == 800);

    g_control_mode = MOTOR_MODE_SPEED_CLOSED_LOOP;
    g_speed_kick_elapsed_updates = 15U;
    g_target_speed_mrpm = test_error_mrpm;
    g_ramped_target_speed_mrpm = test_error_mrpm;
    g_speed_mrpm = 0;
    g_speed_feedback_valid = true;
    g_speed_feedback_last_tick = g_encoder_control_ticks;
    reset_speed_integrator(0);
    g_current_q_reference_ma = 0;
    g_current_pi_saturated = false;
    g_speed_divider = MOTOR_SPEED_CONTROL_DIVIDER - 1U;
    update_speed_controller();

    bool pi_start_ok =
        g_speed_feedback_valid &&
        (g_speed_integrator_direction == 1) &&
        (g_speed_integrator_accumulator == test_error_mrpm) &&
        (speed_integrator_current_ma() == 1) &&
        (g_speed_current_limit_ma == 800U) &&
        (g_current_q_reference_ma == proportional_ma + 1);

    for (uint32_t update = 1U; update < 20U; ++update) {
        g_speed_divider = MOTOR_SPEED_CONTROL_DIVIDER - 1U;
        update_speed_controller();
    }
    bool integral_build_ok =
        (g_speed_integrator_accumulator == 200000) &&
        (speed_integrator_current_ma() == 10) &&
        (g_current_q_reference_ma == proportional_ma + 10);

    g_target_speed_mrpm = -test_error_mrpm;
    g_ramped_target_speed_mrpm = -test_error_mrpm;
    g_speed_mrpm = 0;
    g_current_pi_saturated = false;
    g_speed_divider = MOTOR_SPEED_CONTROL_DIVIDER - 1U;
    update_speed_controller();
    bool direction_reset_ok =
        (g_speed_integrator_direction == -1) &&
        (g_speed_integrator_accumulator == -test_error_mrpm) &&
        (g_current_q_reference_ma == 0);
    g_speed_divider = MOTOR_SPEED_CONTROL_DIVIDER - 1U;
    update_speed_controller();
    direction_reset_ok = direction_reset_ok &&
                         (g_speed_integrator_accumulator == -20000) &&
                         (g_current_q_reference_ma < 0);

    g_target_speed_mrpm = 500000;
    g_ramped_target_speed_mrpm = 500000;
    g_speed_mrpm = 0;
    g_speed_feedback_valid = true;
    g_speed_feedback_last_tick = g_encoder_control_ticks;
    g_speed_integrator_accumulator =
        (int64_t)400 * MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR;
    g_speed_integrator_direction = 1;
    g_current_q_reference_ma = 800;
    g_current_pi_saturated = false;
    g_speed_divider = MOTOR_SPEED_CONTROL_DIVIDER - 1U;
    update_speed_controller();
    bool outer_anti_windup_ok =
        (g_speed_integrator_accumulator ==
         (int64_t)400 * MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR) &&
        (g_current_q_reference_ma == 800) &&
        g_speed_outer_saturated;

    g_target_speed_mrpm = 100000;
    g_ramped_target_speed_mrpm = 100000;
    g_speed_mrpm = 0;
    g_speed_integrator_accumulator =
        (int64_t)100 * MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR;
    g_speed_integrator_direction = 1;
    g_current_q_reference_ma = 350;
    g_current_pi_saturated = true;
    g_speed_divider = MOTOR_SPEED_CONTROL_DIVIDER - 1U;
    update_speed_controller();
    bool voltage_anti_windup_ok =
        (g_speed_integrator_accumulator ==
         (int64_t)100 * MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR) &&
        (g_current_q_reference_ma == 350);

    g_target_speed_mrpm = 50000;
    g_ramped_target_speed_mrpm = 50000;
    g_speed_mrpm = 80000;
    g_speed_feedback_valid = true;
    g_speed_feedback_last_tick = g_encoder_control_ticks;
    g_speed_integrator_accumulator =
        (int64_t)300 * MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR;
    g_speed_integrator_direction = 1;
    g_current_q_reference_ma = 300;
    g_current_pi_saturated = false;
    g_speed_divider = MOTOR_SPEED_CONTROL_DIVIDER - 1U;
    update_speed_controller();

    bool steady_overspeed_unwind_ok =
        (g_speed_integrator_accumulator ==
         ((int64_t)300 * MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR - 30000)) &&
        (g_current_q_reference_ma ==
         (300 - 50));

    g_target_speed_mrpm = 0;
    g_ramped_target_speed_mrpm = 50000;
    g_speed_integrator_accumulator =
        (int64_t)300 * MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR;
    g_speed_integrator_direction = 1;
    g_current_q_reference_ma = 300;
    g_speed_divider = MOTOR_SPEED_CONTROL_DIVIDER - 1U;
    update_speed_controller();
    bool target_release_ok =
        (g_ramped_target_speed_mrpm == 50000 - MOTOR_SPEED_TARGET_SLEW_MRPM) &&
        (g_speed_integrator_accumulator == 0) &&
        (g_current_q_reference_ma ==
         (300 - 50));

    g_speed_feedback_valid = true;
    g_speed_feedback_last_tick = g_encoder_control_ticks -
                                 MOTOR_SPEED_FEEDBACK_TIMEOUT_TICKS;
    g_speed_integrator_accumulator = 10;
    g_current_q_reference_ma = proportional_ma;
    g_speed_divider = MOTOR_SPEED_CONTROL_DIVIDER - 1U;
    update_speed_controller();

    bool timeout_ok =
        !g_speed_feedback_valid &&
        (g_speed_integrator_accumulator == 0) &&
        (g_speed_current_limit_ma == 0U) &&
        (g_current_d_reference_ma == 0) &&
        (g_current_q_reference_ma == 0);

    bool passed = current_limit_schedule_ok && pi_start_ok &&
                  integral_build_ok && direction_reset_ok &&
                  outer_anti_windup_ok && voltage_anti_windup_ok &&
                  steady_overspeed_unwind_ok && target_release_ok &&
                  timeout_ok;

    g_control_mode = MOTOR_MODE_DISABLED;
    g_target_speed_mrpm = 0;
    g_ramped_target_speed_mrpm = 0;
    g_direction_probe_current_ma = 0;
    g_speed_divider = 0U;
    reset_speed_controller();
    g_current_config = saved_config;
    g_current_budget = saved_budget;
    return passed;
}

static void update_control_window_extrema(
    volatile motor_adc_window_accumulator_t *window)
{
    /* Telemetry only: preserve instantaneous control/protection and extrema. */
    window->current_d_sum_ma += g_current_d_ma;
    window->current_q_sum_ma += g_current_q_ma;
    if (window->samples == 1U) {
        window->speed_min_mrpm = g_speed_mrpm;
        window->speed_max_mrpm = g_speed_mrpm;
        window->current_d_min_ma = g_current_d_ma;
        window->current_d_max_ma = g_current_d_ma;
        window->current_q_min_ma = g_current_q_ma;
        window->current_q_max_ma = g_current_q_ma;
        window->current_q_reference_min_ma = g_current_q_reference_ma;
        window->current_q_reference_max_ma = g_current_q_reference_ma;
        return;
    }

    if (g_speed_mrpm < window->speed_min_mrpm) {
        window->speed_min_mrpm = g_speed_mrpm;
    }
    if (g_speed_mrpm > window->speed_max_mrpm) {
        window->speed_max_mrpm = g_speed_mrpm;
    }
    if (g_current_d_ma < window->current_d_min_ma) {
        window->current_d_min_ma = g_current_d_ma;
    }
    if (g_current_d_ma > window->current_d_max_ma) {
        window->current_d_max_ma = g_current_d_ma;
    }
    if (g_current_q_ma < window->current_q_min_ma) {
        window->current_q_min_ma = g_current_q_ma;
    }
    if (g_current_q_ma > window->current_q_max_ma) {
        window->current_q_max_ma = g_current_q_ma;
    }
    if (g_current_q_reference_ma < window->current_q_reference_min_ma) {
        window->current_q_reference_min_ma = g_current_q_reference_ma;
    }
    if (g_current_q_reference_ma > window->current_q_reference_max_ma) {
        window->current_q_reference_max_ma = g_current_q_reference_ma;
    }
}

static uint32_t pwm_zero_cycle(uint32_t cycle, uint16_t count, bool down)
{
    uint32_t phase = down ? MOTOR_PWM_PERIOD_TIMER_TICKS - count : count;
    return cycle - phase;
}

static void capture_current_timing(void)
{
    uint32_t before_dir, after_dir, before, after;
    uint16_t count;
    /* At regular EOS this is far from a timer direction change. Retry only
     * if an interrupt happened across a PWM endpoint during the snapshot. */
    do {
        before_dir = TIM1->CR1 & TIM_CR1_DIR;
        before = TIM2->CNT;
        count = (uint16_t)TIM1->CNT;
        after = TIM2->CNT;
        after_dir = TIM1->CR1 & TIM_CR1_DIR;
    } while (before_dir != after_dir);
    uint32_t zero = pwm_zero_cycle(before + (after - before) / 2U,
                                   count, after_dir != 0U);
    g_current_hold_cycle = zero + MOTOR_ADC_HOLD_AFTER_ZERO_TICKS;
    /* CCR preloads written after CNT=0 latch at ARR. Their down/up pulse is
     * centered at the NEXT zero, not at the time the CPU computes the PI. */
    g_voltage_center_cycle = zero + MOTOR_PWM_PERIOD_TIMER_TICKS;
    /* Read before update_control_output replaces the preloads. Capturing at
     * a later point instead would associate current with the next
     * command, one PWM period too early. */
    g_sample_ccr[0] = (uint16_t)TIM1->CCR1;
    g_sample_ccr[1] = (uint16_t)TIM1->CCR2;
    g_sample_ccr[2] = (uint16_t)TIM1->CCR3;
    g_sample_ccr[3] = (uint16_t)TIM1->CCR4;
    g_sample_write_tick = g_pwm_write_tick;
}

static void update_arm_brake_output(uint32_t current_sample_cycle)
{
    if (!g_motor_confirmed || !g_pb10_protection_armed ||
        (GPIOB->IDR & MOTOR_FAULT_PIN) == 0U ||
        (g_fault_flags & (MOTOR_FAULT_BREAK | MOTOR_FAULT_OVERCURRENT))) {
        g_arm_brake = false;
        joint_arm_brake_end(&g_arm);
        set_neutral_pwm();
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        return;
    }
    if (g_arm_brake_static || !g_encoder_valid || !g_encoder_zero_configured ||
        !g_vdda_valid || !g_current_offsets_ready || g_current_trip_blanking_samples != 0U) {
        /* No trustworthy current measurement or angle: never run the
         * current loop blind, short the low sides instead. */
        /* PWM mode 1, CHx = LIN: CCR above ARR keeps all low sides on. */
        reset_current_pi_state();
        g_pwm_write_tick = 0xFFFFU;
        TIM1->CCR1 = MOTOR_PWM_ARR + 1U;
        TIM1->CCR2 = MOTOR_PWM_ARR + 1U;
        TIM1->CCR3 = MOTOR_PWM_ARR + 1U;
    } else {
        uint16_t measurement_angle_u16 = electrical_angle_u16_at_cycle(
            current_sample_cycle - MOTOR_CURRENT_CONTROL_FILTER_DELAY_CYCLES);
        update_current_controller(measurement_angle_u16,
                                  electrical_angle_u16_at_cycle(g_voltage_center_cycle));
    }
    TIM1->BDTR |= TIM_BDTR_MOE;
}

static void update_control_output(uint32_t current_sample_cycle)
{
    if (g_arm_brake) {
        update_arm_brake_output(current_sample_cycle);
        return;
    }
    if (!g_motor_confirmed || !g_pb10_protection_armed ||
        !g_enable_request || !g_vdda_valid ||
        (g_fault_flags != MOTOR_FAULT_NONE)) {
        set_neutral_pwm();
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        return;
    }

    if (g_current_trip_blanking_samples != 0U) {
        /* Runtime zeroing must hold the output neutral while the speed-loop
         * state remains available for the next control update. */
        reset_current_pi_state();
        set_neutral_pwm();
    } else if (g_control_mode == MOTOR_MODE_OPEN_LOOP) {
        reset_current_controller();
        g_phase_accumulator += g_phase_increment;
        update_pwm_duty(g_phase_accumulator, g_open_loop_modulation);
    } else if (g_control_mode == MOTOR_MODE_OPEN_LOOP_CURRENT ||
               g_control_mode == MOTOR_MODE_IF_SPEED) {
        /* IFSPEED turns the same vector; its speed is set in the 1 ms tick. */
        if (++g_open_loop_current_ramp_divider >=
            MOTOR_OPEN_LOOP_CURRENT_RAMP_DIVIDER) {
            g_open_loop_current_ramp_divider = 0U;
            if (g_open_loop_current_d_ramped_ma <
                g_open_loop_current_d_ma) {
                ++g_open_loop_current_d_ramped_ma;
            } else if (g_open_loop_current_d_ramped_ma >
                       g_open_loop_current_d_ma) {
                --g_open_loop_current_d_ramped_ma;
            }
        }
        g_phase_accumulator += g_phase_increment;
        g_current_d_reference_ma = g_open_loop_current_d_ramped_ma;
        g_current_q_reference_ma = 0;
        uint16_t angle_u16 = (uint16_t)(g_phase_accumulator >> 16);
        update_current_controller(angle_u16, angle_u16);
    } else if (g_control_mode == MOTOR_MODE_SPEED_CLOSED_LOOP) {
        /* The median of the latest three monotonic phase-current samples is
         * centered one PWM period in the past. Transform it with that angle;
         * the voltage vector uses the center of the next applied PWM pulse. */
        uint16_t measurement_angle_u16 = electrical_angle_u16_at_cycle(
            current_sample_cycle - MOTOR_CURRENT_CONTROL_FILTER_DELAY_CYCLES);
        update_current_controller(measurement_angle_u16,
                                  electrical_angle_u16_at_cycle(g_voltage_center_cycle));
    } else if (g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP ||
               g_control_mode == MOTOR_MODE_ARM) {
        uint16_t measurement_angle_u16 = electrical_angle_u16_at_cycle(
            current_sample_cycle - MOTOR_CURRENT_CONTROL_FILTER_DELAY_CYCLES);
        update_current_controller(measurement_angle_u16,
                                  electrical_angle_u16_at_cycle(g_voltage_center_cycle));
    } else if (g_control_mode == MOTOR_MODE_DIRECTION_PROBE) {
        uint16_t measurement_angle_u16 = electrical_angle_u16_at_cycle(
            current_sample_cycle - MOTOR_CURRENT_CONTROL_FILTER_DELAY_CYCLES);
        update_current_controller(measurement_angle_u16,
                                  electrical_angle_u16_at_cycle(g_voltage_center_cycle));
    } else {
        reset_current_controller();
        set_neutral_pwm();
    }

    if ((GPIOB->IDR & MOTOR_FAULT_PIN) == 0U) {
        trip_from_irq(MOTOR_FAULT_BREAK);
    } else if (g_enable_request) {
        TIM1->BDTR |= TIM_BDTR_MOE;
    }
}

void motor_control_init(void)
{
    bool adc_ok;
    bool cycle_counter_ok;
    bool speed_controller_ok;
    g_loop_config = (motor_loop_config_t)MOTOR_LOOP_CONFIG_DEFAULT;
    g_position_hold_config = (motor_position_hold_config_t)MOTOR_POSITION_HOLD_DEFAULT;
    g_current_config = (motor_current_config_t)MOTOR_CURRENT_CONFIG_DEFAULT;
    g_current_budget = (motor_current_budget_t){1000U, 0U};
    g_motor_profile = &g_motor_profiles[2];
    g_motor_confirmed = false;
    g_calibration_verified = false;
    g_profile_boot_enabled=false; g_profile_restore_pending=false;
    g_performance_mode = false;
    g_position_limits_enabled = false;
    g_position_min_counts = -MOTOR_POSITION_TARGET_LIMIT_COUNTS;
    g_position_max_counts = MOTOR_POSITION_TARGET_LIMIT_COUNTS;
    g_position_max_speed_rpm = MOTOR_POSITION_MAX_SPEED_RPM;
    g_host_age_ms = MOTOR_HOST_TIMEOUT_MS;
    g_host_timeout_ms = MOTOR_HOST_TIMEOUT_MS;
    g_position_reached_ms = 0;
    g_stall_ms = g_overspeed_ms = g_thermal_ms = 0;
    g_encoder_zero_configured = false;
    g_phase_accumulator = 0U;
    g_phase_increment = 0U;
    g_open_loop_modulation = 0U;
    g_open_loop_current_d_ma = 0;
    g_open_loop_current_d_ramped_ma = 0;
    g_open_loop_current_ramp_divider = 0U;
    g_control_mode = MOTOR_MODE_DISABLED;
    g_enable_request = false;
    g_fault_flags = MOTOR_FAULT_NONE;
    g_fault_snapshot = (joint_fault_snapshot_t){0};
    g_pb10_protection_armed = false;
    g_pb10_startup_guard_ms = 0U;

    g_adc_sample_ready = false;
    g_latest_sample.u = 0U;
    g_latest_sample.v = 0U;
    g_latest_sample.sequence = 0U;
    g_adc_window_active_index = 0U;
    reset_adc_window_accumulator(&g_adc_windows[0], 0U);
    reset_adc_window_accumulator(&g_adc_windows[1], 0U);
    g_current_offsets_ready = false;
    g_adc_u_offset = 0U;
    g_adc_v_offset = 0U;
    g_adc_u_run_offset = 0U;
    g_adc_v_run_offset = 0U;
    g_pwm_on_u_offset_sum = 0U;
    g_pwm_on_v_offset_sum = 0U;
    g_pwm_on_u_offset_sum_squares = 0U;
    g_pwm_on_v_offset_sum_squares = 0U;
    g_pwm_on_u_offset_min = 0xFFFFU;
    g_pwm_on_u_offset_max = 0U;
    g_pwm_on_v_offset_min = 0xFFFFU;
    g_pwm_on_v_offset_max = 0U;
    g_pwm_on_offset_samples = 0U;
    g_pwm_on_u_span_mv = 0U;
    g_pwm_on_v_span_mv = 0U;
    g_pwm_on_u_rms_counts = 0U;
    g_pwm_on_v_rms_counts = 0U;
    g_pwm_on_u_shift_mv = 0U;
    g_pwm_on_v_shift_mv = 0U;
    g_adc_u_offset_sum = 0U;
    g_adc_v_offset_sum = 0U;
    g_adc_u_offset_sum_squares = 0U;
    g_adc_v_offset_sum_squares = 0U;
    g_adc_offset_samples = 0U;
    g_adc_u_offset_min = 0xFFFFU;
    g_adc_u_offset_max = 0U;
    g_adc_v_offset_min = 0xFFFFU;
    g_adc_v_offset_max = 0U;
    g_zero_u_span_mv = 0U;
    g_zero_v_span_mv = 0U;
    g_zero_u_rms_counts = 0U;
    g_zero_v_rms_counts = 0U;
    g_zero_test_failures = 0U;
    g_adc_offset_drift_samples = 0U;
    g_adc_error_flags = MOTOR_ADC_ERROR_NONE;
    g_offset_recalibration_count = 0U;
    g_adc_isr_cycles_last = 0U;
    g_adc_isr_cycles_max = 0U;
    g_previous_regular_isr_cycles = 0U;
    g_encoder_deferred_for_outer = false;
    g_foc_self_test_cycles = 0U;
    g_vref_adc_ready = false;
    g_vref_conversion_active = false;
    g_vdda_valid = false;
    g_vref_stable = false;
    g_vref_stable_samples = 0U;
    g_vref_invalid_samples = 0U;
    g_vref_stable_min_mv = 0xFFFFU;
    g_vref_stable_max_mv = 0U;
    g_vref_stable_span_mv = 0U;
    g_vref_sample_countdown_ms = MOTOR_VREF_STARTUP_DELAY_MS;
    g_vref_age_ms = 0U;
    g_vrefint_adc = 0U;
    g_vrefint_cal = *(const uint16_t *)MOTOR_VREFINT_CAL_ADDRESS;
    g_vdda_mv = 0U;
    g_supply_12v_adc = 0U;
    g_supply_12v_mv = 0U;
    g_bus_adc = 0U;
    g_bus_mv = 0U;
    g_current_gain_bus_history_mv[0] = 0U;
    g_current_gain_bus_history_mv[1] = 0U;
    g_current_gain_bus_history_mv[2] = 0U;
    g_current_gain_bus_history_index = 0U;
    g_current_gain_bus_history_count = 0U;
    g_current_gain_bus_mv = MOTOR_CURRENT_GAIN_NOMINAL_BUS_MV;
    g_current_kp_q20_permille_per_ma =
        g_motor_profile->nominal_current_kp_q20;
    g_current_ki_q20_permille_per_ma_sample =
        g_motor_profile->nominal_current_ki_q20;
    g_mos_ntc_adc = 0U;
    g_motor_ntc_adc = 0U;
    g_motor_ntc_filtered_adc = 0U;
    g_motor_ntc_sample_span_adc = 0U;
    g_mos_temperature_mc = 0;
    g_motor_temperature_mc = 0;
    g_mos_ntc_valid = false;
    g_motor_ntc_valid = false;
    g_motor_ntc_present = false;
    g_motor_ntc_sample_live = false;
    for (uint32_t index = 0U; index < MOTOR_NTC_HISTORY_SIZE; ++index) {
        g_motor_ntc_filter.history[index] = 0U;
    }
    g_motor_ntc_filter.history_index = 0U;
    g_motor_ntc_filter.history_count = 0U;
    g_motor_ntc_filter.qualified_state = MOTOR_NTC_STATE_UNKNOWN;
    g_motor_ntc_filter.candidate_state = MOTOR_NTC_STATE_UNKNOWN;
    g_motor_ntc_filter.candidate_count = 0U;
    g_motor_ntc_filter.temperature_mc = 0;
    g_motor_ntc_filter.temperature_initialized = false;
    g_power_monitor_valid = false;
    g_power_monitor_age_ms = 0U;
    g_power_monitor_good_samples = 0U;
    g_power_monitor_bad_samples = 0U;
    g_power_fault_flags = MOTOR_POWER_STATUS_NOT_READY;
    g_power_monitor_countdown_ms = MOTOR_POWER_MONITOR_PERIOD_MS;
    g_power_monitor_due = false;
    g_power_monitor_conversion_active = false;
    g_power_monitor_conversion_age_ms = 0U;
    g_power_monitor_adc1_done = false;
    g_power_monitor_adc2_done = false;
    g_power_monitor_motor_ntc_active = false;
    g_current_ma_per_code_q16 = 0U;
    g_power_monitor_sequence = 0U;
    g_current_u_ma = 0;
    g_current_v_ma = 0;
    g_current_w_ma = 0;
    g_current_u_delta_history[0] = 0;
    g_current_u_delta_history[1] = 0;
    g_current_u_delta_history[2] = 0;
    g_current_u_delta_history[3] = 0;
    g_current_u_delta_history[4] = 0;
    g_current_v_delta_history[0] = 0;
    g_current_v_delta_history[1] = 0;
    g_current_v_delta_history[2] = 0;
    g_current_v_delta_history[3] = 0;
    g_current_v_delta_history[4] = 0;
    g_current_history_index = 0U;
    g_current_history_count = 0U;
    g_current_trip_samples = 0U;
    g_current_trip_blanking_samples = 0U;
    g_current_pi_limit_permille =
        MOTOR_CURRENT_PI_LIMIT_DEFAULT_PERMILLE;
    clear_overcurrent_trip_snapshot();

    g_encoder_raw_angle = 0U;
    g_encoder_valid = false;
    g_encoder_no_magnet = false;
    g_encoder_error_count = 0U;
    g_encoder_prediction_reject_count = 0U;
    g_encoder_last_rejected_delta_counts = 0;
    g_encoder_last_rejected_residual_counts = 0;
    g_encoder_valid_samples = 0U;
    g_encoder_invalid_samples = 0U;
    g_encoder_velocity_valid_samples = 0U;
    g_encoder_sample_divider = 0U;
    g_encoder_sample_pending = 0U;
    g_encoder_capture_pending = false;
    g_encoder_capture.sample.raw_angle = 0U;
    g_encoder_capture.sample.io_ok = false;
    g_encoder_capture.sample.parity_ok = false;
    g_encoder_capture.sample.no_magnet = false;
    g_encoder_capture.sample_cycles = 0U;
    g_encoder_capture.valid = false;
    g_encoder_sample_backlog_count = 0U;
    g_encoder_sampling_enabled = true;
    g_encoder_tracking_valid = false;
    g_encoder_previous_angle = 0U;
    g_encoder_velocity_counts_per_cycle_q24 = 0;
    g_encoder_control_ticks = 0U;
    g_encoder_last_sample_tick = 0U;
    g_encoder_last_sample_cycle = 0U;
    g_encoder_sample_interval_cycles = 0U;
    g_encoder_sample_max_interval_cycles = 0U;
    g_speed_divider = 0U;
    g_encoder_zero_angle = 0U;
    g_direction_probe_current_ma = 0;
    g_position_counts = 0;
    g_target_position_counts = 0;
    g_position_error_counts = 0;
    g_position_speed_reference_mrpm = 0;
    g_speed_mrpm = 0;
    g_target_speed_mrpm = 0;
    g_ramped_target_speed_mrpm = 0;
    g_speed_phase_advance_mdeg = 0;
    g_speed_field_command_permille = 0U;
    g_speed_field_modulation_permille = 0U;
    g_speed_current_limited = false;
    g_speed_outer_saturated = false;
    g_speed_measurement_history[0] = 0;
    g_speed_measurement_history[1] = 0;
    g_speed_measurement_history[2] = 0;
    g_speed_measurement_history_count = 0U;
    g_speed_measurement_history_index = 0U;
    reset_speed_controller();
    speed_controller_ok = speed_outer_controller_self_test();

    cycle_counter_ok = cycle_counter_init();
    gpio_init();
    fault_input_init();
    mt6816_init();
    encoder_service_irq_init();
    adc_ok = cycle_counter_ok && adc_init();
    timer_init();
    set_neutral_pwm();
    if (cycle_counter_ok) {
        run_foc_timing_self_test();
    } else {
        g_foc_self_test_cycles = 0U;
    }
    if (!cycle_counter_ok ||
        !position_accumulator_self_test() ||
        !electrical_zero_flip_self_test() ||
        !encoder_prediction_self_test() ||
        !motor_ntc_filter_self_test() ||
        !current_gain_scaling_self_test() ||
        !phase_voltage_centering_self_test() ||
        !speed_controller_ok) {
        trip_from_irq(MOTOR_FAULT_CALIBRATION);
    }
    if (!adc_ok) {
        trip_adc_from_irq(MOTOR_ADC_ERROR_INIT);
    }
    initialize_saved_parameters();
    initialize_arm_store();
    initialize_power_loss_detector();
}

bool motor_control_select_motor(motor_type_t motor_type)
{
    bool changed_motor=g_motor_profile->type!=motor_type;
    const motor_profile_t *profile = 0;
    for (uint32_t index = 0U;
         index < sizeof(g_motor_profiles) / sizeof(g_motor_profiles[0]);
         ++index) {
        if (g_motor_profiles[index].type == motor_type) {
            profile = &g_motor_profiles[index];
            break;
        }
    }
    if (profile == 0) {
        return false;
    }

    uint32_t primask = critical_enter();
    if (g_enable_request || ((TIM1->BDTR & TIM_BDTR_MOE) != 0U) ||
        ((TIM1->SR & TIM_SR_BIF) != 0U) ||
        (g_fault_flags != MOTOR_FAULT_NONE)) {
        critical_exit(primask);
        return false;
    }

    g_motor_confirmed = false;
    g_calibration_verified = false;
    g_performance_mode = false;
    g_current_pi_limit_permille = MOTOR_VOLTAGE_LIMIT_DEFAULT_PERMILLE;
    g_position_limits_enabled = false;
    g_position_min_counts = -MOTOR_POSITION_TARGET_LIMIT_COUNTS;
    g_position_max_counts = MOTOR_POSITION_TARGET_LIMIT_COUNTS;
    g_position_max_speed_rpm = motor_default_position_speed(motor_type);
    g_loop_config = (motor_loop_config_t)MOTOR_LOOP_CONFIG_DEFAULT;
    g_position_hold_config = motor_default_position_hold(motor_type);
    g_motor_profile = profile;
    g_profile_boot_enabled=false;g_profile_restore_pending=false;
    g_current_kp_q20_permille_per_ma = current_gain_for_bus(
        profile->nominal_current_kp_q20, g_current_gain_bus_mv);
    g_current_ki_q20_permille_per_ma_sample = current_gain_for_bus(
        profile->nominal_current_ki_q20, g_current_gain_bus_mv);
    g_control_mode = MOTOR_MODE_DISABLED;
    g_phase_accumulator = 0U;
    g_phase_increment = 0U;
    g_open_loop_modulation = 0U;
    g_open_loop_current_d_ma = 0;
    g_open_loop_current_d_ramped_ma = 0;
    g_open_loop_current_ramp_divider = 0U;
    g_encoder_zero_configured = false;
    g_encoder_zero_angle = 0U;
    g_encoder_tracking_valid = false;
    g_encoder_valid_samples = 0U;
    g_encoder_sample_pending = 0U;
    g_encoder_capture_pending = false;
    NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
    reset_encoder_velocity_filter();
    g_encoder_last_sample_tick = g_encoder_control_ticks;
    g_encoder_last_sample_cycle = TIM2->CNT;
    g_speed_divider = 0U;
    g_speed_mrpm = 0;
    g_target_speed_mrpm = 0;
    g_ramped_target_speed_mrpm = 0;
    g_direction_probe_current_ma = 0;
    if (changed_motor) { g_position_counts = 0; }
    g_target_position_counts = 0;
    g_position_error_counts = 0;
    g_position_speed_reference_mrpm = 0;
    reset_speed_controller();
    set_neutral_pwm();
    g_motor_confirmed = true;
    /* Switching profiles must not replenish a spent thermal/peak budget. */
    g_current_config = motor_default_current_config(motor_type);
    g_current_budget.cool_ms = 0U;
    critical_exit(primask);
    refresh_saved_calibration();
    restore_selected_parameters();
    arm_motor_t arm_motor;
    arm_motor_profile(&arm_motor);
    primask = critical_enter();
    joint_arm_set_motor(&g_arm, &arm_motor);
    /* Same motor again: the coordinates go on, and so does the arm zero (a
     * ZEROPOS this session already dropped it, the calibration after it set
     * it again). A new motor starts the coordinates over at 0. */
    if (changed_motor) { joint_arm_restore_zero(&g_arm, false); }
    critical_exit(primask);
    g_profile_restore_pending=g_profile_boot_enabled && g_saved_calibration_state==1U;
    return true;
}

void motor_control_set_open_loop(uint32_t phase_hz_milli,
                                 uint16_t modulation_permille)
{
    if (modulation_permille > 200U) {
        modulation_permille = 200U;
    }

    uint32_t primask = critical_enter();
    g_open_loop_modulation = modulation_permille;
    g_direction_probe_current_ma = 0;
    g_phase_increment = (uint32_t)(((uint64_t)phase_hz_milli << 32) /
                                   ((uint64_t)MOTOR_PWM_FREQUENCY_HZ * 1000ULL));
    g_control_mode = MOTOR_MODE_OPEN_LOOP;
    critical_exit(primask);
}

void motor_control_set_open_loop_current(uint32_t phase_hz_milli,
                                         int32_t current_d_ma)
{
    uint32_t primask = critical_enter();
    /* Alignment uses the continuous setting, independent of the speed-loop
     * peak allowance. Keep its existing hard limit as an additional bound. */
    int32_t limit_ma = g_current_config.continuous_ma;
    if (limit_ma > MOTOR_OPEN_LOOP_CURRENT_LIMIT_MA) {
        limit_ma = MOTOR_OPEN_LOOP_CURRENT_LIMIT_MA;
    }
    current_d_ma = clamp_i32(current_d_ma, -limit_ma, limit_ma);
    bool entering_current_mode =
        g_control_mode != MOTOR_MODE_OPEN_LOOP_CURRENT;
    g_open_loop_current_d_ma = current_d_ma;
    g_direction_probe_current_ma = 0;
    g_phase_increment = (uint32_t)(((uint64_t)phase_hz_milli << 32) /
                                   ((uint64_t)MOTOR_PWM_FREQUENCY_HZ * 1000ULL));
    g_control_mode = MOTOR_MODE_OPEN_LOOP_CURRENT;
    if (entering_current_mode) {
        g_open_loop_current_d_ramped_ma = 0;
        g_open_loop_current_ramp_divider = 0U;
        reset_current_controller();
    }
    critical_exit(primask);
}

void motor_control_set_open_loop_phase(uint16_t phase_u16)
{
    uint32_t primask = critical_enter();
    g_phase_accumulator = (uint32_t)phase_u16 << 16;
    critical_exit(primask);
}

bool motor_control_ready_to_start_without_encoder(void)
{
    return g_motor_confirmed && g_pb10_protection_armed &&
           g_current_offsets_ready &&
           (g_adc_offset_drift_samples < MOTOR_ADC_OFFSET_DRIFT_BLOCK_SAMPLES) &&
           g_vdda_valid && g_vref_stable && power_monitor_ready() &&
           motor_control_fault_is_clear();
}

bool motor_control_start_if_speed(int32_t target_mrpm)
{
    if (g_enable_request || g_arm_brake || target_mrpm == 0) { return false; }
    /* The vector uses the continuous setting (at most the motor's ceiling). */
    int32_t current_ma = g_current_config.continuous_ma;
    int32_t ceiling_ma = motor_type_current_max_ma(g_motor_profile->type);
    if (current_ma > ceiling_ma) { current_ma = ceiling_ma; }
    uint32_t primask = critical_enter();
    g_direction_probe_current_ma = 0;
    g_open_loop_current_d_ma = current_ma;
    g_open_loop_current_d_ramped_ma = 0;
    g_open_loop_current_ramp_divider = 0U;
    g_phase_accumulator = 0U;
    g_phase_increment = 0U;
    g_if_target_mrpm = target_mrpm;
    g_if_speed_mrpm = 0;
    g_if_align_ms = 0U;
    g_if_slip_count = 0U;
    g_control_mode = MOTOR_MODE_IF_SPEED;
    reset_current_controller();
    critical_exit(primask);
    g_if_enable_request = true;
    bool started = motor_control_set_enable(true);
    g_if_enable_request = false;
    if (!started) {
        primask = critical_enter();
        if (!g_enable_request) { g_control_mode = MOTOR_MODE_DISABLED; }
        critical_exit(primask);
    }
    return started;
}

bool motor_control_set_if_speed_target(int32_t target_mrpm)
{
    if (g_control_mode != MOTOR_MODE_IF_SPEED || !g_enable_request) { return false; }
    g_if_target_mrpm = target_mrpm;
    return true;
}

bool motor_control_configure_encoder(uint16_t zero_raw_angle)
{
    uint32_t primask = critical_enter();
    bool valid = g_motor_confirmed && g_encoder_valid && !g_encoder_no_magnet &&
                 (g_fault_flags == MOTOR_FAULT_NONE);
    if (!valid) {
        critical_exit(primask);
        return false;
    }

    g_encoder_zero_angle = zero_raw_angle & 0x3FFFU;
    g_encoder_zero_configured = true;
    g_encoder_tracking_valid = false;
    g_encoder_sample_pending = 0U;
    g_encoder_capture_pending = false;
    NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
    g_position_error_counts = position_error_from_target(g_target_position_counts, g_position_counts);
    g_position_speed_reference_mrpm = 0;
    reset_encoder_velocity_filter();
    g_encoder_last_sample_tick = g_encoder_control_ticks;
    g_encoder_last_sample_cycle = TIM2->CNT;
    g_speed_divider = 0U;
    g_speed_mrpm = 0;
    g_target_speed_mrpm = 0;
    g_ramped_target_speed_mrpm = 0;
    g_direction_probe_current_ma = 0;
    g_speed_measurement_history[0] = 0;
    g_speed_measurement_history[1] = 0;
    g_speed_measurement_history[2] = 0;
    g_speed_measurement_history_count = 0U;
    g_speed_measurement_history_index = 0U;
    reset_speed_controller();
    critical_exit(primask);
    return true;
}

bool motor_control_enter_direction_probe(int32_t current_q_ma)
{
    if (current_q_ma < -MOTOR_DIRECTION_PROBE_CURRENT_LIMIT_MA ||
        current_q_ma > MOTOR_DIRECTION_PROBE_CURRENT_LIMIT_MA) {
        return false;
    }

    uint32_t primask = critical_enter();
    bool ready = g_motor_confirmed && g_encoder_zero_configured &&
                 g_enable_request && g_encoder_valid &&
                 (g_fault_flags == MOTOR_FAULT_NONE) &&
                 power_monitor_ready();
    if (ready) {
        /* Startup direction checks obey the same continuous-current setting
         * as rotor alignment; a peak allowance must not raise this request. */
        int32_t limit_ma = g_current_config.continuous_ma;
        current_q_ma = clamp_i32(current_q_ma, -limit_ma, limit_ma);
        bool mode_changed = g_control_mode != MOTOR_MODE_DIRECTION_PROBE;
        g_control_mode = MOTOR_MODE_DIRECTION_PROBE;
        g_target_speed_mrpm = 0;
        g_ramped_target_speed_mrpm = 0;
        if (mode_changed) {
            reset_speed_controller();
        }
        g_direction_probe_current_ma = current_q_ma;
    }
    critical_exit(primask);
    return ready;
}

bool motor_control_flip_electrical_zero(void)
{
    uint32_t primask = critical_enter();
    bool ready = g_motor_confirmed && g_encoder_zero_configured &&
                 g_enable_request && g_encoder_valid &&
                 (g_fault_flags == MOTOR_FAULT_NONE) &&
                 (g_control_mode == MOTOR_MODE_DIRECTION_PROBE) &&
                 (g_direction_probe_current_ma == 0) &&
                 (g_current_q_reference_ma == 0);
    if (ready) {
        g_encoder_zero_angle = (uint16_t)(
            (g_encoder_zero_angle +
             g_motor_profile->half_electrical_counts) & 0x3FFFU);
        reset_current_controller();
    }
    critical_exit(primask);
    return ready;
}

bool motor_control_enter_speed_closed_loop(void)
{
    uint32_t primask = critical_enter();
    bool ready = g_motor_confirmed && g_encoder_zero_configured &&
                 g_enable_request && g_encoder_valid &&
                 (g_fault_flags == MOTOR_FAULT_NONE) &&
                 power_monitor_ready();
    if (ready) {
        bool mode_changed = g_control_mode != MOTOR_MODE_SPEED_CLOSED_LOOP;
        bool closed_loop_handoff =
            g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP;
        g_direction_probe_current_ma = 0;
        g_control_mode = MOTOR_MODE_SPEED_CLOSED_LOOP;
        if (mode_changed) {
            if (closed_loop_handoff) {
                /* The ramp, speed PI, current PI and measured velocity all
                 * belong to the same running cascade. Keep them continuous. */
                g_position_holding = false;
                g_speed_divider = 0U;
            } else {
                reset_speed_controller();
            }
        }
    }
    critical_exit(primask);
    return ready;
}

bool motor_control_enter_position_closed_loop(void)
{
    uint32_t primask = critical_enter();
    bool ready = g_motor_confirmed && g_encoder_zero_configured &&
                 g_enable_request && g_encoder_valid &&
                 (g_fault_flags == MOTOR_FAULT_NONE) &&
                 power_monitor_ready();
    if (ready) {
        bool mode_changed =
            g_control_mode != MOTOR_MODE_POSITION_CLOSED_LOOP;
        bool closed_loop_handoff =
            g_control_mode == MOTOR_MODE_SPEED_CLOSED_LOOP;
        g_direction_probe_current_ma = 0;
        g_control_mode = MOTOR_MODE_POSITION_CLOSED_LOOP;
        if (mode_changed) {
            if (closed_loop_handoff) {
                /* Retain the live speed/current state. The position loop only
                 * changes the ramp destination on its next scheduled update. */
                g_position_holding = false;
                g_speed_divider = 0U;
            } else {
                reset_speed_controller();
            }
        }
    }
    critical_exit(primask);
    return ready;
}

bool motor_control_enter_arm_mode(void)
{
    uint32_t primask = critical_enter();
    bool ready = g_motor_confirmed && g_encoder_zero_configured &&
                 g_enable_request && g_encoder_valid && !g_arm_brake &&
                 (g_fault_flags == MOTOR_FAULT_NONE) &&
                 power_monitor_ready();
    if (ready && (g_control_mode != MOTOR_MODE_ARM || !g_arm.running)) {
        bool handoff = g_control_mode == MOTOR_MODE_SPEED_CLOSED_LOOP ||
            g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP;
        g_direction_probe_current_ma = 0;
        if (g_control_mode == MOTOR_MODE_ARM) {
            /* already running the bridge: only restart the arm controller */
        } else if (handoff) {
            /* Keep the measured speed and the current PI continuous. */
            reset_speed_outer_state();
            g_speed_divider = 0U;
        } else {
            reset_speed_controller();
        }
        g_control_mode = MOTOR_MODE_ARM;
        arm_input_t in = arm_input();
        joint_arm_enter(&g_arm, &in);
    }
    critical_exit(primask);
    return ready;
}

static float arm_omega_now(void)
{
    return (float)g_speed_mrpm * (6.28318531f / 60000.0f) / (float)g_motor_profile->gear_ratio;
}

int motor_control_arm_request(arm_request_t request, int32_t target_mdeg)
{
    uint32_t primask = critical_enter();
    joint_arm_observe(&g_arm, g_position_counts, arm_omega_now());
    int result = joint_arm_request(&g_arm, request, target_mdeg);
    /* The arm hangs down only with the bridge off: from a running SPEED or
     * POSITION it may stand anywhere, so the stored zero stays. */
    if (g_enable_request || g_arm_brake) { g_arm.cal_from_rest = false; }
    critical_exit(primask);
    return result;
}

int motor_control_arm_swing(int32_t a_mdeg, int32_t b_mdeg)
{
    uint32_t primask = critical_enter();
    joint_arm_observe(&g_arm, g_position_counts, arm_omega_now());
    int result = joint_arm_swing(&g_arm, a_mdeg, b_mdeg);
    critical_exit(primask);
    return result;
}

void motor_control_arm_cancel(void)
{
    uint32_t primask = critical_enter();
    if (!g_arm.running) { g_arm.request = ARM_REQ_NONE; g_arm.cal_from_rest = false; }
    critical_exit(primask);
}

bool motor_control_arm_set_load(int32_t grams, int32_t millimeters)
{
    uint32_t primask = critical_enter();
    bool ok = joint_arm_set_load(&g_arm, grams, millimeters);
    critical_exit(primask);
    return ok;
}

bool motor_control_arm_set_config(const arm_config_t *config)
{
    uint32_t primask = critical_enter();
    bool ok = joint_arm_set_config(&g_arm, config);
    critical_exit(primask);
    return ok;
}

void motor_control_arm_forget(void)
{
    uint32_t primask = critical_enter();
    joint_arm_forget(&g_arm);
    critical_exit(primask);
}

bool motor_control_arm_active(void) { return g_control_mode == MOTOR_MODE_ARM && g_arm.running; }
bool motor_control_arm_braking(void) { return g_arm_brake; }
/* A failed calibration fit holds the arm and asks for STOP (damping brake). */
bool motor_control_arm_stop_wanted(void)
{
    return g_control_mode == MOTOR_MODE_ARM && g_arm.running && g_arm.stop_wanted;
}

void motor_control_arm_status(arm_status_t *status)
{
    uint32_t primask = critical_enter();
    joint_arm_observe(&g_arm, g_position_counts, arm_omega_now());
    joint_arm_status(&g_arm, status);
    critical_exit(primask);
}

void motor_control_arm_report(arm_report_t *report)
{
    uint32_t primask = critical_enter();
    joint_arm_report(&g_arm, report);
    critical_exit(primask);
}

void motor_control_arm_backlash_report(arm_bl_report_t *report)
{
    uint32_t primask = critical_enter();
    joint_arm_backlash_report(&g_arm, report);
    critical_exit(primask);
}

bool motor_control_arm_log(unsigned index, arm_log_t *entry, unsigned *count)
{
    uint32_t primask = critical_enter();
    *count = g_arm.log_count;
    bool ok = index < g_arm.log_count;
    if (ok) {
        unsigned oldest = (g_arm.log_head + ARM_LOG_SIZE - g_arm.log_count) % ARM_LOG_SIZE;
        *entry = g_arm.log[(oldest + index) % ARM_LOG_SIZE];
    }
    critical_exit(primask);
    return ok;
}

/* The arm obeys ICC/ICP like every mode: its limit is what the setting
 * allows with a fresh peak budget (ICP with a peak time, else ICC); the live
 * budget then holds it to ICC once the peak time is spent. */
static float arm_current_max(void)
{
    motor_current_budget_t fresh = {0U, 0U};
    return (float)motor_current_budget_limit(&g_current_config, &fresh) / 1000.0f;
}

static void refresh_arm_current(void) { joint_arm_set_current_max(&g_arm, arm_current_max()); }

static void arm_motor_profile(arm_motor_t *m)
{
    bool ue9017 = motor_type_is_ue9017(g_motor_profile->type);
    m->kt_motor = (ue9017 ? 0.16f : 0.15f) / 1.41421356f;
    m->r_phase = ue9017 ? 0.1845f : 0.55f;
    m->rotor_j = ue9017 ? 1.02e-4f : 2.9e-5f;  /* datasheets: 1.02 and 0.29 kg cm^2 */
    /* ICC/ICP, at most the motor's ceiling (UE9017 36 Arms, held to 40 A by
     * the board; UE6815 15 Arms = 21 A). Above the rated 17 A / 7 A it
     * heats: short runs. */
    m->i_max = arm_current_max();
    m->gear = g_motor_profile->gear_ratio;
    m->type = (uint8_t)g_motor_profile->type;
}

static void initialize_arm_store(void)
{
    static arm_record_t record;
    uint32_t uid[3];
    joint_arm_init(&g_arm);
    calibration_board_uid(uid);
    if (calibration_flash_supported() && arm_store_read(arm_flash_io(), &record)) {
        (void)joint_arm_import(&g_arm, &record.data, uid);
    }
}

/* Foreground: persist calibration / learning while the arm is still. */
static void service_arm_store(void)
{
    static arm_store_data_t data;
    if (!g_arm.save_pending || (int32_t)(g_milliseconds - g_arm_save_retry_ms) < 0 ||
        !calibration_flash_supported() || !position_flash_idle()) { return; }
    uint32_t uid[3];
    calibration_board_uid(uid);
    uint32_t primask = critical_enter();
    bool still = !g_arm.braking && (!g_arm.running ||
        ((g_arm.state == ARM_HOLDING || g_arm.state == ARM_CAL_FAILED) && g_arm.arrived &&
         !g_arm.traj_active && g_arm.request == ARM_REQ_NONE));
    if (still) {
        joint_arm_export(&g_arm, &data, uid);
        g_arm.save_pending = false;
        g_arm.moves_since_save = 0U;
    }
    critical_exit(primask);
    if (!still) { return; }
    if (!arm_store_write(arm_flash_io(), &data)) {
        g_arm.save_pending = true;
        g_arm_save_retry_ms = g_milliseconds + 5000U;
    }
}

void motor_control_set_speed_target(int32_t speed_mrpm)
{
    speed_mrpm = clamp_i32(speed_mrpm,
                           -(int32_t)motor_control_speed_limit_rpm() * 1000,
                           (int32_t)motor_control_speed_limit_rpm() * 1000);
    uint32_t primask = critical_enter();
    g_target_speed_mrpm = speed_mrpm;
    critical_exit(primask);
}

bool motor_control_position_target_valid(int64_t position)
{
    return position >= -MOTOR_POSITION_TARGET_LIMIT_COUNTS &&
        position <= MOTOR_POSITION_TARGET_LIMIT_COUNTS &&
        (!g_position_limits_enabled ||
         (position >= g_position_min_counts && position <= g_position_max_counts));
}

bool motor_control_set_position_target(int32_t position)
{
    uint32_t primask = critical_enter();
    bool valid = motor_control_position_target_valid(position);
    if (valid) {
        g_target_position_counts = position; g_position_reached_ms = 0;
        g_position_holding = false;
    }
    critical_exit(primask);
    return valid;
}

bool motor_control_set_position_limits(bool enabled, int32_t minimum, int32_t maximum)
{
    uint32_t primask = critical_enter();
    bool valid = !g_enable_request && !(TIM1->BDTR & TIM_BDTR_MOE) &&
        (!enabled || (minimum < maximum && minimum >= -MOTOR_POSITION_TARGET_LIMIT_COUNTS &&
         maximum <= MOTOR_POSITION_TARGET_LIMIT_COUNTS && g_position_counts >= minimum &&
         g_position_counts <= maximum));
    if (valid) {
        g_position_limits_enabled = enabled;
        g_position_min_counts = enabled ? minimum : -MOTOR_POSITION_TARGET_LIMIT_COUNTS;
        g_position_max_counts = enabled ? maximum : MOTOR_POSITION_TARGET_LIMIT_COUNTS;
    }
    critical_exit(primask);
    return valid;
}

bool motor_control_set_position_max_speed(uint16_t rpm)
{
    uint32_t primask = critical_enter();
    bool valid = rpm >= 1U && rpm <= motor_control_speed_limit_rpm() &&
        !g_enable_request && !(TIM1->BDTR & TIM_BDTR_MOE);
    if (valid) { g_position_max_speed_rpm = rpm; }
    critical_exit(primask);
    return valid;
}

bool motor_control_zero_position(void)
{
    uint32_t primask = critical_enter();
    bool valid = g_motor_confirmed && !g_enable_request && !(TIM1->BDTR & TIM_BDTR_MOE) &&
        !g_position_limits_enabled && g_encoder_valid && absolute_i32(g_speed_mrpm) < 1000;
    if (valid) {
        g_position_counts = 0; g_target_position_counts = 0; g_position_error_counts = 0;
        g_position_valid = true;
        joint_arm_invalidate_zero(&g_arm);
        reset_encoder_velocity_filter();
        reset_speed_measurement_filter();
    }
    critical_exit(primask);
    return valid;
}

bool motor_control_rezero_holding_position(void)
{
    /* CiA 402 homing (methods 35/37) while the position loop holds still:
     * position, target and the speed-measurement history shift together,
     * so the loop error and the measured speed stay continuous and the
     * bridge stays on. */
    uint32_t primask = critical_enter();
    bool valid = g_enable_request && g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP &&
        g_position_valid && !g_position_limits_enabled &&
        g_encoder_valid && absolute_i32(g_speed_mrpm) < 1000 &&
        g_fault_flags == MOTOR_FAULT_NONE;
    if (valid) {
        int64_t shift = g_position_counts;
        for (uint32_t i = 0U; i < MOTOR_SPEED_HISTORY_SIZE; ++i) {
            g_speed_position_history[i] -= shift;
        }
        g_position_counts = 0;
        g_target_position_counts = (int32_t)((int64_t)g_target_position_counts - shift);
        joint_arm_invalidate_zero(&g_arm);
    }
    critical_exit(primask);
    return valid;
}

bool motor_control_update_position_max_speed(uint16_t rpm)
{
    /* PVEL only scales the position-loop velocity clamp; the speed ramp
     * still limits acceleration, so it may change during a move. */
    if (rpm < 1U || rpm > motor_control_speed_limit_rpm()) { return false; }
    g_position_max_speed_rpm = rpm;
    return true;
}

uint16_t motor_control_speed_limit_rpm(void)
{
    /* Rated 2500 rpm unless PERF=1 opens the selected motor's maximum. */
    return motor_type_speed_limit_rpm(g_motor_profile->type, g_performance_mode);
}

bool motor_control_set_performance(bool enabled)
{
    uint32_t primask = critical_enter();
    bool valid = g_motor_confirmed && !g_enable_request && !(TIM1->BDTR & TIM_BDTR_MOE) &&
        g_fault_flags == MOTOR_FAULT_NONE;
    if (valid) {
        g_performance_mode = enabled;
        if (g_position_max_speed_rpm > motor_control_speed_limit_rpm()) {
            g_position_max_speed_rpm = motor_control_speed_limit_rpm();
        }
        /* Higher overmodulation levels are commissioning-only via VLIM.
         * PERF retains the verified ceiling until bench validation. */
        g_current_pi_limit_permille = enabled ? MOTOR_VOLTAGE_LINEAR_LIMIT_PERMILLE : 1000U;
        g_target_speed_mrpm = 0;
        reset_speed_controller();
    }
    critical_exit(primask);
    return valid;
}

bool motor_control_set_loop_config(const motor_loop_config_t *config)
{
    if (!motor_loop_config_valid(config)) { return false; }
    uint32_t primask = critical_enter();
    bool valid = g_motor_confirmed && !g_enable_request &&
        !(TIM1->BDTR & TIM_BDTR_MOE) && g_fault_flags == MOTOR_FAULT_NONE;
    if (valid) {
        g_loop_config = *config;
        reset_speed_controller();
    }
    critical_exit(primask);
    return valid;
}

void motor_control_get_loop_config(motor_loop_config_t *config)
{
    if (!config) { return; }
    uint32_t primask = critical_enter();
    *config = g_loop_config;
    critical_exit(primask);
}

bool motor_control_set_position_hold_config(const motor_position_hold_config_t *config)
{
    if (!motor_position_hold_config_valid(config)) { return false; }
    uint32_t primask = critical_enter();
    bool valid = g_motor_confirmed && !g_enable_request &&
        !(TIM1->BDTR & TIM_BDTR_MOE) && g_fault_flags == MOTOR_FAULT_NONE &&
        g_encoder_valid && g_speed_feedback_valid && absolute_i32(g_speed_mrpm) < 1000;
    if (valid) { g_position_hold_config = *config; reset_speed_controller(); }
    critical_exit(primask);
    return valid;
}

void motor_control_get_position_hold_config(motor_position_hold_config_t *config)
{
    if (!config) { return; }
    uint32_t primask = critical_enter();
    *config = g_position_hold_config;
    critical_exit(primask);
}

void motor_control_get_default_current_config(motor_current_config_t *config)
{
    if (!config) { return; }
    uint32_t primask = critical_enter();
    *config = motor_default_current_config(g_motor_profile->type);
    critical_exit(primask);
}

void motor_control_get_default_position_hold_config(motor_position_hold_config_t *config)
{
    if (!config) { return; }
    uint32_t primask = critical_enter();
    *config = motor_default_position_hold(g_motor_profile->type);
    critical_exit(primask);
}

bool motor_control_calibrated(void) { return g_calibration_verified && g_encoder_zero_configured; }
void motor_control_confirm_calibration(void) { g_calibration_verified = g_encoder_zero_configured; }

static bool configuration_stopped(void)
{
    return g_motor_confirmed && !g_enable_request && !(TIM1->BDTR & TIM_BDTR_MOE) &&
        !g_fault_flags && g_encoder_valid && g_speed_feedback_valid &&
        absolute_i32(g_speed_mrpm) < 1000;
}
static parameter_data_t current_parameters(void)
{
    parameter_data_t d={0};
    d.binding=0x03000000UL | MOTOR_CURRENT_SENSE_SHUNT_UOHM |
        (MOTOR_ENCODER_DIRECTION<0?0x00010000UL:0U);
    calibration_board_uid(d.uid);
    uint32_t primask=critical_enter();
    d.motor=(uint16_t)g_motor_profile->type;
    d.flags=(g_performance_mode?1U:0U)|(g_position_limits_enabled?2U:0U)|(g_profile_boot_enabled?4U:0U)|
        PARAMETER_FLAG_FULL_CURRENT;
    d.loops=g_loop_config; d.current=g_current_config;
    d.hold=g_position_hold_config;
    d.position_speed=g_position_max_speed_rpm;
    d.voltage_limit=g_current_pi_limit_permille;
    d.start_modulation=g_speed_start_modulation_permille;
    d.position_min=g_position_min_counts; d.position_max=g_position_max_counts;
    critical_exit(primask);
    return d;
}
static bool parameter_binding_matches(const parameter_data_t *d)
{
    parameter_data_t expected=current_parameters();
    return d->binding==expected.binding && !memcmp(d->uid,expected.uid,sizeof(d->uid));
}
static void refresh_saved_parameters(void)
{
    g_saved_parameter_state=0U;
    memset(&g_saved_parameters,0,sizeof(g_saved_parameters));
    if (!calibration_flash_supported()) { g_saved_parameter_state=3U; return; }
    if (!parameter_store_read(parameter_flash_io(),&g_saved_parameters)) { return; }
    g_saved_parameter_state=parameter_binding_matches(&g_saved_parameters.data) &&
        g_saved_parameters.data.motor==(uint16_t)g_motor_profile->type?1U:2U;
}
/* Caller holds the critical section and has validated state and full snapshot.
 * Never touches motor confirmation, enable, position, or electrical zero. */
static void apply_parameters(const parameter_data_t *d)
{
    g_profile_boot_enabled=(d->flags&4U)!=0;
    g_loop_config=d->loops; g_current_config=d->current;
    g_position_hold_config=motor_position_hold_config_valid(&d->hold)?d->hold:
        motor_default_position_hold((motor_type_t)d->motor);
    if (!(d->flags&PARAMETER_FLAG_FULL_CURRENT)) {
        /* Saved before the defaults became the motor's ceiling (when ICC/ICP
         * stopped at 4 A and the hold at HCUR): those were the old limits,
         * not a choice. Saved again, the values stay as they are. */
        g_current_config=motor_default_current_config((motor_type_t)d->motor);
        g_position_hold_config.current_ma=motor_default_position_hold((motor_type_t)d->motor).current_ma;
    }
    refresh_arm_current();
    g_performance_mode=(d->flags&1U)!=0;
    g_position_limits_enabled=(d->flags&2U)!=0;
    g_position_max_speed_rpm=d->position_speed;
    g_current_pi_limit_permille=d->voltage_limit;
    g_speed_start_modulation_permille=d->start_modulation;
    g_position_min_counts=d->position_min; g_position_max_counts=d->position_max;
    g_current_budget.cool_ms=0U; /* Do not replenish spent peak-current time. */
    reset_speed_controller(); reset_current_controller();
}
static bool saved_limits_allow_position(void)
{
    const parameter_data_t *d=&g_saved_parameters.data;
    return !(d->flags&2U) ||
        (g_position_counts>=d->position_min && g_position_counts<=d->position_max);
}
static void initialize_saved_parameters(void)
{
    refresh_saved_parameters();
    if ((g_saved_parameter_state!=1U && g_saved_parameter_state!=2U) ||
        !parameter_binding_matches(&g_saved_parameters.data)) { return; }
    uint32_t primask=critical_enter();
    /* Validated record motor IDs map to the fixed hardware profiles. */
    g_motor_profile=&g_motor_profiles[g_saved_parameters.data.motor-1U];
    g_current_kp_q20_permille_per_ma=current_gain_for_bus(
        g_motor_profile->nominal_current_kp_q20,g_current_gain_bus_mv);
    g_current_ki_q20_permille_per_ma_sample=current_gain_for_bus(
        g_motor_profile->nominal_current_ki_q20,g_current_gain_bus_mv);
    apply_parameters(&g_saved_parameters.data);
    /* Every reset needs a fresh MOTOR confirmation, even with a saved
     * profile; the profile then restores calibration after MOTOR. */
    g_motor_confirmed=false;
    critical_exit(primask);
    g_saved_parameter_state=1U;
    refresh_saved_calibration();
    g_profile_restore_pending=g_profile_boot_enabled && g_saved_calibration_state==1U;
}
static void restore_selected_parameters(void)
{
    refresh_saved_parameters();
    uint32_t primask=critical_enter();
    if (g_saved_parameter_state==1U && !g_enable_request &&
        !(TIM1->BDTR&TIM_BDTR_MOE) && !g_fault_flags && saved_limits_allow_position()) {
        apply_parameters(&g_saved_parameters.data);
    }
    critical_exit(primask);
}
uint32_t motor_control_saved_parameter_status(void) { return g_saved_parameter_state; }
uint32_t motor_control_saved_parameter_sequence(void)
{ return g_saved_parameter_state==1U || g_saved_parameter_state==2U?g_saved_parameters.sequence:0U; }
uint16_t motor_control_saved_parameter_motor(void)
{ return g_saved_parameter_state==1U || g_saved_parameter_state==2U?g_saved_parameters.data.motor:0U; }
bool motor_control_parameters_dirty(void)
{
    parameter_data_t d=current_parameters();
    /* FOCP v1 always stores the hold settings; no legacy record layout. */
    return g_saved_parameter_state!=1U ||
        memcmp(&d,&g_saved_parameters.data,sizeof(d))!=0;
}
bool motor_control_save_parameters(void)
{
    uint32_t primask=critical_enter();
    bool ready=configuration_stopped() && g_vdda_valid && g_vdda_mv>=2900U && g_vdda_mv<=3600U;
    parameter_data_t d=current_parameters();
    critical_exit(primask);
    if (!ready || !calibration_flash_supported() || !parameter_data_valid(&d)) { return false; }
    bool ok=parameter_store_write(parameter_flash_io(),&d);
    refresh_saved_parameters();
    return ok && g_saved_parameter_state==1U && !motor_control_parameters_dirty();
}
bool motor_control_profile_enabled(void) { return g_profile_boot_enabled; }
bool motor_control_save_profile(void)
{
    if (!configuration_stopped()) { return false; }
    bool previous=g_profile_boot_enabled;
    g_profile_boot_enabled=true;
    if (!motor_control_save_parameters()) { g_profile_boot_enabled=previous; return false; }
    return true; /* Explicit profile commissioning never enables PWM. */
}
bool motor_control_load_parameters(void)
{
    refresh_saved_parameters();
    uint32_t primask=critical_enter();
    bool ok=configuration_stopped() && g_saved_parameter_state==1U && saved_limits_allow_position();
    if (ok) { apply_parameters(&g_saved_parameters.data); }
    critical_exit(primask); return ok;
}
bool motor_control_default_parameters(void)
{
    parameter_data_t d=current_parameters();
    d.flags=(g_profile_boot_enabled?4U:0U)|PARAMETER_FLAG_FULL_CURRENT;
    d.loops=(motor_loop_config_t)MOTOR_LOOP_CONFIG_DEFAULT;
    d.hold=motor_default_position_hold((motor_type_t)d.motor);
    d.current=motor_default_current_config((motor_type_t)d.motor);
    d.position_speed=motor_default_position_speed((motor_type_t)d.motor);
    d.voltage_limit=MOTOR_VOLTAGE_LIMIT_DEFAULT_PERMILLE;
    d.start_modulation=MOTOR_SPEED_START_MOD_DEFAULT_PERMILLE;
    d.position_min=-MOTOR_POSITION_TARGET_LIMIT_COUNTS;
    d.position_max=MOTOR_POSITION_TARGET_LIMIT_COUNTS;
    uint32_t primask=critical_enter();
    bool ok=configuration_stopped() && parameter_data_valid(&d);
    if (ok) { apply_parameters(&d); }
    critical_exit(primask); return ok;
}

bool motor_control_set_current_config(const motor_current_config_t *config)
{
    uint32_t primask = critical_enter();
    bool ok = motor_current_config_fits(config, motor_type_current_max_ma(g_motor_profile->type)) &&
        configuration_stopped();
    if (ok) {
        g_current_config = *config;
        /* Changing settings cannot reset peak use or bypass the recovery wait. */
        g_current_budget.cool_ms = 0U;
        reset_speed_controller();
        refresh_arm_current();
    }
    critical_exit(primask);
    return ok;
}
void motor_control_get_current_config(motor_current_config_t *config, uint16_t *used_ms)
{
    uint32_t primask = critical_enter();
    *config = g_current_config;
    *used_ms = g_current_budget.used_ms;
    critical_exit(primask);
}
static calibration_data_t calibration_identity(void)
{
    calibration_data_t data = {0};
    /* Bump binding revision for any angle/phase-mapping algorithm change. */
    data.binding = 0x02000000UL | MOTOR_CURRENT_SENSE_SHUNT_UOHM;
    if (MOTOR_WIRING_UVW) { data.binding |= 0x00020000UL; }
    calibration_board_uid(data.uid);
    data.motor_type = (uint16_t)g_motor_profile->type;
    data.poles = g_motor_profile->pole_pairs;
    data.gear = 0U; /* Reserved: output gearing is a host display preference. */
    data.direction = MOTOR_ENCODER_DIRECTION;
    return data;
}
static void refresh_saved_calibration(void)
{
    g_saved_calibration_state = 0U;
    if (!calibration_flash_supported()) { g_saved_calibration_state = 3U; return; }
    if (!calibration_store_read(calibration_flash_io(), &g_saved_calibration) ||
        !g_saved_calibration.data.valid) { return; }
    calibration_data_t expected = calibration_identity();
    expected.valid = 1U;
    expected.zero = g_saved_calibration.data.zero;
    expected.gear = g_saved_calibration.data.gear; /* Read legacy records without binding electrical zero to gearing. */
    g_saved_calibration_state = memcmp(&expected, &g_saved_calibration.data, sizeof(expected)) ? 2U : 1U;
}
uint32_t motor_control_saved_calibration_status(void) { return g_saved_calibration_state; }
uint16_t motor_control_saved_calibration_zero(void)
{
    return g_saved_calibration_state == 1U ? g_saved_calibration.data.zero : 0U;
}
bool motor_control_save_calibration(void)
{
    uint32_t primask = critical_enter();
    bool ready = configuration_stopped() && motor_control_calibrated() &&
        g_vdda_valid && g_vdda_mv >= 2900U && g_vdda_mv <= 3600U;
    calibration_data_t data = calibration_identity();
    data.zero = g_encoder_zero_angle;
    data.valid = 1U;
    critical_exit(primask);
    if (!ready || !calibration_flash_supported()) { return false; }
    bool ok = calibration_store_write(calibration_flash_io(), &data);
    refresh_saved_calibration();
    return ok && g_saved_calibration_state == 1U;
}
bool motor_control_restore_calibration(void)
{
    refresh_saved_calibration();
    uint32_t primask = critical_enter();
    bool ok = configuration_stopped() && g_saved_calibration_state == 1U &&
        g_current_offsets_ready && g_encoder_valid_samples >= MOTOR_ENCODER_START_VALID_SAMPLES;
    if (ok) {
        g_encoder_zero_angle = g_saved_calibration.data.zero;
        g_encoder_zero_configured = true;
        g_calibration_verified = true;
        reset_speed_controller();
    }
    critical_exit(primask);
    return ok; /* Never enables PWM or changes the mechanical coordinate. */
}
bool motor_control_clear_calibration(void)
{
    uint32_t primask = critical_enter();
    bool ready = configuration_stopped() && g_vdda_valid &&
        g_vdda_mv >= 2900U && g_vdda_mv <= 3600U;
    critical_exit(primask);
    if (!ready || !calibration_flash_supported()) { return false; }
    calibration_data_t tombstone = calibration_identity();
    bool ok = calibration_store_write(calibration_flash_io(), &tombstone);
    if (ok) {
        primask = critical_enter();
        g_calibration_verified = false;
        g_encoder_zero_configured = false;
        critical_exit(primask);
    }
    refresh_saved_calibration();
    return ok && g_saved_calibration_state == 0U;
}
void motor_control_host_heartbeat(void) { g_host_age_ms = 0U; }

bool motor_control_set_host_timeout(uint16_t timeout_ms)
{
    if (timeout_ms < 50U || timeout_ms > MOTOR_HOST_TIMEOUT_MS || g_enable_request) { return false; }
    g_host_timeout_ms=timeout_ms;
    return true;
}


bool motor_control_set_speed_start_modulation(uint16_t modulation_permille)
{
    if ((modulation_permille < MOTOR_SPEED_START_MOD_MIN_PERMILLE) ||
        (modulation_permille > MOTOR_SPEED_START_MOD_MAX_PERMILLE)) {
        return false;
    }

    uint32_t primask = critical_enter();
    bool pwm_off = !g_enable_request &&
                   ((TIM1->BDTR & TIM_BDTR_MOE) == 0U);
    if (pwm_off) {
        g_speed_start_modulation_permille = modulation_permille;
        reset_speed_controller();
    }
    critical_exit(primask);
    return pwm_off;
}

bool motor_control_set_voltage_limit(uint16_t limit_permille)
{
    uint16_t maximum = motor_type_voltage_limit_permille(g_motor_profile->type, g_performance_mode);
    if ((limit_permille < MOTOR_CURRENT_PI_LIMIT_MIN_PERMILLE) ||
        (limit_permille > maximum)) {
        return false;
    }

    uint32_t primask = critical_enter();
    if (!g_motor_confirmed || g_enable_request ||
        (TIM1->BDTR & TIM_BDTR_MOE) != 0U || g_fault_flags != MOTOR_FAULT_NONE) {
        critical_exit(primask);
        return false;
    }
    g_current_pi_limit_permille = limit_permille;
    reset_current_controller();
    critical_exit(primask);
    return true;
}

bool motor_control_set_enable(bool enable)
{
    /* IFSPEED runs without the encoder: no valid position is needed. */
    bool encoder_free = enable && g_if_enable_request;
    if (enable && !g_enable_request && (encoder_free ?
        !motor_control_ready_to_start_without_encoder() :
        (!motor_control_ready_to_start() || !g_position_valid || g_position_power_lost))) {
        return false;
    }
    uint32_t primask = critical_enter();
    bool ready = (encoder_free ||
                  (g_position_valid && !g_position_power_lost &&
                   (g_encoder_valid_samples >= MOTOR_ENCODER_START_VALID_SAMPLES))) &&
                 g_motor_confirmed && g_current_offsets_ready &&
                 g_pb10_protection_armed &&
                 (g_adc_offset_drift_samples <
                  MOTOR_ADC_OFFSET_DRIFT_BLOCK_SAMPLES) &&
                 g_vdda_valid &&
                 g_vref_stable &&
                 ((GPIOB->IDR & MOTOR_FAULT_PIN) != 0U) &&
                 (g_fault_flags == MOTOR_FAULT_NONE) &&
                 power_monitor_ready();

    if (enable && !ready) {
        critical_exit(primask);
        return false;
    }

    bool arm_brake = !enable && (g_arm_brake ||
        (g_control_mode == MOTOR_MODE_ARM && g_enable_request && !g_fault_flags));
    if (!enable && !arm_brake && (g_control_mode == MOTOR_MODE_ARM || g_arm.request)) {
        joint_arm_leave(&g_arm, true);
    }
    if (arm_brake && !g_arm_brake) { arm_brake_begin(false); }
    /* The arm is still sinking: neutral PWM would short real current into
     * the run-zero measurement. Keep the offsets of the run before the brake. */
    bool from_brake = enable && !g_enable_request && g_arm_brake;
    if (enable && g_arm_brake) {
        g_arm_brake = false;
        g_arm_brake_static = false;
        joint_arm_brake_end(&g_arm);
    }
    g_enable_request = enable;
    if (!enable && arm_brake) {
        g_control_mode = MOTOR_MODE_DISABLED;
        g_target_speed_mrpm = 0;
        g_ramped_target_speed_mrpm = 0;
        g_target_position_counts = 0;
        g_position_error_counts = 0;
        g_position_speed_reference_mrpm = 0;
        reset_speed_outer_state();
    } else if (!enable) {
        g_control_mode = MOTOR_MODE_DISABLED;
        g_direction_probe_current_ma = 0;
        g_target_speed_mrpm = 0;
        g_ramped_target_speed_mrpm = 0;
        g_target_position_counts = 0;
        g_position_error_counts = 0;
        g_position_speed_reference_mrpm = 0;
        g_open_loop_current_d_ramped_ma = 0;
        g_open_loop_current_ramp_divider = 0U;
        g_current_trip_samples = 0U;
        g_current_trip_blanking_samples = 0U;
        reset_dual_adc_median5(g_adc_u_offset_history,
                               g_adc_v_offset_history,
                               &g_adc_offset_history_index,
                               &g_adc_offset_history_count);
        reset_speed_controller();
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        set_neutral_pwm();
    } else {
        reset_current_filter_history();
        g_open_loop_current_d_ramped_ma = 0;
        g_open_loop_current_ramp_divider = 0U;
        g_current_trip_samples = 0U;
        g_adc_windows[g_adc_window_active_index].overcurrent_qualifier_peak =
            0U;
        if (from_brake) {
            g_current_trip_blanking_samples = MOTOR_CURRENT_FILTER_PRIME_SAMPLES;
            clear_overcurrent_trip_snapshot();
            TIM1->SR &= ~TIM_SR_BIF;
            critical_exit(primask);
            return true;
        }
        g_adc_u_run_offset = g_adc_u_offset;
        g_adc_v_run_offset = g_adc_v_offset;
        g_pwm_on_u_offset_sum = 0U;
        g_pwm_on_v_offset_sum = 0U;
        g_pwm_on_u_offset_sum_squares = 0U;
        g_pwm_on_v_offset_sum_squares = 0U;
        g_pwm_on_u_offset_min = 0xFFFFU;
        g_pwm_on_u_offset_max = 0U;
        g_pwm_on_v_offset_min = 0xFFFFU;
        g_pwm_on_v_offset_max = 0U;
        g_pwm_on_offset_samples = 0U;
        g_pwm_on_u_span_mv = 0U;
        g_pwm_on_v_span_mv = 0U;
        g_pwm_on_u_rms_counts = 0U;
        g_pwm_on_v_rms_counts = 0U;
        g_pwm_on_u_shift_mv = 0U;
        g_pwm_on_v_shift_mv = 0U;
        reset_dual_adc_median5(g_pwm_zero_u_history,
                               g_pwm_zero_v_history,
                               &g_pwm_zero_history_index,
                               &g_pwm_zero_history_count);
        g_current_trip_blanking_samples =
            MOTOR_CURRENT_TRIP_BLANKING_SAMPLES;
        clear_overcurrent_trip_snapshot();
        set_neutral_pwm();
        TIM1->SR &= ~TIM_SR_BIF;
    }
    critical_exit(primask);
    return true;
}

bool motor_control_ready_to_start(void)
{
    return g_position_valid && !g_position_power_lost &&
           g_motor_confirmed && g_pb10_protection_armed &&
           g_current_offsets_ready &&
           (g_adc_offset_drift_samples <
            MOTOR_ADC_OFFSET_DRIFT_BLOCK_SAMPLES) &&
           g_vdda_valid &&
           g_vref_stable &&
           (g_encoder_valid_samples >= MOTOR_ENCODER_START_VALID_SAMPLES) &&
           power_monitor_ready() &&
           motor_control_fault_is_clear();
}

bool motor_control_fault_is_clear(void)
{
    return ((GPIOB->IDR & MOTOR_FAULT_PIN) != 0U) &&
           (g_fault_flags == MOTOR_FAULT_NONE);
}

void motor_control_latch_fault(uint32_t fault_flags)
{
    uint32_t primask = critical_enter();
    trip_from_irq(fault_flags);
    critical_exit(primask);
}

void motor_control_latch_calibration_fault(uint32_t reason)
{
    uint32_t primask = critical_enter();
    if (!g_fault_flags) { g_fault_snapshot.calibration_reason = reason; }
    trip_from_irq(MOTOR_FAULT_CALIBRATION);
    critical_exit(primask);
}

/* A COMM trip only means the host stopped talking: trip_from_irq() already
 * turned the bridge off, dropped the enable request and the loops' state, and
 * the snapshot holds nothing but this event. The sensors, ADC offsets, motor
 * selection and calibration were never touched, so they stay. What a fresh
 * boot would have is restored here: no fault, no snapshot, an expired host
 * heartbeat with the default timeout, zeroed monitor counters and idle
 * controllers. The trip cleared the calibration check; as at boot, a saved
 * calibration (PROFILE=1) is restored, replacing any unsaved zero found this
 * session; without one the next start runs the direction check. The current
 * budget is not refilled:
 * it measures real use, and STOP / START never replenished it either. */
bool motor_control_clear_comm_fault(void)
{
    uint32_t primask = critical_enter();
    bool ok = g_fault_flags == MOTOR_FAULT_COMMUNICATION && !g_enable_request && !g_arm_brake &&
        g_control_mode == MOTOR_MODE_DISABLED && (TIM1->BDTR & TIM_BDTR_MOE) == 0U &&
        (TIM1->SR & TIM_SR_BIF) == 0U && (GPIOB->IDR & MOTOR_FAULT_PIN) != 0U;
    if (ok) {
        if (g_arm.running || g_arm.request != ARM_REQ_NONE) { joint_arm_leave(&g_arm, true); }
        g_target_speed_mrpm = 0;
        g_ramped_target_speed_mrpm = 0;
        g_target_position_counts = 0;
        g_position_error_counts = 0;
        g_position_speed_reference_mrpm = 0;
        g_direction_probe_current_ma = 0;
        g_open_loop_current_d_ramped_ma = 0;
        g_open_loop_current_ramp_divider = 0U;
        g_current_trip_samples = 0U;
        reset_speed_controller();
        g_host_age_ms = MOTOR_HOST_TIMEOUT_MS;
        g_host_timeout_ms = MOTOR_HOST_TIMEOUT_MS;
        g_stall_ms = g_overspeed_ms = g_thermal_ms = 0;
        g_calibration_verified = false;
        /* As after a reset: a saved calibration (PROFILE=1) comes back, so a
         * heavy load need not pass the start-up calibration again. */
        g_profile_restore_pending = g_profile_boot_enabled && g_saved_calibration_state == 1U;
        g_fault_snapshot = (joint_fault_snapshot_t){0};
        g_fault_flags = MOTOR_FAULT_NONE;
    }
    critical_exit(primask);
    return ok;
}

static void service_saved_profile(void)
{
    if (g_profile_restore_pending && configuration_stopped() && g_current_offsets_ready &&
        g_encoder_valid_samples>=MOTOR_ENCODER_START_VALID_SAMPLES) {
        g_profile_restore_pending=false;
        (void)motor_control_restore_calibration();
    }
}

static void initialize_power_loss_detector(void)
{
    RCC->APB1ENR1|=RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;
    PWR->CR2=(PWR->CR2 & ~PWR_CR2_PLS)|PWR_CR2_PLS_LEV6|PWR_CR2_PVDE;
    EXTI->RTSR1|=EXTI_RTSR1_RT16; /* PVDO rises as VDD falls. */
    EXTI->FTSR1&=~EXTI_FTSR1_FT16;
    EXTI->PR1=EXTI_PR1_PIF16;
    EXTI->IMR1|=EXTI_IMR1_IM16;
    NVIC_SetPriority(PVD_PVM_IRQn,1U);
    NVIC_EnableIRQ(PVD_PVM_IRQn);
}
static void service_position(void)
{
    /* The coordinates count from where the encoder first read after power-up
     * (0 there); they become usable once the motor is confirmed. */
    if (g_position_valid || g_position_power_lost || !g_motor_confirmed || !g_encoder_valid ||
        g_encoder_valid_samples<MOTOR_ENCODER_START_VALID_SAMPLES) { return; }
    uint32_t primask=critical_enter();
    g_position_valid=true;
    /* The stored arm zero belongs to the coordinates of an earlier power-up. */
    joint_arm_restore_zero(&g_arm, false);
    critical_exit(primask);
}
void PVD_PVM_IRQHandler(void)
{
    if (!(EXTI->PR1 & EXTI_PR1_PIF16)) { return; }
    EXTI->PR1=EXTI_PR1_PIF16;
    if (!(PWR->SR2 & PWR_SR2_PVDO) || g_position_power_lost) { return; }
    TIM1->BDTR&=~TIM_BDTR_MOE;
    g_enable_request=false; g_position_power_lost=true;
    /* Once VDD has dipped, only reset may re-arm the motor. The host and
     * reconnect paths cannot restart it. */
}

bool motor_control_position_valid(void) { return g_position_valid; }
bool motor_control_power_loss_latched(void) { return g_position_power_lost; }

void motor_control_service(void)
{
    service_completed_power_monitor();
    bool abort_power_monitor = false;
    uint32_t power_trip_fault = MOTOR_FAULT_NONE;
    uint32_t primask = critical_enter();
    if (g_power_monitor_conversion_active && monitor_result_expired()) {
        if(g_mon_done_in_time)++g_mon_late;else ++g_mon_no_done;
        g_power_monitor_conversion_active = false;
        g_power_monitor_conversion_age_ms = 0U;
        g_power_monitor_adc1_done = false;
        g_power_monitor_adc2_done = false;
        g_power_monitor_motor_ntc_active = false;
        g_power_monitor_due = false;
        g_power_monitor_valid = false;
        g_power_monitor_good_samples = 0U;
        if (g_power_monitor_bad_samples < 0xFFU) {
            ++g_power_monitor_bad_samples;
        }
        g_power_fault_flags |= MOTOR_POWER_STATUS_TIMEOUT;
        g_adc_error_flags |= MOTOR_ADC_ERROR_POWER_MONITOR;
        abort_power_monitor = true;
    }

    if (g_power_monitor_age_ms > MOTOR_POWER_MONITOR_TIMEOUT_MS) {
        if(!g_mon_stale_episode){++g_mon_stale;g_mon_stale_episode=true;}
        bool was_timeout =
            (g_power_fault_flags & MOTOR_POWER_STATUS_TIMEOUT) != 0U;
        g_power_monitor_valid = false;
        g_power_monitor_good_samples = 0U;
        g_power_fault_flags |= MOTOR_POWER_STATUS_TIMEOUT;
        g_adc_error_flags |= MOTOR_ADC_ERROR_POWER_MONITOR;
        if (!was_timeout && (g_power_monitor_bad_samples < 0xFFU)) {
            ++g_power_monitor_bad_samples;
        }
    }

    if (bridge_active() &&
        (g_power_monitor_bad_samples >= MOTOR_POWER_BAD_SAMPLE_LIMIT) &&
        (g_fault_flags == MOTOR_FAULT_NONE) &&
        ((g_power_fault_flags & ~MOTOR_POWER_TEMPERATURE_FLAGS) !=
         MOTOR_POWER_STATUS_NONE)) {
        power_trip_fault = MOTOR_FAULT_POWER;
    }
    critical_exit(primask);

    if (abort_power_monitor) {
        stop_active_injected_conversion(ADC1);
        stop_active_injected_conversion(ADC2);
        ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC | ADC_ISR_JQOVF;
        ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC | ADC_ISR_JQOVF;
    }
    if (power_trip_fault != MOTOR_FAULT_NONE) {
        motor_control_latch_fault(power_trip_fault);
    }

    if (g_vref_adc_ready && g_vref_conversion_active &&
        ((ADC3->ISR & ADC_ISR_EOC) != 0U)) {
        uint16_t raw_vrefint = (uint16_t)ADC3->DR;
        ADC3->ISR = ADC_ISR_EOS;

        uint32_t vdda_mv = 0U;
        if ((raw_vrefint != 0U) && (g_vrefint_cal != 0U) &&
            (g_vrefint_cal != 0xFFFFU)) {
            vdda_mv = (MOTOR_VREFINT_CAL_VDDA_MV * g_vrefint_cal +
                       (raw_vrefint / 2U)) / raw_vrefint;
        }

        uint32_t current_gain_q16 = 0U;
        if ((vdda_mv >= MOTOR_VDDA_MIN_MV) &&
            (vdda_mv <= MOTOR_VDDA_MAX_MV)) {
            uint64_t numerator = (uint64_t)vdda_mv * 1000000ULL * 65536ULL;
            uint64_t denominator = (uint64_t)MOTOR_ADC_FULL_SCALE *
                                   MOTOR_CURRENT_SENSE_UV_PER_A;
            current_gain_q16 = (uint32_t)((numerator + (denominator / 2ULL)) /
                                          denominator);
        }

        uint32_t primask = critical_enter();
        g_vrefint_adc = raw_vrefint;
        g_vdda_mv = (vdda_mv <= 0xFFFFUL) ? (uint16_t)vdda_mv : 0U;
        g_vdda_valid = (vdda_mv >= MOTOR_VDDA_MIN_MV) &&
                       (vdda_mv <= MOTOR_VDDA_MAX_MV);
        g_current_ma_per_code_q16 = current_gain_q16;
        g_vref_age_ms = 0U;
        g_vref_conversion_active = false;

        if (!g_vdda_valid) {
            if (g_vref_invalid_samples < 0xFFU) {
                ++g_vref_invalid_samples;
            }
            g_vref_stable = false;
            g_vref_stable_samples = 0U;
            g_vref_stable_min_mv = 0xFFFFU;
            g_vref_stable_max_mv = 0U;
            g_vref_stable_span_mv = 0U;
            reset_current_offset_calibration();
        } else {
            g_vref_invalid_samples = 0U;
            if (!g_vref_stable) {
                uint16_t measured_mv = (uint16_t)vdda_mv;
                if (g_vref_stable_samples == 0U) {
                    g_vref_stable_min_mv = measured_mv;
                    g_vref_stable_max_mv = measured_mv;
                    g_vref_stable_samples = 1U;
                } else {
                    if (measured_mv < g_vref_stable_min_mv) {
                        g_vref_stable_min_mv = measured_mv;
                    }
                    if (measured_mv > g_vref_stable_max_mv) {
                        g_vref_stable_max_mv = measured_mv;
                    }
                    g_vref_stable_span_mv =
                        (uint16_t)(g_vref_stable_max_mv -
                                   g_vref_stable_min_mv);

                    if (g_vref_stable_span_mv >
                        MOTOR_VREF_STABLE_MAX_SPAN_MV) {
                        g_vref_stable_samples = 1U;
                        g_vref_stable_min_mv = measured_mv;
                        g_vref_stable_max_mv = measured_mv;
                        g_vref_stable_span_mv = 0U;
                        reset_current_offset_calibration();
                    } else if (g_vref_stable_samples <
                               MOTOR_VREF_STABLE_SAMPLES) {
                        ++g_vref_stable_samples;
                    }
                }

                if (g_vref_stable_samples >= MOTOR_VREF_STABLE_SAMPLES) {
                    g_vref_stable = true;
                    reset_current_offset_calibration();
                }
            }
        }
        critical_exit(primask);

        if (!g_vdda_valid &&
            (g_vref_invalid_samples >= MOTOR_VREF_INVALID_TRIP_SAMPLES) &&
            ((g_fault_flags & MOTOR_FAULT_ADC) == 0U)) {
            uint32_t primask = critical_enter();
            trip_adc_from_irq(MOTOR_ADC_ERROR_VREF_RANGE);
            critical_exit(primask);
        }
    }

    if (g_vref_adc_ready &&
        (g_vref_age_ms > MOTOR_VREF_TIMEOUT_MS) &&
        ((g_fault_flags & MOTOR_FAULT_ADC) == 0U)) {
        uint32_t primask = critical_enter();
        g_vdda_valid = false;
        g_vref_stable = false;
        g_vref_stable_samples = 0U;
        g_vref_stable_span_mv = 0U;
        g_current_ma_per_code_q16 = 0U;
        reset_current_offset_calibration();
        trip_adc_from_irq(MOTOR_ADC_ERROR_VREF_TIMEOUT);
        critical_exit(primask);
    }

    if ((GPIOB->IDR & MOTOR_FAULT_PIN) == 0U) {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        if (g_pb10_protection_armed && bridge_active()) {
            motor_control_latch_fault(MOTOR_FAULT_BREAK);
        }
    }
    service_saved_profile();
    service_position();
    service_arm_store();
}

void motor_control_set_encoder_sampling(bool enabled)
{
    uint32_t primask = critical_enter();
    g_encoder_sampling_enabled = enabled;
    g_encoder_sample_pending = 0U;
    g_encoder_capture_pending = false;
    g_encoder_sample_divider = 0U;
    NVIC_ClearPendingIRQ(TIM6_DAC_IRQn);
    critical_exit(primask);
}

bool motor_control_get_feedback(motor_feedback_t *feedback)
{
    if (feedback == 0) { return false; }

    motor_feedback_wide_snapshot_t wide_snapshot;
    uint32_t encoder_sample_interval_cycles;
    uint32_t encoder_sample_max_interval_cycles;

    /* Aligned values up to 32 bits are atomic on Cortex-M4 and telemetry can
     * tolerate fields from adjacent control ticks. Mask interrupts only for
     * the three values that would otherwise permit a torn 64-bit read. */
    uint32_t primask = critical_enter();
    wide_snapshot.position_counts = g_position_counts;
    wide_snapshot.position_error_counts = g_position_error_counts;
    wide_snapshot.speed_integrator_accumulator =
        g_speed_integrator_accumulator;
    feedback->fault_snapshot = g_fault_snapshot;
    critical_exit(primask);

    feedback->mode = g_control_mode;
    feedback->motor_type = g_motor_profile->type;
    feedback->motor_confirmed = g_motor_confirmed;
    feedback->gear_ratio = g_motor_profile->gear_ratio;
    feedback->pole_pairs = g_motor_profile->pole_pairs;
    feedback->performance_mode = g_performance_mode;
    feedback->overmodulation_enabled = overmodulation_enabled();
    feedback->speed_limit_rpm = motor_control_speed_limit_rpm();
    feedback->calibrated = motor_control_calibrated();
    feedback->position_reached = g_position_reached_ms >= 150U;
    feedback->position_holding = g_position_holding;
    feedback->position_limits_enabled = g_position_limits_enabled;
    feedback->position_min_counts = g_position_min_counts;
    feedback->position_max_counts = g_position_max_counts;
    feedback->position_max_speed_rpm = g_position_max_speed_rpm;
    feedback->host_age_ms = g_host_age_ms;
    feedback->enabled = g_enable_request;
    feedback->fault_input_high =
        (GPIOB->IDR & MOTOR_FAULT_PIN) != 0U;
    feedback->pwm_main_output_enabled =
        (TIM1->BDTR & TIM_BDTR_MOE) != 0U;
    feedback->pwm_break_flag = (TIM1->SR & TIM_SR_BIF) != 0U;
    feedback->current_offsets_ready = g_current_offsets_ready;
    feedback->encoder_valid = g_encoder_valid;
    feedback->encoder_no_magnet = g_encoder_no_magnet;
    feedback->encoder_raw_angle = g_encoder_raw_angle;
    feedback->encoder_zero_angle = g_encoder_zero_angle;

    int32_t prediction_cycles = 0;
    if (g_encoder_tracking_valid) {
        prediction_cycles = (int32_t)(TIM2->CNT -
                                      g_encoder_last_sample_cycle);
    }
    prediction_cycles = clamp_i32(
        prediction_cycles,
        -(int32_t)MOTOR_ENCODER_PREDICTION_MAX_CYCLES,
        (int32_t)MOTOR_ENCODER_PREDICTION_MAX_CYCLES);
    int32_t predicted_delta_counts = encoder_predicted_delta_counts_signed(
        g_encoder_velocity_counts_per_cycle_q24,
        prediction_cycles);
    feedback->electrical_angle_u16 = electrical_angle_from_raw(
        (int32_t)feedback->encoder_raw_angle + predicted_delta_counts,
        feedback->encoder_zero_angle);

    feedback->adc_u = g_latest_sample.u;
    feedback->adc_v = g_latest_sample.v;
    feedback->adc_v_late = g_adc_v_late_raw;
    feedback->adc_w_measured = g_adc_w_measured_raw;
    feedback->adc_pair_fault_sequence = g_adc_pair_fault_sequence;
    feedback->adc_pair_fault_dma_flags = g_adc_pair_fault_dma_flags;
    feedback->adc_pair_fault_adc1 = g_adc_pair_fault_adc1;
    feedback->adc_pair_fault_adc2 = g_adc_pair_fault_adc2;
    feedback->adc_pair_fault_remaining = g_adc_pair_fault_remaining;
    feedback->adc_pair_fault_timer = g_adc_pair_fault_timer;
    feedback->adc_pair_fault_reason = g_adc_pair_fault_reason;
    feedback->adc_pair_fault_monitor = g_adc_pair_fault_monitor;
    feedback->adc_pair_fault_timer_cr1 = g_adc_pair_fault_timer_cr1;
    feedback->adc_u_offset = g_adc_u_offset;
    feedback->adc_v_offset = g_adc_v_offset;
    feedback->adc_u_run_offset = g_adc_u_run_offset;
    feedback->adc_v_run_offset = g_adc_v_run_offset;
    feedback->pwm_on_offset_samples = g_pwm_on_offset_samples;
    feedback->pwm_on_u_span_mv = g_pwm_on_u_span_mv;
    feedback->pwm_on_v_span_mv = g_pwm_on_v_span_mv;
    feedback->pwm_on_u_rms_counts = g_pwm_on_u_rms_counts;
    feedback->pwm_on_v_rms_counts = g_pwm_on_v_rms_counts;
    feedback->pwm_on_u_shift_mv = g_pwm_on_u_shift_mv;
    feedback->pwm_on_v_shift_mv = g_pwm_on_v_shift_mv;
    feedback->vdda_valid = g_vdda_valid;
    feedback->vref_stable = g_vref_stable;
    if (feedback->current_offsets_ready) {
        feedback->adc_self_test = MOTOR_ADC_SELF_TEST_PASS;
    } else if (feedback->vref_stable) {
        feedback->adc_self_test = MOTOR_ADC_SELF_TEST_ZERO;
    } else {
        feedback->adc_self_test = MOTOR_ADC_SELF_TEST_WAIT_VREF;
    }
    feedback->vref_stable_samples = g_vref_stable_samples;
    feedback->vref_stable_span_mv = g_vref_stable_span_mv;
    feedback->vrefint_adc = g_vrefint_adc;
    feedback->vrefint_cal = g_vrefint_cal;
    feedback->vdda_mv = g_vdda_mv;
    feedback->supply_12v_adc = g_supply_12v_adc;
    feedback->supply_12v_mv = g_supply_12v_mv;
    feedback->bus_adc = g_bus_adc;
    feedback->bus_mv = g_bus_mv;
    feedback->current_gain_bus_mv = g_current_gain_bus_mv;
    feedback->current_kp_q20_permille_per_ma =
        g_current_kp_q20_permille_per_ma;
    feedback->current_ki_q20_permille_per_ma_sample =
        g_current_ki_q20_permille_per_ma_sample;
    if (feedback->mode == MOTOR_MODE_POSITION_CLOSED_LOOP) {
        feedback->current_kp_q20_permille_per_ma *= 2;
        feedback->current_ki_q20_permille_per_ma_sample *= 2;
    }
    feedback->mos_ntc_adc = g_mos_ntc_adc;
    feedback->motor_ntc_adc = g_motor_ntc_adc;
    feedback->motor_ntc_filtered_adc = g_motor_ntc_filtered_adc;
    feedback->motor_ntc_sample_span_adc = g_motor_ntc_sample_span_adc;
    feedback->mos_temperature_mc = g_mos_temperature_mc;
    feedback->motor_temperature_mc = g_motor_temperature_mc;
    feedback->mos_ntc_valid = g_mos_ntc_valid;
    feedback->motor_ntc_valid = g_motor_ntc_valid;
    feedback->motor_ntc_present = g_motor_ntc_present;
    feedback->motor_ntc_sample_live = g_motor_ntc_sample_live;
    feedback->power_monitor_valid = g_power_monitor_valid;
    feedback->power_monitor_age_ms = g_power_monitor_age_ms;
    feedback->power_monitor_good_samples = g_power_monitor_good_samples;
    feedback->power_monitor_bad_samples = g_power_monitor_bad_samples;
    feedback->power_fault_flags = g_power_fault_flags;
    feedback->monitor_late_service=g_mon_late;feedback->monitor_no_completion=g_mon_no_done;
    feedback->monitor_queue_errors=g_mon_queue;feedback->monitor_stale_episodes=g_mon_stale;
    feedback->zero_u_span_mv = g_zero_u_span_mv;
    feedback->zero_v_span_mv = g_zero_v_span_mv;
    feedback->zero_u_rms_counts = g_zero_u_rms_counts;
    feedback->zero_v_rms_counts = g_zero_v_rms_counts;
    feedback->zero_samples = g_adc_offset_samples;
    feedback->zero_test_failures = g_zero_test_failures;
    feedback->offset_drift_samples = g_adc_offset_drift_samples;
    feedback->current_u_ma = g_current_u_ma;
    feedback->current_v_ma = g_current_v_ma;
    feedback->current_w_ma = g_current_w_ma;
    feedback->position_counts = wide_snapshot.position_counts;
    feedback->target_position_counts = g_target_position_counts;
    feedback->position_error_counts = wide_snapshot.position_error_counts;
    feedback->position_speed_reference_mrpm =
        g_position_speed_reference_mrpm;
    feedback->speed_mrpm = g_speed_mrpm;
    feedback->speed_feedback_valid = g_speed_feedback_valid;
    uint32_t speed_feedback_age_ticks = g_encoder_control_ticks -
                                        g_speed_feedback_last_tick;
    /* IFSPEED reports its field: with no encoder it is the only speed known. */
    bool if_speed = g_control_mode == MOTOR_MODE_IF_SPEED;
    feedback->target_speed_mrpm = if_speed ? g_if_target_mrpm : g_target_speed_mrpm;
    feedback->ramped_target_speed_mrpm = if_speed ? g_if_speed_mrpm : g_ramped_target_speed_mrpm;
    feedback->speed_integrator_ma = divide_round_i64(
        wide_snapshot.speed_integrator_accumulator,
        MOTOR_SPEED_KI_ACCUMULATOR_DIVISOR);
    feedback->speed_current_limit_ma = g_speed_current_limit_ma;
    feedback->speed_phase_advance_mdeg = g_speed_phase_advance_mdeg;
    feedback->speed_field_command_permille =
        g_speed_field_command_permille;
    feedback->speed_field_modulation_permille =
        g_speed_field_modulation_permille;
    feedback->speed_current_limited = g_speed_current_limited;
    feedback->current_d_ma = g_current_d_ma;
    feedback->current_q_ma = g_current_q_ma;
    feedback->current_d_reference_ma = g_current_d_reference_ma;
    feedback->current_q_reference_ma = g_current_q_reference_ma;
    feedback->direction_probe_current_ma = g_direction_probe_current_ma;
    feedback->speed_start_modulation_permille =
        g_speed_start_modulation_permille;
    feedback->speed_kick_active = g_speed_kick_active;
    feedback->speed_kick_elapsed_ms =
        (uint16_t)(g_speed_kick_elapsed_updates *
                   MOTOR_SPEED_CONTROL_PERIOD_MS);
    feedback->speed_kick_exit_qualify_ms =
        (uint16_t)(g_speed_kick_exit_qualify_updates *
                   MOTOR_SPEED_CONTROL_PERIOD_MS);
    feedback->voltage_d_permille = g_voltage_d_permille;
    feedback->voltage_q_permille = g_voltage_q_permille;
    feedback->voltage_magnitude_permille = g_voltage_magnitude_permille;
    feedback->current_pi_limit_permille = g_current_pi_limit_permille;
    feedback->current_pi_saturated = g_current_pi_saturated;
    feedback->q_modulation_permille = g_q_modulation_permille;
    feedback->applied_modulation_permille =
        (feedback->mode == MOTOR_MODE_OPEN_LOOP) ?
        (int16_t)g_open_loop_modulation :
        (int16_t)g_voltage_magnitude_permille;
    feedback->open_loop_phase_u16 = (uint16_t)(g_phase_accumulator >> 16);
    feedback->pwm_ccr1 = (uint16_t)TIM1->CCR1;
    feedback->pwm_ccr2 = (uint16_t)TIM1->CCR2;
    feedback->pwm_ccr3 = (uint16_t)TIM1->CCR3;
    feedback->encoder_error_count = g_encoder_error_count;
    feedback->encoder_prediction_reject_count =
        g_encoder_prediction_reject_count;
    feedback->encoder_last_rejected_delta_counts =
        g_encoder_last_rejected_delta_counts;
    feedback->encoder_last_rejected_residual_counts =
        g_encoder_last_rejected_residual_counts;
    encoder_sample_interval_cycles = g_encoder_sample_interval_cycles;
    encoder_sample_max_interval_cycles =
        g_encoder_sample_max_interval_cycles;
    feedback->encoder_sample_backlog_count =
        g_encoder_sample_backlog_count;
    feedback->adc_error_flags = g_adc_error_flags;
    feedback->offset_recalibration_count = g_offset_recalibration_count;
    feedback->adc_isr_cycles_last = g_adc_isr_cycles_last;
    feedback->adc_isr_cycles_max = g_adc_isr_cycles_max;
    feedback->foc_self_test_cycles = g_foc_self_test_cycles;
    feedback->overcurrent_trip_u_ma = g_overcurrent_trip_u_ma;
    feedback->overcurrent_trip_v_ma = g_overcurrent_trip_v_ma;
    feedback->overcurrent_trip_w_ma = g_overcurrent_trip_w_ma;
    feedback->overcurrent_trip_adc_u = g_overcurrent_trip_adc_u;
    feedback->overcurrent_trip_adc_v = g_overcurrent_trip_adc_v;
    feedback->overcurrent_trip_phase_mask = g_overcurrent_trip_phase_mask;
    feedback->overcurrent_trip_qualifier_samples =
        g_overcurrent_trip_qualifier_samples;
    feedback->overcurrent_trip_sequence = g_overcurrent_trip_sequence;
    feedback->overcurrent_trip_speed_mrpm = g_overcurrent_trip_speed_mrpm;
    feedback->overcurrent_trip_current_q_reference_ma =
        g_overcurrent_trip_current_q_reference_ma;
    feedback->overcurrent_trip_voltage_magnitude_permille =
        g_overcurrent_trip_voltage_magnitude_permille;
    feedback->overcurrent_trip_bus_mv = g_overcurrent_trip_bus_mv;
    feedback->overcurrent_trip_gain_bus_mv =
        g_overcurrent_trip_gain_bus_mv;
    feedback->overcurrent_trip_electrical_angle_u16 =
        g_overcurrent_trip_electrical_angle_u16;
    feedback->overcurrent_trip_pwm_ccr1 = g_overcurrent_trip_pwm_ccr1;
    feedback->overcurrent_trip_pwm_ccr2 = g_overcurrent_trip_pwm_ccr2;
    feedback->overcurrent_trip_pwm_ccr3 = g_overcurrent_trip_pwm_ccr3;
    feedback->overcurrent_trip_encoder_gap_us =
        g_overcurrent_trip_encoder_gap_us;
    feedback->overcurrent_trip_encoder_age_us =
        g_overcurrent_trip_encoder_age_us;
    feedback->overcurrent_trip_encoder_reject_count =
        g_overcurrent_trip_encoder_reject_count;
    feedback->fault_flags = g_fault_flags;
    feedback->adc_sequence = g_latest_sample.sequence;

    feedback->adc_u_mv = adc_code_to_mv(feedback->adc_u,
                                        feedback->vdda_mv);
    feedback->adc_v_mv = adc_code_to_mv(feedback->adc_v,
                                        feedback->vdda_mv);
    feedback->adc_u_offset_mv = adc_code_to_mv(feedback->adc_u_offset,
                                               feedback->vdda_mv);
    feedback->adc_v_offset_mv = adc_code_to_mv(feedback->adc_v_offset,
                                               feedback->vdda_mv);
    uint32_t speed_feedback_age_ms =
        speed_feedback_age_ticks / MOTOR_PWM_TICKS_PER_MS;
    feedback->speed_feedback_age_ms =
        (speed_feedback_age_ms <= 0xFFFFUL) ?
        (uint16_t)speed_feedback_age_ms : 0xFFFFU;
    feedback->encoder_sample_interval_us = cycles_to_us_u16(
        encoder_sample_interval_cycles);
    feedback->encoder_sample_max_interval_us = cycles_to_us_u16(
        encoder_sample_max_interval_cycles);
    return true;
}

bool motor_control_get_latest_adc(motor_adc_sample_t *sample)
{
    if (sample == 0) { return false; }

    uint32_t primask = critical_enter();
    bool ready = g_adc_sample_ready;
    if (ready) {
        *sample = g_latest_sample;
        g_adc_sample_ready = false;
    }
    critical_exit(primask);
    return ready;
}

bool motor_control_get_adc_window(motor_adc_window_t *window)
{
    if (window == 0) { return false; }

    uint8_t completed_index = g_adc_window_active_index;
    uint8_t next_index = completed_index ^ 1U;
    reset_adc_window_accumulator(&g_adc_windows[next_index],
                                 g_current_trip_samples);
    __DMB();

    /* The ISR keeps its accumulator pointer for an entire control tick. An
     * atomic index flip therefore closes the old window without copying or
     * clearing counters while interrupts are masked. */
    uint32_t primask = critical_enter();
    g_adc_window_active_index = next_index;
    __DMB();
    critical_exit(primask);

    volatile motor_adc_window_accumulator_t *completed =
        &g_adc_windows[completed_index];
    window->samples = completed->samples;
    window->u_min = completed->u_min;
    window->u_max = completed->u_max;
    window->v_min = completed->v_min;
    window->v_max = completed->v_max;
    window->current_peak_ma = completed->current_peak_ma;
    window->current_control_peak_ma = completed->current_control_peak_ma;
    window->current_raw_peak_ma = completed->current_raw_peak_ma;
    window->overcurrent_qualifier_peak =
        completed->overcurrent_qualifier_peak;
    window->speed_min_mrpm = completed->speed_min_mrpm;
    window->speed_max_mrpm = completed->speed_max_mrpm;
    window->current_d_min_ma = completed->current_d_min_ma;
    window->current_d_max_ma = completed->current_d_max_ma;
    window->current_q_min_ma = completed->current_q_min_ma;
    window->current_q_max_ma = completed->current_q_max_ma;
    window->current_q_reference_min_ma =
        completed->current_q_reference_min_ma;
    window->current_q_reference_max_ma =
        completed->current_q_reference_max_ma;
    window->current_abs_average_ma = (window->samples != 0U) ?
        (uint32_t)(completed->current_abs_sum_ma / window->samples) : 0U;
    window->current_d_average_ma = (window->samples != 0U) ?
        divide_round_i64(completed->current_d_sum_ma, (int32_t)window->samples) : 0;
    window->current_q_average_ma = (window->samples != 0U) ?
        divide_round_i64(completed->current_q_sum_ma, (int32_t)window->samples) : 0;
    return window->samples != 0U;
}

static void record_adc_pair_fault(uint8_t reason)
{
    if (g_adc_pair_fault_reason != 0U) { return; }
    g_adc_pair_fault_sequence = g_latest_sample.sequence;
    g_adc_pair_fault_dma_flags = DMA1->ISR;
    g_adc_pair_fault_adc1 = ADC1->ISR;
    g_adc_pair_fault_adc2 = ADC2->ISR;
    g_adc_pair_fault_remaining = (uint16_t)(DMA1_Channel1->CNDTR |
                                          (DMA1_Channel2->CNDTR << 8));
    g_adc_pair_fault_timer = (uint16_t)TIM1->CNT;
    g_adc_pair_fault_monitor = (g_power_monitor_sequence << 1) |
                               (g_power_monitor_conversion_active ? 1U : 0U);
    g_adc_pair_fault_timer_cr1 = TIM1->CR1;
    g_adc_pair_fault_reason = reason;
}

static bool read_current_adc_pairs(uint16_t *raw_u, uint16_t *raw_v)
{
    /* EOS can precede the final AHB write by a few clocks. Bound the wait;
     * never pass stale or partial ranks to control or protection. */
    for (uint32_t attempt = 0U; attempt < 32U; ++attempt) {
        uint32_t flags = DMA1->ISR;
        if ((flags & (DMA_ISR_TEIF1 | DMA_ISR_TEIF2)) != 0U) { break; }
        if ((flags & (DMA_ISR_TCIF1 | DMA_ISR_TCIF2)) ==
            (DMA_ISR_TCIF1 | DMA_ISR_TCIF2)) {
            __DMB();
            *raw_v = g_current_adc1_dma[0];
            *raw_u = g_current_adc2_dma[0];
            g_adc_v_late_raw = g_current_adc1_dma[1];
            g_adc_w_measured_raw = g_current_adc2_dma[1];
            DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
            return true;
        }
    }
    record_adc_pair_fault((DMA1->ISR & (DMA_ISR_TEIF1 | DMA_ISR_TEIF2)) != 0U ? 2U : 1U);
    DMA1->IFCR = DMA_IFCR_CGIF1 | DMA_IFCR_CGIF2;
    trip_adc_from_irq(MOTOR_ADC_ERROR_OVERRUN);
    return false;
}

void motor_control_adc_irq(void)
{
    uint32_t cycles_start = TIM2->CNT;

    uint32_t adc1_isr = ADC1->ISR;
    uint32_t adc2_isr = ADC2->ISR;
    if ((adc1_isr & ADC_ISR_EOS) != 0U) { capture_current_timing(); }
    bool regular_overrun = ((adc1_isr & ADC_ISR_OVR) != 0U) ||
                           ((adc2_isr & ADC_ISR_OVR) != 0U);
    bool monitor_queue_error = ((adc1_isr & ADC_ISR_JQOVF) != 0U) ||
                               ((adc2_isr & ADC_ISR_JQOVF) != 0U);

    if (monitor_queue_error) {
        ADC1->ISR = ADC_ISR_JQOVF;
        ADC2->ISR = ADC_ISR_JQOVF;
        uint32_t primask = critical_enter();
        ++g_mon_queue;
        g_power_monitor_conversion_active = false;
        g_power_monitor_conversion_age_ms = 0U;
        g_power_monitor_adc1_done = false;
        g_power_monitor_adc2_done = false;
        g_power_monitor_motor_ntc_active = false;
        g_power_monitor_due = false;
        g_power_monitor_valid = false;
        g_power_monitor_good_samples = 0U;
        if (g_power_monitor_bad_samples < 0xFFU) {
            ++g_power_monitor_bad_samples;
        }
        g_power_fault_flags |= MOTOR_POWER_STATUS_TIMEOUT;
        g_adc_error_flags |= MOTOR_ADC_ERROR_POWER_MONITOR;
        critical_exit(primask);
        stop_active_injected_conversion(ADC1);
        stop_active_injected_conversion(ADC2);
    }

    if ((adc1_isr & ADC_ISR_JEOS) != 0U) {
        g_power_monitor_adc1_done = true;
        ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    }
    if ((adc2_isr & ADC_ISR_JEOS) != 0U) {
        g_power_monitor_adc2_done = true;
        ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    }
    if(((adc1_isr|adc2_isr)&ADC_ISR_JEOS) && g_power_monitor_conversion_active &&
       g_power_monitor_adc1_done && g_power_monitor_adc2_done &&
       g_power_monitor_conversion_age_ms<MOTOR_POWER_MONITOR_CONVERSION_TIMEOUT_MS)g_mon_done_in_time=true;

    /* Injected EOS only publishes completion. Temperature conversion and
     * bus gain division in this IRQ could overlap the next regular EOS. */

    if (regular_overrun) {
        record_adc_pair_fault(3U);
        ADC1->ISR = ADC_ISR_OVR;
        ADC2->ISR = ADC_ISR_OVR;
        trip_adc_from_irq(MOTOR_ADC_ERROR_OVERRUN);
        g_adc_isr_cycles_last = TIM2->CNT - cycles_start;
        return;
    }

    if ((adc1_isr & ADC_ISR_EOS) == 0U) {
        g_adc_isr_cycles_last = TIM2->CNT - cycles_start;
        return;
    }

    ADC1->ISR = ADC_ISR_EOS;
    ADC2->ISR = ADC_ISR_EOS;
    uint16_t raw_u, raw_v;
    if (!read_current_adc_pairs(&raw_u, &raw_v)) {
        g_adc_isr_cycles_last = TIM2->CNT - cycles_start;
        return;
    }
    volatile motor_adc_window_accumulator_t *window =
        &g_adc_windows[g_adc_window_active_index];

    g_latest_sample.u = raw_u;
    g_latest_sample.v = raw_v;
    ++g_latest_sample.sequence;
    g_adc_sample_ready = true;

    if (raw_u < window->u_min) { window->u_min = raw_u; }
    if (raw_u > window->u_max) { window->u_max = raw_u; }
    if (raw_v < window->v_min) { window->v_min = raw_v; }
    if (raw_v > window->v_max) { window->v_max = raw_v; }
    ++window->samples;

    ++g_encoder_control_ticks;
    if (g_encoder_sampling_enabled) {
        ++g_encoder_sample_divider;
        if (g_encoder_sample_divider >= MOTOR_ENCODER_SAMPLE_DIVIDER) {
            g_encoder_sample_divider = 0U;
            if (g_encoder_sample_pending != 0U) {
                ++g_encoder_sample_backlog_count;
            } else {
                g_encoder_sample_pending = 1U;
                NVIC_SetPendingIRQ(TIM6_DAC_IRQn);
            }
        }
    } else {
        g_encoder_sample_divider = 0U;
    }

    update_current_offsets(raw_u, raw_v);
    update_current_measurement(raw_u, raw_v, window);
    update_control_output(g_current_hold_cycle);
    update_control_window_extrema(window);

    /* Launch the slow monitor only after a complete current-sample pair. This
     * keeps the injected conversion away from the critical sampling edge. */
    (void)start_power_monitor_conversion();

    service_pending_encoder_capture();

    /* The outer loop occasionally took PWM writes beyond ARR. Run
     * it after the current command; the new current reference
     * applies on the next 50 us tick. Position PI runs every 2 ms; speed
     * mode keeps its 10 ms PI period. */
    update_speed_controller();

    uint32_t elapsed_cycles = TIM2->CNT - cycles_start;
    g_previous_regular_isr_cycles = elapsed_cycles;
    g_adc_isr_cycles_last = elapsed_cycles;
    if (elapsed_cycles > g_adc_isr_cycles_max) {
        g_adc_isr_cycles_max = elapsed_cycles;
    }
}

void motor_control_exti_irq(void)
{
    if ((EXTI->PR1 & EXTI_PR1_PIF10) != 0U) {
        EXTI->PR1 = EXTI_PR1_PIF10;
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        if (g_pb10_protection_armed && bridge_active()) {
            trip_from_irq(MOTOR_FAULT_BREAK);
        }
    }
}

void motor_control_1ms_irq(void)
{
    uint32_t budget_primask = critical_enter();
    motor_current_budget_tick(&g_current_config, &g_current_budget,
        g_current_q_ma, g_current_q_reference_ma,
        g_current_offsets_ready && g_vdda_valid && g_fault_flags == MOTOR_FAULT_NONE);
    /* Peak expiry is a protection bound, so it overrides the user fall ramp. */
    if (g_control_mode == MOTOR_MODE_SPEED_CLOSED_LOOP || g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP) {
        int32_t bound = speed_current_reference_limit_ma(0);
        g_current_q_reference_ma = clamp_i32(g_current_q_reference_ma, -bound, bound);
        g_current_q_reference_filtered_q12 = clamp_i32(g_current_q_reference_filtered_q12, -bound*4096, bound*4096);
    }
    critical_exit(budget_primask);
    uint32_t joint_primask = critical_enter();
    int64_t joint_position = g_position_counts;
    int64_t joint_error = g_position_error_counts;
    critical_exit(joint_primask);
    if (g_host_age_ms < 65535U) { ++g_host_age_ms; }
    /* Alignment also energizes the bridge. Only a valid host request may
     * refresh the deadline; startup must never hide a broken control link. */
    if (g_enable_request && g_host_age_ms >= g_host_timeout_ms) {
        trip_from_irq(MOTOR_FAULT_COMMUNICATION);
    }
    if (g_enable_request) {
        bool hot = g_mos_ntc_valid && g_mos_temperature_mc >= MOTOR_MOS_TEMP_LIMIT_MC;
        g_thermal_ms = hot ? g_thermal_ms + 1U : 0U;
        if (g_thermal_ms >= MOTOR_MOS_TEMP_TRIP_MS) { trip_from_irq(MOTOR_FAULT_TEMPERATURE); }
        uint16_t speed_boundary = motor_control_speed_limit_rpm();
        uint16_t speed_margin = 150U;
        bool fast = g_speed_feedback_valid && absolute_i32(g_speed_mrpm) >
            (int32_t)(speed_boundary + speed_margin) * 1000;
        g_overspeed_ms = fast ? g_overspeed_ms + 1U : 0U;
        if (g_overspeed_ms >= 100U) { trip_from_irq(MOTOR_FAULT_OVERSPEED); }
        if (g_position_limits_enabled &&
            (joint_position < (int64_t)g_position_min_counts - 16 ||
             joint_position > (int64_t)g_position_max_counts + 16)) {
            trip_from_irq(MOTOR_FAULT_POSITION_LIMIT);
        }
        bool position = g_control_mode == MOTOR_MODE_POSITION_CLOSED_LOOP;
        g_position_reached_ms = joint_position_reached_duration(
            position && g_encoder_valid && g_speed_feedback_valid,
            joint_error, g_position_reached_ms,
            &g_position_reached_minimum, &g_position_reached_maximum);
        bool stalled = (position || g_control_mode == MOTOR_MODE_SPEED_CLOSED_LOOP) &&
            absolute_i32(g_ramped_target_speed_mrpm) > 20000 &&
            absolute_i32(g_speed_mrpm) < 3000 && absolute_i32(g_current_q_reference_ma) >= 600;
        g_stall_ms = stalled ? g_stall_ms + 1U : 0U;
        if (g_stall_ms >= 2000U) { trip_from_irq(MOTOR_FAULT_STALL); }
        if (g_control_mode == MOTOR_MODE_IF_SPEED) {
            if (g_if_align_ms < IF_SPEED_ALIGN_MS) {
                g_if_align_ms = if_speed_align_step(g_if_align_ms, g_open_loop_current_d_ramped_ma,
                                                    g_open_loop_current_d_ma);
            } else {
                g_if_speed_mrpm = if_speed_step(g_if_speed_mrpm, g_if_target_mrpm,
                                                IF_SPEED_ACCEL_MRPM_PER_MS);
                g_phase_increment = if_speed_phase_increment(g_if_speed_mrpm,
                    g_motor_profile->pole_pairs, MOTOR_PWM_FREQUENCY_HZ);
            }
            /* Out of step: only an encoder can tell, so only with one. */
            bool measured = g_encoder_valid && g_speed_feedback_valid &&
                (uint32_t)(g_encoder_control_ticks - g_speed_feedback_last_tick) <
                    MOTOR_SPEED_FEEDBACK_TIMEOUT_TICKS;
            g_if_slip_count = if_speed_slip_count(g_if_slip_count, g_if_speed_mrpm,
                                                  g_speed_mrpm, measured);
            if (g_if_slip_count >= IF_SPEED_SLIP_TRIP_COUNT) { trip_from_irq(MOTOR_FAULT_STALL); }
        }
    } else {
        g_position_reached_ms = 0; g_stall_ms = g_overspeed_ms = g_thermal_ms = 0;
        g_if_slip_count = 0U;
    }

    if (!g_pb10_protection_armed) {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        if (g_pb10_startup_guard_ms < MOTOR_PB10_STARTUP_GUARD_MS) {
            ++g_pb10_startup_guard_ms;
        }
        if (g_pb10_startup_guard_ms >= MOTOR_PB10_STARTUP_GUARD_MS) {
            uint32_t primask = critical_enter();
            /* Discard startup events once, with outputs off. After BKE is
             * set, a new break must remain visible even if PB10 recovers. */
            EXTI->PR1 = EXTI_PR1_PIF10;
            TIM1->SR &= ~TIM_SR_BIF;
            TIM1->BDTR |= TIM_BDTR_BKE;
            g_pb10_protection_armed = true;
            if ((GPIOB->IDR & MOTOR_FAULT_PIN) == 0U) {
                trip_from_irq(MOTOR_FAULT_BREAK);
            }
            critical_exit(primask);
        }
    }

    if (g_power_monitor_age_ms < 0xFFFFU) {
        ++g_power_monitor_age_ms;
    }
    if (g_power_monitor_conversion_active &&
        (g_power_monitor_conversion_age_ms < 0xFFU)) {
        ++g_power_monitor_conversion_age_ms;
    }
    if (g_power_monitor_countdown_ms != 0U) {
        --g_power_monitor_countdown_ms;
    }
    if (g_power_monitor_countdown_ms == 0U) {
        g_power_monitor_due = true;
        g_power_monitor_countdown_ms = MOTOR_POWER_MONITOR_PERIOD_MS;
    }

    if (!g_vref_adc_ready) {
        return;
    }

    if (g_vref_age_ms < 0xFFFFU) {
        ++g_vref_age_ms;
    }
    if (g_vref_sample_countdown_ms != 0U) {
        --g_vref_sample_countdown_ms;
    }

    if (!g_vref_conversion_active &&
        (g_vref_sample_countdown_ms == 0U) &&
        ((ADC3->CR & ADC_CR_ADSTART) == 0U)) {
        ADC3->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
        ADC3->CR |= ADC_CR_ADSTART;
        g_vref_conversion_active = true;
        g_vref_sample_countdown_ms = MOTOR_VREF_SAMPLE_PERIOD_MS;
    }
}

void ADC1_2_IRQHandler(void)
{
    motor_control_adc_irq();
}

void EXTI15_10_IRQHandler(void)
{
    motor_control_exti_irq();
}

void TIM6_DAC_IRQHandler(void)
{
    bool sample_encoder = false;
    uint32_t primask = critical_enter();
    if (g_encoder_sample_pending != 0U) {
        g_encoder_sample_pending = 0U;
        sample_encoder = g_encoder_sampling_enabled;
    }
    critical_exit(primask);

    if (sample_encoder) {
        capture_encoder_sample();
    }
}
