/* FOC joint servo firmware for the CP2624 V02 board (STM32G473CET6).
 *
 * Ported from robot_joint3 and trimmed to a plain servo: motor model
 * selection, electrical-angle alignment and direction check, current /
 * speed / position loops, current envelope, soft limits, persistent
 * parameters, calibration and position, faults, and three host links
 * (H1 text UART, RS485 framed text, CANopen CiA 402 on Classical CAN).
 *
 * Safety invariants kept here:
 *  - PWM stays off after reset until a MOTOR command confirms the model
 *    and a motion command arrives.
 *  - STOP from any link disables PWM at once.
 *  - Queries and parameter writes never enable PWM.
 *  - Every active run needs a live host heartbeat; CAN control uses the
 *    0x2003 control-word deadline (default 300 ms).
 *
 * Unsolicited H1 lines start with "EVT ", "CPUFAULT " or are exactly
 * "ERR ALIGNMENT NOT STABLE"; nothing else that the host could take for a
 * reply is ever printed outside a request. */
#include <stdbool.h>
#include <stdint.h>
#include "stm32g473xx.h"
#include "motor_control.h"
#include "joint_command.h"
#include "joint_can.h"
#include "fdcan_transport.h"
#include "joint_rs485.h"
#include "calibration_store.h"
#include "cpu_fault.h"

#define FIRMWARE_VERSION            JOINT_CAN_SOFTWARE_VERSION
_Static_assert(JOINT_CAN_POSITION_LIMIT_COUNTS == MOTOR_POSITION_TARGET_LIMIT_COUNTS,
               "CiA 402 target range must match the motor target range");
_Static_assert(JOINT_CAN_TEXT_REQUEST_MAX == RS485_COMMAND_MAX + 10U &&
               JOINT_CAN_TEXT_REPLY_MAX == RS485_PAYLOAD_MAX + 10U,
               "0x2020 buffers must hold one RS485 request / reply frame");
#define DEBUG_UART_BAUDRATE         115200UL
#define DEBUG_UART_TX_BUFFER_SIZE   4096U
#define DEBUG_UART_TX_BUFFER_MASK   (DEBUG_UART_TX_BUFFER_SIZE - 1U)
#define DEBUG_UART_RX_BUFFER_SIZE   128U
#define DEBUG_UART_RX_BUFFER_MASK   (DEBUG_UART_RX_BUFFER_SIZE - 1U)
#define DEBUG_UART_RX_SERVICE_BUDGET 16U
#define CLOCK_STARTUP_POLL_LIMIT    1000000UL

#define START_READY_QUALIFY_MS                  80U
#define START_READY_MAX_MOVEMENT_COUNTS          4
#define START_ALIGN_MS                         250U
#define START_ZERO_SAMPLE_MS                    80U
#define START_ZERO_SAMPLE_TIMEOUT_MS          1500U
#define START_ZERO_SAMPLE_MAX_DRIFT_COUNTS       3
#define START_ALIGN_CURRENT_MA                1000
#define START_DIRECTION_PROBE_CURRENT_MA       300
#define START_DIRECTION_PROBE_BOOST_CURRENT_MA 500
#define START_DIRECTION_STABLE_MS               60U
#define START_DIRECTION_PHASE_TIMEOUT_MS      2000U
#define START_DIRECTION_STABLE_MAX_SPEED_MRPM  500
#define START_DIRECTION_STABLE_MAX_CURRENT_MA  150
#define START_DIRECTION_STABLE_MAX_DRIFT_COUNTS  3
#define START_DIRECTION_PROBE_DECISION_MIN_MS   40U
#define START_DIRECTION_PROBE_BOOST_MS         180U
#define START_DIRECTION_PROBE_TIMEOUT_MS       500U
#define START_DIRECTION_PROBE_MIN_COUNTS        12

#define RS485_RX_SIZE 256U
/* STM32G4 DMAMUX request IDs, USART2 RX/TX; the ADC owns DMA channels 1/2. */
#define RS485_DMA_RX_REQUEST 26U
#define RS485_DMA_TX_REQUEST 27U
#define RS485_DE_PIN 5U /* PB5 -> Q9 (inverting): high receives, low drives. */

#define UID_BASE_ADDRESS 0x1FFF7590UL

typedef enum
{
    STARTUP_WAIT_READY = 0,
    STARTUP_ALIGN,
    STARTUP_ZERO_SAMPLE,
    STARTUP_DIRECTION_ARM,
    STARTUP_DIRECTION_PROBE,
    STARTUP_DIRECTION_SETTLE,
    STARTUP_RUN,
    STARTUP_FAULT
} startup_state_t;

typedef enum
{
    SOURCE_UART = 0U,     /* H1 text line or RS485 frame */
    SOURCE_CAN_TEXT = 1U, /* CAN object 0x2020: queries and parameters only */
    SOURCE_COUNT = 2U
} command_source_t;

/* Foreground-only startup / run bookkeeping (never touched by interrupts). */
typedef struct
{
    startup_state_t state;
    uint32_t state_since_ms;
    bool start_requested;
    bool ready_qualifying;
    uint32_t ready_since_ms;
    uint16_t ready_anchor_angle;
    int32_t commanded_speed_mrpm;
    int32_t commanded_position_counts;
    motor_mode_t commanded_mode;
    int32_t calibration_result; /* 1 direct, 2 zero flipped, -1 failed */
    uint32_t probe_attempt;
    int64_t probe_delta_counts;
    int64_t probe_anchor_position;
    int32_t probe_command_ma;
    bool flip_pending;
    bool direction_verified;
    bool stationary_qualifying;
    uint32_t stationary_since_ms;
    uint16_t stationary_anchor_angle;
    motor_adc_self_test_t last_adc_self_test;
    bool can_motion;    /* the running / starting motion belongs to CiA 402 */
    bool hold_on_entry; /* CiA 402 enable: hold where the loop is entered */
} controller_t;

volatile uint32_t g_milliseconds;

static volatile uint8_t g_uart_tx_buffer[DEBUG_UART_TX_BUFFER_SIZE];
static volatile uint16_t g_uart_tx_head;
static volatile uint16_t g_uart_tx_tail;
static volatile uint8_t g_uart_rx_buffer[DEBUG_UART_RX_BUFFER_SIZE];
static volatile uint16_t g_uart_rx_head;
static volatile uint16_t g_uart_rx_tail;
static volatile uint32_t g_uart_rx_overflow;
static volatile uint32_t g_uart_rx_errors;
static volatile uint32_t g_uart_tx_dropped;
static char g_uart_line[JOINT_COMMAND_LINE_MAX];
static uint8_t g_uart_line_length;
static bool g_uart_line_overflow;

static controller_t g_ctl;
static motor_feedback_t g_feedback;

static joint_can_t g_can;
static joint_rs485_t g_can_text; /* 0x2020 frames use the RS485 codec, node = CAN node */
static motor_feedback_t g_can_motor;
static bool g_can_initialized, g_can_fault_reset, g_can_node_reset;
static uint32_t g_can_feedback_ms = 0xFFFFFFFFUL;
static joint_rs485_t g_rs485;

static volatile uint8_t g_rs485_rx[RS485_RX_SIZE];
static volatile uint16_t g_rs485_rx_tail;
static volatile bool g_rs485_rx_error, g_rs485_transmitting;
static volatile uint32_t g_rs485_errors;
static uint32_t g_rs485_tx_started_ms;

static void uart_write(const char *text);
static void can_service(uint32_t now);

/* ---------------------------------------------------------------- utils */

static int32_t absolute_i32(int32_t value)
{
    return (value < 0) ? -value : value;
}

static int32_t raw_angle_delta(uint16_t current, uint16_t previous)
{
    int32_t delta = (int32_t)current - (int32_t)previous;
    if (delta > 8191) {
        delta -= 16384;
    } else if (delta < -8192) {
        delta += 16384;
    }
    return delta;
}

static uint32_t irq_save(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}

static void irq_restore(uint32_t mask)
{
    if (!mask) { __enable_irq(); }
}

/* ------------------------------------------------------- transports */

static bool can_text_request(void *context, const uint8_t *data, uint16_t size)
{
    (void)context;
    if (g_can_text.ready || g_can_text.collecting) { return false; }
    g_can_text.rx_size = 0;
    g_can_text.tx_size = 0;
    for (uint16_t i = 0; i < size; ++i) {
        joint_rs485_receive(&g_can_text, data[i], g_milliseconds);
    }
    return g_can_text.ready;
}

static void finish_transport_replies(void)
{
    if (g_rs485.collecting) { joint_rs485_finish(&g_rs485); }
    if (g_can_text.collecting) {
        joint_rs485_finish(&g_can_text);
        (void)joint_can_text_reply(&g_can, g_can_text.tx, g_can_text.tx_size);
        g_can_text.tx_size = 0;
    }
}

static uint16_t rs485_rx_head(void)
{
    uint16_t head = (uint16_t)((RS485_RX_SIZE - DMA1_Channel3->CNDTR) & (RS485_RX_SIZE - 1U));
    __DMB();
    return head;
}

static void rs485_release_tx(void)
{
    DMA1_Channel4->CCR &= ~DMA_CCR_EN;
    USART2->CR1 &= ~USART_CR1_TCIE;
    /* Discard any receive echo before releasing DE; the next request is new. */
    g_rs485_rx_tail = rs485_rx_head();
    GPIOB->BSRR = 1UL << RS485_DE_PIN;
    g_rs485.tx_size = 0;
    g_rs485_transmitting = false;
}

static uint16_t rs485_begin_reply(uint32_t now)
{
    /* TC can clear tx_size/transmitting between two foreground loads. Claim
     * the reply and snapshot its size atomically; never start a zero-length
     * DMA, which would hold DE without a TC interrupt. */
    uint32_t mask = irq_save();
    uint16_t size = g_rs485.tx_size;
    if (size && !g_rs485_transmitting && now - g_rs485.last_rx_ms >= 2U) {
        g_rs485_transmitting = true;
        g_rs485_tx_started_ms = now;
    } else {
        size = 0;
    }
    irq_restore(mask);
    return size;
}

static void rs485_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    /* PB3 TX / PB4 RX on AF7, PB5 drives DE through Q9 (receive = high). */
    GPIOB->BSRR = 1UL << RS485_DE_PIN;
    GPIOB->MODER = (GPIOB->MODER & ~((3UL << 6) | (3UL << 8) | (3UL << 10))) |
                   (2UL << 6) | (2UL << 8) | (1UL << 10);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~((3UL << 6) | (3UL << 8) | (3UL << 10))) | (1UL << 8);
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~((15UL << 12) | (15UL << 16))) | (7UL << 12) | (7UL << 16);
    joint_rs485_init(&g_rs485, JOINT_RS485_NODE_ID);
    USART2->CR1 = 0;
    USART2->CR2 = 0;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN | RCC_AHB1ENR_DMAMUX1EN;
    (void)RCC->AHB1ENR;
    DMA1_Channel3->CCR = 0;
    DMA1_Channel4->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF3 | DMA_IFCR_CGIF4;
    DMAMUX1_Channel2->CCR = RS485_DMA_RX_REQUEST;
    DMAMUX1_Channel3->CCR = RS485_DMA_TX_REQUEST;
    DMA1_Channel3->CPAR = (uint32_t)(uintptr_t)&USART2->RDR;
    DMA1_Channel3->CMAR = (uint32_t)(uintptr_t)g_rs485_rx;
    DMA1_Channel3->CNDTR = RS485_RX_SIZE;
    DMA1_Channel3->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_EN;
    DMA1_Channel4->CPAR = (uint32_t)(uintptr_t)&USART2->TDR;
    DMA1_Channel4->CMAR = (uint32_t)(uintptr_t)g_rs485.tx;
    g_rs485_rx_tail = 0;
    g_rs485_rx_error = false;
    g_rs485_transmitting = false;
    g_rs485_errors = 0;
    USART2->BRR = (MOTOR_TIMER_CLOCK_HZ + DEBUG_UART_BAUDRATE / 2U) / DEBUG_UART_BAUDRATE;
    USART2->CR3 = USART_CR3_DMAR | USART_CR3_DMAT | USART_CR3_EIE;
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
    NVIC_SetPriority(USART2_IRQn, 3U);
    NVIC_ClearPendingIRQ(USART2_IRQn);
    NVIC_EnableIRQ(USART2_IRQn);
}

static void rs485_service(uint32_t now)
{
    if (DMA1->ISR & DMA_ISR_TEIF3) {
        DMA1_Channel3->CCR &= ~DMA_CCR_EN;
        DMA1->IFCR = DMA_IFCR_CGIF3;
        DMA1_Channel3->CNDTR = RS485_RX_SIZE;
        DMA1_Channel3->CCR |= DMA_CCR_EN;
        ++g_rs485_errors;
        g_rs485_rx_error = true;
    }
    if (g_rs485_transmitting && ((DMA1->ISR & DMA_ISR_TEIF4) ||
        now - g_rs485_tx_started_ms >= 600U)) {
        ++g_rs485_errors;
        rs485_release_tx();
        DMA1->IFCR = DMA_IFCR_CGIF4;
    }
    if (g_rs485_rx_error) {
        uint32_t mask = irq_save();
        g_rs485_rx_tail = rs485_rx_head();
        g_rs485_rx_error = false;
        g_rs485.rx_size = 0;
        irq_restore(mask);
    }
    for (unsigned budget = 0; budget < RS485_RX_SIZE && g_rs485_rx_tail != rs485_rx_head(); ++budget) {
        uint16_t tail = g_rs485_rx_tail;
        if (!g_rs485_transmitting) { joint_rs485_receive(&g_rs485, g_rs485_rx[tail], now); }
        g_rs485_rx_tail = (uint16_t)((tail + 1U) & (RS485_RX_SIZE - 1U));
    }
    uint16_t reply_size = rs485_begin_reply(now);
    if (reply_size) {
        GPIOB->BSRR = 1UL << (RS485_DE_PIN + 16U);
        for (unsigned settle = 0; settle < 300U; ++settle) { __NOP(); }
        DMA1_Channel4->CCR = 0;
        DMA1->IFCR = DMA_IFCR_CGIF4;
        DMA1_Channel4->CNDTR = reply_size;
        USART2->ICR = USART_ICR_TCCF;
        USART2->CR1 |= USART_CR1_TCIE;
        DMA1_Channel4->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_EN;
    }
}

/* ---------------------------------------------------------------- CAN */

static void reset_direction_tracking(void)
{
    g_ctl.ready_qualifying = false;
    g_ctl.ready_since_ms = 0U;
    g_ctl.ready_anchor_angle = 0U;
    g_ctl.calibration_result = 0;
    g_ctl.probe_attempt = 0U;
    g_ctl.probe_delta_counts = 0;
    g_ctl.probe_anchor_position = 0;
    g_ctl.probe_command_ma = 0;
    g_ctl.flip_pending = false;
    g_ctl.direction_verified = false;
    g_ctl.stationary_qualifying = false;
    g_ctl.stationary_since_ms = 0U;
    g_ctl.stationary_anchor_angle = 0U;
}

static bool configuration_window(void);
static void stop_motion(uint32_t now);

static bool can_send(void *context, const joint_can_frame_t *frame)
{
    (void)context;
    return fdcan_transport_send(frame);
}

/* A start or run that H1 / RS485 asked for, not the CiA 402 drive. */
static bool local_motion(bool enabled)
{
    return !g_ctl.can_motion && (enabled || g_ctl.start_requested ||
        (g_ctl.state != STARTUP_WAIT_READY && g_ctl.state != STARTUP_FAULT));
}

/* Enable Operation: queue the usual start, holding the current position
 * (PP/HM) or at speed 0 (PV). service_startup() calibrates first when the
 * electrical zero is not verified yet; joint_can watches calibrating/running. */
static bool can_enable(int32_t mode)
{
    motor_feedback_t *f = &g_can_motor;
    (void)motor_control_get_feedback(f);
    if (!configuration_window() || f->enabled || f->pwm_main_output_enabled ||
        !motor_control_ready_to_start()) { return false; }
    if (mode == JOINT_CAN_MODE_PV) {
        g_ctl.commanded_mode = MOTOR_MODE_SPEED_CLOSED_LOOP;
        g_ctl.commanded_speed_mrpm = 0;
        g_ctl.hold_on_entry = false;
    } else {
        if (!motor_control_position_target_valid(f->position_counts)) { return false; }
        g_ctl.commanded_mode = MOTOR_MODE_POSITION_CLOSED_LOOP;
        g_ctl.commanded_position_counts = (int32_t)f->position_counts;
        g_ctl.hold_on_entry = true;
    }
    motor_control_host_heartbeat();
    g_ctl.can_motion = true;
    g_ctl.start_requested = true;
    g_ctl.ready_qualifying = false;
    return true;
}

static bool can_position(int32_t counts)
{
    if (g_ctl.state != STARTUP_RUN || !motor_control_set_position_target(counts)) { return false; }
    g_ctl.commanded_position_counts = counts;
    g_ctl.commanded_mode = MOTOR_MODE_POSITION_CLOSED_LOOP;
    return motor_control_enter_position_closed_loop();
}

static bool can_hold(void)
{
    motor_feedback_t *f = &g_can_motor;
    (void)motor_control_get_feedback(f);
    return motor_control_position_target_valid(f->position_counts) &&
        can_position((int32_t)f->position_counts);
}

static bool can_velocity(int32_t speed_mrpm)
{
    if (g_ctl.state != STARTUP_RUN) { return false; }
    g_ctl.commanded_speed_mrpm = speed_mrpm;
    g_ctl.commanded_mode = MOTOR_MODE_SPEED_CLOSED_LOOP;
    motor_control_set_speed_target(speed_mrpm);
    return motor_control_enter_speed_closed_loop();
}

static bool can_home(void)
{
    if (g_ctl.state != STARTUP_RUN || !motor_control_rezero_holding_position()) { return false; }
    g_ctl.commanded_position_counts = 0;
    return true;
}

static bool can_select_motor(int32_t type, uint32_t now)
{
    motor_feedback_t *f = &g_can_motor;
    (void)motor_control_get_feedback(f);
    if (!configuration_window() || f->enabled || f->pwm_main_output_enabled ||
        f->fault_flags != MOTOR_FAULT_NONE || !motor_control_select_motor((motor_type_t)type)) {
        return false;
    }
    reset_direction_tracking();
    g_ctl.state_since_ms = now;
    g_ctl.commanded_speed_mrpm = 0;
    g_ctl.commanded_position_counts = 0;
    g_ctl.commanded_mode = MOTOR_MODE_SPEED_CLOSED_LOOP;
    return true;
}

/* A latch of FLT_COMM alone (the host stopped talking, nothing is damaged) is
 * cleared without an MCU reset, so the motor selection and calibration stay.
 * The bridge must be off, the arm not braking and PB10 high; every other FLT
 * bit still needs the reset. Returns false and clears nothing otherwise; once
 * the checks pass, stop_motion() has already taken the motion command away,
 * which a fault reset does in every case. */
static bool soft_clear_comm_fault(uint32_t now)
{
    motor_feedback_t *f = &g_can_motor;
    (void)motor_control_get_feedback(f);
    if (f->fault_flags != MOTOR_FAULT_COMMUNICATION || f->enabled || f->pwm_main_output_enabled ||
        !f->fault_input_high || motor_control_arm_braking()) { return false; }
    stop_motion(now);
    if (!motor_control_clear_comm_fault()) { return false; }
    g_ctl = (controller_t){
        .state = STARTUP_WAIT_READY,
        .state_since_ms = now,
        .commanded_mode = MOTOR_MODE_SPEED_CLOSED_LOOP,
        .last_adc_self_test = g_ctl.last_adc_self_test,
    };
    return true;
}

/* Fault Reset. Every FLT bit except a lone FLT_COMM is latched until the MCU
 * resets (as for the RESET command), so an accepted Fault Reset runs that
 * reset; it is refused while PB10, the supplies or the MOS temperature still
 * report the cause. */
static bool can_fault_reset(void)
{
    const uint32_t causes = MOTOR_POWER_STATUS_BUS_UNDERVOLT | MOTOR_POWER_STATUS_BUS_OVERVOLT |
        MOTOR_POWER_STATUS_AUX_UNDERVOLT | MOTOR_POWER_STATUS_AUX_OVERVOLT |
        MOTOR_POWER_STATUS_MOS_OVERTEMP;
    motor_feedback_t *f = &g_can_motor;
    (void)motor_control_get_feedback(f);
    if (f->fault_flags == MOTOR_FAULT_NONE || !f->fault_input_high ||
        (f->power_fault_flags & causes) != 0U) { return false; }
    if (soft_clear_comm_fault(g_milliseconds)) { return true; }
    stop_motion(g_milliseconds);
    g_can_fault_reset = true;
    return true;
}

static bool can_action(void *context, joint_can_action_t action, int32_t value, int32_t value2)
{
    (void)context;
    uint32_t now = g_milliseconds;
    switch (action) {
    case JC_KEEPALIVE:
        motor_control_host_heartbeat();
        return true;
    case JC_DISABLE:
        stop_motion(now);
        return true;
    case JC_TIMEOUT:
        motor_control_latch_fault(MOTOR_FAULT_COMMUNICATION);
        stop_motion(now);
        return true;
    case JC_ENABLE:
        return can_enable(value);
    case JC_POSITION:
        return can_position(value);
    case JC_VELOCITY:
        return can_velocity(value);
    case JC_HOLD:
        return can_hold();
    case JC_HOME:
        return can_home();
    case JC_MOTOR:
        return can_select_motor(value, now);
    case JC_PERFORMANCE:
        return configuration_window() && motor_control_set_performance(value != 0);
    case JC_PROFILE_SPEED:
        return value > 0 && value <= 65535 && motor_control_update_position_max_speed((uint16_t)value);
    case JC_LIMITS:
        return configuration_window() && motor_control_set_position_limits(true, value, value2);
    case JC_FAULT_RESET:
        return can_fault_reset();
    case JC_ARM_STOP:
        stop_motion(now);
        return true;
    case JC_NODE_RESET:
        (void)motor_control_get_feedback(&g_can_motor);
        if (local_motion(g_can_motor.enabled)) { return false; }
        stop_motion(now);
        g_can_node_reset = true;
        return true;
    default:
        return false;
    }
}

static void can_initialize(uint8_t node, uint32_t now)
{
    const joint_can_io_t io = {0, can_send, can_action, can_text_request};
    joint_rs485_init(&g_can_text, node);
    joint_can_init(&g_can, &io, node, now);
    g_can_initialized = fdcan_transport_init(node);
    g_can_feedback_ms = 0xFFFFFFFFUL;
}

static uint32_t board_serial(void)
{
    const volatile uint32_t *uid = (const volatile uint32_t *)UID_BASE_ADDRESS;
    return uid[0] ^ uid[1] ^ uid[2];
}

static void can_feedback(uint32_t now)
{
    motor_feedback_t *f = &g_can_motor;
    (void)motor_control_get_feedback(f);
    startup_state_t state = g_ctl.state;
    joint_can_feedback_t s = {0};
    s.position_counts = f->position_counts;
    s.position_target_counts = f->target_position_counts;
    s.speed_mrpm = f->speed_mrpm;
    s.target_speed_mrpm = f->ramped_target_speed_mrpm;
    s.iq_ma = f->current_q_ma;
    s.iq_reference_ma = f->current_q_reference_ma;
    s.mos_mc = f->mos_temperature_mc;
    s.motor_mc = f->motor_temperature_mc;
    s.limit_min_counts = f->position_min_counts;
    s.limit_max_counts = f->position_max_counts;
    s.faults = f->fault_flags;
    s.power_flags = f->power_fault_flags;
    s.serial = board_serial();
    s.gear = f->gear_ratio;
    s.motor = (uint16_t)f->motor_type;
    s.bus_mv = f->bus_mv;
    s.speed_limit_rpm = f->speed_limit_rpm;
    s.profile_speed_rpm = f->position_max_speed_rpm;
    s.current_limit_ma = f->speed_current_limit_ma;
    s.fault_snapshot = f->fault_snapshot;
    s.confirmed = f->motor_confirmed;
    s.ready = motor_control_ready_to_start();
    /* Statusword bit 15 from Enable Operation on, including the standstill
     * check that precedes the alignment. */
    s.calibrating = (state != STARTUP_WAIT_READY && state != STARTUP_RUN && state != STARTUP_FAULT) ||
        (g_ctl.can_motion && g_ctl.start_requested && !motor_control_calibrated());
    s.calibrated = f->calibrated;
    s.running = state == STARTUP_RUN;
    s.enabled = f->enabled;
    s.pwm = f->pwm_main_output_enabled;
    s.reached = f->position_reached;
    s.current_limited = f->speed_current_limited;
    s.limits_enabled = f->position_limits_enabled;
    s.performance = f->performance_mode;
    s.local_busy = local_motion(f->enabled);
    s.voltage = f->bus_mv >= MOTOR_BUS_MIN_MV && f->bus_mv <= MOTOR_BUS_MAX_MV;
    s.warning = (f->power_fault_flags & MOTOR_POWER_STATUS_MOTOR_OVERTEMP) != 0U;
    s.speed_valid = f->speed_feedback_valid;
    s.mos_valid = f->mos_ntc_valid;
    s.motor_valid = f->motor_ntc_valid;
    fdcan_transport_counters(&s.can_tec, &s.can_rec, &s.can_bo, &s.can_lost);
    /* Any SDO keeps local motion alive: the arm, and encoder-free speed started over 0x2020. */
    s.arm_active = motor_control_arm_active() || f->mode == MOTOR_MODE_IF_SPEED;
    joint_can_feedback(&g_can, &s, now);
    g_can_feedback_ms = now;
}

static void can_service(uint32_t now)
{
    if (!g_can_initialized) { return; }
    fdcan_transport_service(now);
    joint_can_frame_t frame;
    bool received = fdcan_transport_receive(&frame);
    /* Fresh state once per millisecond and before every received batch. */
    if (g_can_feedback_ms != now || received) { can_feedback(now); }
    if (fdcan_transport_take_errors()) { joint_can_transport_fault(&g_can); }
    for (unsigned budget = 8U; received;) {
        joint_can_receive(&g_can, &frame);
        if (--budget == 0U) { break; }
        received = fdcan_transport_receive(&frame);
    }
    joint_can_process(&g_can);
}

/* ------------------------------------------------------ watchdog, clock */

static void independent_watchdog_service(void)
{
    static uint32_t last_sequence, last_ms;
    motor_adc_sample_t sample;
    if (g_milliseconds == last_ms) { return; }
    /* Feed only while both the foreground loop and the ADC / SysTick
     * interrupts progress: a stalled control ISR must not leave PWM on. */
    if (motor_control_get_latest_adc(&sample) && sample.sequence != last_sequence) {
        last_sequence = sample.sequence;
        last_ms = g_milliseconds;
        IWDG->KR = 0xAAAAU;
    }
}

static void independent_watchdog_init(void)
{
    IWDG->KR = 0xCCCCU;
    IWDG->KR = 0x5555U;
    IWDG->PR = 3U;       /* LSI / 32: about two seconds (LSI tolerance applies). */
    IWDG->RLR = 1999U;
    IWDG->KR = 0xAAAAU;
}

static bool wait_register_mask(volatile uint32_t *reg, uint32_t mask, uint32_t expected)
{
    for (uint32_t count = 0U; count < CLOCK_STARTUP_POLL_LIMIT; ++count) {
        if ((*reg & mask) == expected) { return true; }
    }
    return false;
}

static bool system_clock_init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;

    /* PA9/PA10 PWM otherwise switches the UCPD dead-battery pull-downs on
     * PB6/PB4 and corrupts the UARTs (DS12712 Table 12 note 6). */
    PWR->CR3 |= PWR_CR3_UCPD_DBDIS;
    if (!wait_register_mask(&PWR->CR3, PWR_CR3_UCPD_DBDIS, PWR_CR3_UCPD_DBDIS)) { return false; }

    PWR->CR1 = (PWR->CR1 & ~PWR_CR1_VOS_Msk) | PWR_CR1_VOS_0;
    if (!wait_register_mask(&PWR->SR2, PWR_SR2_VOSF, 0U)) { return false; }
    PWR->CR5 |= PWR_CR5_R1MODE;

    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY_Msk) | FLASH_ACR_LATENCY_4WS |
                 FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    if (!wait_register_mask(&FLASH->ACR, FLASH_ACR_LATENCY_Msk, FLASH_ACR_LATENCY_4WS)) { return false; }

    RCC->CR &= ~RCC_CR_PLLON;
    if (!wait_register_mask(&RCC->CR, RCC_CR_PLLRDY, 0U)) { return false; }

    /* HSI16 / 4 * 75 / 2 = 150 MHz SYSCLK; PLLQ field 2 = /6 -> 50 MHz FDCAN clock. */
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI | (3UL << RCC_PLLCFGR_PLLM_Pos) |
                   (75UL << RCC_PLLCFGR_PLLN_Pos) | (2UL << RCC_PLLCFGR_PLLQ_Pos) |
                   RCC_PLLCFGR_PLLQEN | RCC_PLLCFGR_PLLREN;
    RCC->CFGR &= ~(RCC_CFGR_HPRE_Msk | RCC_CFGR_PPRE1_Msk | RCC_CFGR_PPRE2_Msk);
    RCC->CR |= RCC_CR_PLLON;
    if (!wait_register_mask(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY)) { return false; }

    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | RCC_CFGR_SW_PLL;
    if (!wait_register_mask(&RCC->CFGR, RCC_CFGR_SWS_Msk, RCC_CFGR_SWS_PLL)) { return false; }
    SystemCoreClock = MOTOR_TIMER_CLOCK_HZ;
    __DSB();
    __ISB();
    return true;
}

static void systick_init(void)
{
    SysTick->LOAD = (MOTOR_TIMER_CLOCK_HZ / 1000UL) - 1UL;
    SysTick->VAL = 0U;
    NVIC_SetPriority(SysTick_IRQn, 2U);
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}

/* ------------------------------------------------------- H1 text UART */

static void uart_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;

    /* PB6 TX / PB7 RX on USART1 AF7; weak pull-up keeps RX idle. */
    GPIOB->MODER &= ~((3UL << 12) | (3UL << 14));
    GPIOB->MODER |= (2UL << 12) | (2UL << 14);
    GPIOB->PUPDR &= ~((3UL << 12) | (3UL << 14));
    GPIOB->PUPDR |= (1UL << 14);
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~((0xFUL << 24) | (0xFUL << 28))) |
                    (7UL << 24) | (7UL << 28);

    g_uart_tx_head = 0U;
    g_uart_tx_tail = 0U;
    g_uart_rx_head = 0U;
    g_uart_rx_tail = 0U;
    g_uart_line_length = 0U;
    g_uart_line_overflow = false;
    USART1->CR1 = 0U;
    USART1->BRR = (MOTOR_TIMER_CLOCK_HZ + (DEBUG_UART_BAUDRATE / 2UL)) / DEBUG_UART_BAUDRATE;
    USART1->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_UE;

    NVIC_SetPriority(USART1_IRQn, 3U);
    NVIC_ClearPendingIRQ(USART1_IRQn);
    NVIC_EnableIRQ(USART1_IRQn);
}

/* Replies go to whichever link is collecting a request. An RS485 or CAN
 * 0x2020 reply is never duplicated onto H1. */
static void uart_putc(char c)
{
    if (g_can_text.collecting) { joint_rs485_putc(&g_can_text, (uint8_t)c); return; }
    if (g_rs485.collecting) { joint_rs485_putc(&g_rs485, (uint8_t)c); return; }
    uint16_t head = g_uart_tx_head;
    uint16_t next = (uint16_t)((head + 1U) & DEBUG_UART_TX_BUFFER_MASK);
    if (next == g_uart_tx_tail) {
        ++g_uart_tx_dropped;
        return;
    }
    g_uart_tx_buffer[head] = (uint8_t)c;
    __DMB();
    g_uart_tx_head = next;
    USART1->CR1 |= USART_CR1_TXEIE_TXFNFIE;
}

static void uart_write(const char *text)
{
    while (*text != '\0') { uart_putc(*text++); }
}

static void uart_flush(uint32_t timeout_ms)
{
    uint32_t started_ms = g_milliseconds;
    while (((g_uart_tx_tail != g_uart_tx_head) || ((USART1->ISR & USART_ISR_TC) == 0U)) &&
           ((uint32_t)(g_milliseconds - started_ms) < timeout_ms)) {
        __WFI();
    }
}

static __attribute__((noinline)) void uart_write_u64(uint64_t value)
{
    char digits[20];
    uint32_t count = 0U;
    do {
        digits[count++] = (char)('0' + (value % 10U));
        value /= 10U;
    } while (value != 0U);
    while (count != 0U) { uart_putc(digits[--count]); }
}

static void uart_write_u32(uint32_t value) { uart_write_u64(value); }

static __attribute__((noinline)) void uart_write_i64(int64_t value)
{
    if (value < 0) {
        uart_putc('-');
        uart_write_u64((uint64_t)(-(value + 1)) + 1U);
    } else {
        uart_write_u64((uint64_t)value);
    }
}

static void uart_write_i32(int32_t value) { uart_write_i64(value); }

/* " KEY=value" helpers keep the INFO/TELEM/PARAMS formatters readable. */
static void field_u32(const char *key, uint32_t value)
{
    uart_putc(' ');
    uart_write(key);
    uart_putc('=');
    uart_write_u32(value);
}

static void field_i32(const char *key, int32_t value)
{
    uart_putc(' ');
    uart_write(key);
    uart_putc('=');
    uart_write_i32(value);
}

static void field_text(const char *key, const char *value)
{
    uart_putc(' ');
    uart_write(key);
    uart_putc('=');
    uart_write(value);
}

static bool uart_poll_command(joint_command_t *command)
{
    uint32_t budget = DEBUG_UART_RX_SERVICE_BUDGET;
    while (budget-- != 0U) {
        uint16_t tail = g_uart_rx_tail;
        if (tail == g_uart_rx_head) { return false; }
        uint8_t byte = g_uart_rx_buffer[tail];
        g_uart_rx_tail = (uint16_t)((tail + 1U) & DEBUG_UART_RX_BUFFER_MASK);
        __DMB();

        if ((byte == '\r') || (byte == '\n')) {
            if ((g_uart_line_length == 0U) && !g_uart_line_overflow) { continue; }
            if (g_uart_line_overflow) {
                *command = (joint_command_t){.type = CMD_INVALID};
            } else {
                g_uart_line[g_uart_line_length] = '\0';
                *command = joint_command_parse(g_uart_line);
            }
            g_uart_line_length = 0U;
            g_uart_line_overflow = false;
            return true;
        }
        if ((byte == 8U) || (byte == 127U)) {
            if (g_uart_line_length != 0U) { --g_uart_line_length; }
        } else if ((byte >= 32U) && (byte <= 126U)) {
            if (g_uart_line_length < (JOINT_COMMAND_LINE_MAX - 1U)) {
                g_uart_line[g_uart_line_length++] = (char)byte;
            } else {
                g_uart_line_overflow = true;
            }
        }
    }
    return false;
}

/* ------------------------------------------------------- report lines */

static const char *startup_state_name(startup_state_t state)
{
    switch (state) {
    case STARTUP_WAIT_READY:       return "WAIT";
    case STARTUP_ALIGN:            return "ALIGN";
    case STARTUP_ZERO_SAMPLE:      return "ZERO";
    case STARTUP_DIRECTION_ARM:    return "DARM";
    case STARTUP_DIRECTION_PROBE:  return "DPROBE";
    case STARTUP_DIRECTION_SETTLE: return "DSET";
    case STARTUP_RUN:              return "RUN";
    default:                       return "FAULT";
    }
}

static const char *adc_self_test_name(motor_adc_self_test_t state)
{
    switch (state) {
    case MOTOR_ADC_SELF_TEST_WAIT_VREF: return "VREF";
    case MOTOR_ADC_SELF_TEST_ZERO:      return "ZERO";
    case MOTOR_ADC_SELF_TEST_PASS:      return "PASS";
    default:                            return "INVALID";
    }
}

static const char *control_mode_name(motor_mode_t mode)
{
    switch (mode) {
    case MOTOR_MODE_SPEED_CLOSED_LOOP:    return "SPEED";
    case MOTOR_MODE_POSITION_CLOSED_LOOP: return "POSITION";
    case MOTOR_MODE_DIRECTION_PROBE:      return "DIRPROBE";
    case MOTOR_MODE_OPEN_LOOP:            return "OPEN";
    case MOTOR_MODE_OPEN_LOOP_CURRENT:    return "CURRENT";
    case MOTOR_MODE_ARM:                  return "ARM";
    case MOTOR_MODE_IF_SPEED:             return "IFSPEED";
    default:                              return "OFF";
    }
}

static void print_info(void)
{
    static const char hex[] = "0123456789ABCDEF";
    uint32_t uid[3];
    calibration_board_uid(uid);
    uart_write("INFO API=1");
    field_u32("FWVER", FIRMWARE_VERSION);
    uart_write(" RS485API=1 CANAPI=1");
    field_u32("NODE", g_rs485.node);
    field_u32("CANID", g_can.node);
    uart_write(" UID=");
    for (unsigned word = 0U; word < 3U; ++word) {
        for (unsigned digit = 0U; digit < 8U; ++digit) {
            uart_putc(hex[(uid[word] >> (28U - 4U * digit)) & 15U]);
        }
    }
    field_u32("CSHUNTuOhm", MOTOR_CURRENT_SENSE_SHUNT_UOHM);
    field_u32("CSENSEuVA", MOTOR_CURRENT_SENSE_UV_PER_A);
    uart_write(MOTOR_WIRING_UVW ? " WIRING=UVW" : " WIRING=VWU");
    uart_write(" BOARD=CP2624V02 ENCRES=16384 HW=STM32G473"
               " CAPS=TELEM,PARAMS,SPEED,IFSPEED,POSITION,CURRENTCFG,TUNE,CALSTORE,"
               "PARAMSTORE,PROFILE,POSSTORE,HOLDCFG,CPUFAULT,CANOPEN,ARM\r\n");
}

static void print_telemetry(const motor_feedback_t *f, uint32_t now)
{
    uart_write("TELEM API=1");
    field_u32("MS", now);
    field_text("ST", startup_state_name(g_ctl.state));
    field_u32("START", g_ctl.start_requested ? 1U : 0U);
    field_text("AST", adc_self_test_name(f->adc_self_test));
    field_text("MODE", control_mode_name(f->mode));
    field_u32("EN", f->enabled ? 1U : 0U);
    field_u32("MOE", f->pwm_main_output_enabled ? 1U : 0U);
    field_u32("FLT", f->fault_flags);
    field_u32("ANG", f->encoder_raw_angle);
    field_u32("ENC", f->encoder_valid ? 1U : 0U);
    field_i32("SPDm", f->speed_mrpm);
    field_u32("SPDV", f->speed_feedback_valid ? 1U : 0U);
    uart_write(" POS=");
    uart_write_i64(f->position_counts);
    uart_write(" POSAPI=1");
    field_u32("POSVALID", motor_control_position_valid() ? 1U : 0U);
    field_u32("PFAIL", motor_control_power_loss_latched() ? 1U : 0U);
    field_i32("PTGT", f->target_position_counts);
    field_i32("IQ", f->current_q_ma);
    field_i32("IQref", f->current_q_reference_ma);
    field_i32("ID", f->current_d_ma);
    field_i32("PCMDm", f->position_speed_reference_mrpm);
    field_i32("TGTm", f->ramped_target_speed_mrpm);
    field_u32("IQLIM", f->speed_current_limit_ma);
    field_u32("VSAT", f->current_pi_saturated ? 1U : 0U);
    field_u32("VMOD", f->voltage_magnitude_permille);
    field_u32("VLIM", f->current_pi_limit_permille);
    field_u32("PHOLD", f->position_holding ? 1U : 0U);
    field_u32("BUSmV", f->bus_mv);
    field_i32("MOSmC", f->mos_temperature_mc);
    field_u32("MOSOK", f->mos_ntc_valid ? 1U : 0U);
    field_i32("MOTmC", f->motor_temperature_mc);
    field_u32("MOTOK", f->motor_ntc_valid ? 1U : 0U);
    field_u32("MTYPE", (uint32_t)f->motor_type);
    field_u32("MCONF", f->motor_confirmed ? 1U : 0U);
    field_u32("GEAR", f->gear_ratio);
    field_u32("RMAX", f->speed_limit_rpm);
    field_u32("CANOWN", joint_can_owns_control(&g_can) ? 1U : 0U);
    {
        uint32_t tec, rec, bus_off, lost;
        fdcan_transport_counters(&tec, &rec, &bus_off, &lost);
        field_u32("CANTEC", tec);
        field_u32("CANREC", rec);
        field_u32("CANBO", bus_off);
        field_u32("CANLOST", lost);
    }
    field_u32("PLIM", f->position_limits_enabled ? 1U : 0U);
    field_u32("CAL", f->calibrated ? 1U : 0U);
    field_u32("PVEL", f->position_max_speed_rpm);
    field_u32("INPOS", f->position_reached ? 1U : 0U);
    field_u32("PWR", f->power_fault_flags);
    field_u32("READY", motor_control_ready_to_start() ? 1U : 0U);
    field_u32("HAGE", f->host_age_ms);
    field_u32("RSERR", g_rs485_errors);
    arm_status_t arm;
    motor_control_arm_status(&arm);
    field_u32("ARMST", (uint32_t)arm.state);
    field_u32("ARMCALP", arm.progress);
    field_u32("ARMOK", arm.ok ? 1U : 0U);
    field_i32("ARMANG", arm.angle_mdeg);
    field_i32("ARMTGT", arm.target_mdeg);
    field_i32("ARMVEL", arm.velocity_mdps);
    field_i32("ARMERR", arm.error_mdeg);
    field_u32("ARMSETMS", arm.settle_ms);
    field_u32("ARMN", arm.moves);
    field_u32("ARMFAIL", (uint32_t)arm.fail);
    field_u32("ARMBR", (uint32_t)arm.bridge);
    field_u32("ARMSW", arm.swinging ? 1U : 0U);
    field_i32("ARMBL", arm.backlash_mdeg);
    field_i32("ARMBLSP", arm.backlash_spread_mdeg);
    field_u32("ARMBLN", arm.backlash_valid);
    field_u32("ARMBLF", (uint32_t)arm.backlash_fail);
    uart_write("\r\n");
}

static int32_t round_float(float value)
{
    if (value > 2.0e9f) { return 2000000000; }
    if (value < -2.0e9f) { return -2000000000; }
    return (int32_t)(value + (value >= 0.0f ? 0.5f : -0.5f));
}

static void print_arm_parameters(void)
{
    const float per_degree = 3.14159265f / 180.0f;
    arm_report_t r;
    motor_control_arm_report(&r);
    field_i32("ARMLOADG", r.load_g);
    field_i32("ARMLOADMM", r.load_mm);
    field_i32("ARMG", r.model_ready ? round_float(r.model.gs * 1000.0f) : 0);
    field_i32("ARMGC", r.model_ready ? round_float(r.model.gc * 1000.0f) : 0);
    uart_write(" ARMDOWN=");
    uart_write_i64(r.zero_valid ? r.down_counts : 0);
    field_i32("ARMFP", r.model_ready ? round_float(r.model.fp * 1000.0f) : 0);
    field_i32("ARMFN", r.model_ready ? round_float(r.model.fn * 1000.0f) : 0);
    field_i32("ARMB", r.model_ready ? round_float(r.model.b * 1000.0f * per_degree) : 0);
    field_i32("ARMJ", r.model_ready ? round_float(r.model.j * 1000000.0f * per_degree) : 0);
    field_i32("ARMKT", round_float(r.kt * 1000.0f));
    field_u32("ARMVMAX", r.config.vmax);
    field_u32("ARMACC", r.config.acc);
    field_u32("ARMDEC", r.config.dec);
    field_u32("ARMCUR", r.config.cur);
    field_u32("ARMVDN", r.config.down);
    field_u32("ARMDUMP", r.config.dump);
    field_u32("ARMIMAX", (uint32_t)round_float(r.i_max * 1000.0f));
}

/* ARMLOG N=k L1=start,target,error,overshoot,peak,settle,g,mm ... oldest first. */
static void print_arm_log(void)
{
    arm_log_t entry;
    unsigned count = 0U;
    (void)motor_control_arm_log(0U, &entry, &count);
    uart_write("ARMLOG API=1");
    field_u32("N", count);
    for (unsigned i = 0U; i < count; ++i) {
        if (!motor_control_arm_log(i, &entry, &count)) { break; }
        uart_write(" L");
        uart_write_u32(i + 1U);
        uart_putc('=');
        uart_write_i32(entry.start_mdeg); uart_putc(',');
        uart_write_i32(entry.target_mdeg); uart_putc(',');
        uart_write_i32(entry.error_mdeg); uart_putc(',');
        uart_write_i32(entry.overshoot_mdeg); uart_putc(',');
        uart_write_u32(entry.peak_dps); uart_putc(',');
        uart_write_u32(entry.settle_ms); uart_putc(',');
        uart_write_i32(entry.load_g); uart_putc(',');
        uart_write_i32(entry.load_mm);
    }
    uart_write("\r\n");
}

/* ARMBLLOG R=mdeg SP=mdeg N=valid F=fail S1=dir,mdeg,free_ma,ripple_ma,fit_n,bad ... per pair. */
static void print_arm_backlash_log(void)
{
    static arm_bl_report_t r; /* 100+ bytes: off the stack */
    motor_control_arm_backlash_report(&r);
    uart_write("ARMBLLOG API=1");
    field_i32("R", r.result_mdeg);
    field_i32("SP", r.spread_mdeg);
    field_u32("N", r.valid);
    field_u32("F", (uint32_t)r.fail);
    for (unsigned i = 0U; i < r.done && i < ARM_BL_STROKES; ++i) {
        const arm_bl_stroke_t *s = &r.strokes[i];
        uart_write(" S");
        uart_write_u32(i + 1U);
        uart_putc('=');
        uart_write_i32(s->dir); uart_putc(',');
        uart_write_i32(s->backlash_mdeg); uart_putc(',');
        uart_write_i32(s->free_ma); uart_putc(',');
        uart_write_u32(s->ripple_ma); uart_putc(',');
        uart_write_u32(s->leave_n); uart_putc(',');
        uart_write_u32(s->bad_at);
    }
    uart_write("\r\n");
}

static void print_parameters(const motor_feedback_t *f)
{
    motor_loop_config_t loops;
    motor_current_config_t current;
    motor_position_hold_config_t hold;
    uint16_t used;
    motor_control_get_loop_config(&loops);
    motor_control_get_current_config(&current, &used);
    motor_control_get_position_hold_config(&hold);
    uart_write("PARAMS API=1 TAPI=1 CAPI=1 NVAPI=1 HAPI=1");
    field_u32("HSTIFF", hold.stiffness_ma_degree);
    field_u32("HDAMP", hold.damping_ma_rpm);
    field_u32("HCUR", hold.current_ma);
    field_u32("SKP", loops.speed_kp);
    field_u32("SKI", loops.speed_ki);
    field_u32("PPK", loops.position_kp);
    field_u32("SWIN", loops.speed_window_ms);
    field_u32("IMAX", motor_type_current_max_ma(f->motor_type));
    field_u32("ICC", current.continuous_ma);
    field_u32("ICP", current.peak_ma);
    field_u32("IPT", current.peak_ms);
    field_u32("IRT", current.recovery_ms);
    field_u32("IRATE", current.rise_ma_s);
    field_u32("IFRATE", current.fall_ma_s);
    field_u32("IUSED", used);
    field_u32("NVCAL", motor_control_saved_calibration_status());
    field_u32("NVE0", motor_control_saved_calibration_zero());
    field_u32("MTYPE", (uint32_t)f->motor_type);
    field_u32("MCONF", f->motor_confirmed ? 1U : 0U);
    field_u32("GEAR", f->gear_ratio);
    field_u32("POLES", f->pole_pairs);
    field_i32("EDIR", MOTOR_ENCODER_DIRECTION);
    field_u32("E0", f->encoder_zero_angle);
    field_u32("Uoff", f->adc_u_offset);
    field_u32("Voff", f->adc_v_offset);
    field_u32("PERF", f->performance_mode ? 1U : 0U);
    field_u32("RMAX", f->speed_limit_rpm);
    field_u32("PVEL", f->position_max_speed_rpm);
    field_u32("VLIM", f->current_pi_limit_permille);
    field_u32("SMOD", f->speed_start_modulation_permille);
    field_u32("PLIM", f->position_limits_enabled ? 1U : 0U);
    field_i32("PMIN", f->position_min_counts);
    field_i32("PMAX", f->position_max_counts);
    field_u32("CANID", g_can.node);
    field_u32("NODE", g_rs485.node);
    field_u32("BAUD", DEBUG_UART_BAUDRATE);
    field_u32("CAL", f->calibrated ? 1U : 0U);
    uart_write(" ENCTYPE=MT6816 ENC2=0 CANBAUD=500000");
    field_u32("BUSUV", MOTOR_BUS_MIN_MV);
    field_u32("BUSOV", MOTOR_BUS_MAX_MV);
    field_i32("MOSTMAX", MOTOR_MOS_TEMP_LIMIT_MC);
    field_i32("MOTTMAX", MOTOR_MOTOR_TEMP_LIMIT_MC);
    uart_write(" MOSPROT=1");
    field_u32("MOSDELAY", MOTOR_MOS_TEMP_TRIP_MS);
    uart_write(" MOTPROT=0 BUSPROT=1 BUSIPROT=0 CFGAPI=1");
    field_u32("NVPARAM", motor_control_saved_parameter_status());
    field_u32("NVSEQ", motor_control_saved_parameter_sequence());
    field_u32("NVMOTOR", motor_control_saved_parameter_motor());
    field_u32("CFGDIRTY", motor_control_parameters_dirty() ? 1U : 0U);
    uart_write(" PROFILEAPI=1");
    field_u32("PROFILE", motor_control_profile_enabled() ? 1U : 0U);
    print_arm_parameters();
    uart_write(" ENCRES=16384\r\n");
}

static void print_cpu_fault(void)
{
    uart_write("CPUFAULT API=1");
    field_u32("VALID", cpu_fault_valid() ? 1U : 0U);
    field_u32("PENDING", cpu_fault_pending() ? 1U : 0U);
    field_u32("FWVER", cpu_fault_word(CF_VERSION));
    field_u32("PC", cpu_fault_word(CF_PC));
    field_u32("LR", cpu_fault_word(CF_LR));
    field_u32("CFSR", cpu_fault_word(CF_CFSR));
    field_u32("HFSR", cpu_fault_word(CF_HFSR));
    for (unsigned i = 0; i < CPU_FAULT_WORDS; ++i) {
        uart_putc(' ');
        uart_putc('W');
        uart_write_u32(i);
        uart_putc('=');
        uart_write_u32(cpu_fault_word(i));
    }
    uart_write("\r\n");
}

static void print_help(void)
{
    uart_write("HELP MOTOR 1..4 (1=100-6 2=100-36 3=86-6 4=86-36, required after reset);"
               " SPEED rpm (0 or +/-10..RMAX); IFSPEED rpm (no encoder); POSITION counts; MOVE counts; HOLD; STOP;"
               " ZEROPOS; PERF 0/1; PVEL rpm; VLIM 20..1350; STARTMOD 40..200;"
               " LIMIT min max / LIMIT OFF; TUNE skp ski ppk swin / TUNE RESET;"
               " CURRENT icc icp ipt irt irate ifrate / CURRENT RESET;"
               " HOLDCFG stiff damp cur / HOLDCFG RESET; CALSAVE CALLOAD CALCLEAR;"
               " PARAMSAVE PARAMLOAD PARAMDEFAULT PROFILESAVE; INFO TELEM PARAMS CPUFAULT PING;"
               " CANID 1..127; CANRESET; RESET (latched fault only);"
               " ARMLOAD g mm; ARMCAL; ARM mdeg; ARMSWING a b; ARMHOLD;"
               " ARMCFG vmax acc dec cur [down [dump]] / ARMCFG RESET; ARMLOG; ARMFORGET; ARMBL; ARMBLLOG\r\n");
}

/* --------------------------------------------------------- commands */

static bool configuration_window(void)
{
    return g_ctl.state == STARTUP_WAIT_READY && !g_ctl.start_requested;
}

static void stop_motion(uint32_t now)
{
    motor_control_arm_cancel();
    g_ctl.start_requested = false;
    g_ctl.can_motion = false;
    g_ctl.hold_on_entry = false;
    reset_direction_tracking();
    motor_control_set_speed_target(0);
    (void)motor_control_set_position_target(0);
    g_ctl.commanded_position_counts = 0;
    g_ctl.commanded_mode = MOTOR_MODE_SPEED_CLOSED_LOOP;
    (void)motor_control_set_enable(false);
    if (g_ctl.state != STARTUP_FAULT) {
        g_ctl.state = STARTUP_WAIT_READY;
        g_ctl.state_since_ms = now;
    }
}

static void reset_after_reply(void)
{
    uart_write("OK RESETTING\r\n");
    if (g_can_text.collecting) {
        /* Leave the host 500 ms to read the reply from 0x2020. */
        finish_transport_replies();
        uint32_t reset_wait = g_milliseconds;
        while (g_milliseconds - reset_wait < 500U) {
            can_service(g_milliseconds);
            independent_watchdog_service();
        }
    }
    if (g_rs485.collecting) {
        joint_rs485_finish(&g_rs485);
        uint32_t reset_wait = g_milliseconds;
        while (g_rs485.tx_size && g_milliseconds - reset_wait < 500U) {
            rs485_service(g_milliseconds);
            independent_watchdog_service();
        }
    }
    uart_flush(50U);
    cpu_fault_acknowledge();
    NVIC_SystemReset();
}

/* NMT reset node, or a Fault Reset that joint_can accepted: let the SDO
 * answer and the EMCY leave the controller (at most 50 ms), then reset. */
static void can_reset_mcu(void)
{
    bool fault_reset = g_can_fault_reset;
    stop_motion(g_milliseconds);
    uint32_t started = g_milliseconds;
    while (g_milliseconds - started < 50U) {
        fdcan_transport_service(g_milliseconds);
        joint_can_process(&g_can);
        if (g_milliseconds - started >= 2U && fdcan_transport_tx_idle()) { break; }
        independent_watchdog_service();
    }
    uart_flush(50U);
    if (fault_reset) { cpu_fault_acknowledge(); }
    NVIC_SystemReset();
}

static void handle_arm_motion(const joint_command_t *command)
{
    if (g_ctl.state == STARTUP_FAULT) {
        uart_write("ERR FAULT RESET REQUIRED\r\n");
        return;
    }
    if (g_ctl.state != STARTUP_WAIT_READY && g_ctl.state != STARTUP_RUN) {
        uart_write("ERR ARM REQUIRES WAIT OR RUN\r\n");
        return;
    }
    if (g_ctl.state == STARTUP_WAIT_READY && !motor_control_ready_to_start()) {
        g_ctl.start_requested = false;
        uart_write("ERR NOT READY; CHECK TELEM READY/ENC/FLT\r\n");
        return;
    }
    arm_request_t request = command->type == CMD_ARM_CAL ? ARM_REQ_CAL :
        (command->type == CMD_ARM_MOVE ? ARM_REQ_MOVE :
         (command->type == CMD_ARM_SWING ? ARM_REQ_SWING :
          (command->type == CMD_ARM_BACKLASH ? ARM_REQ_BACKLASH : ARM_REQ_HOLD)));
    int result = request == ARM_REQ_SWING ?
        motor_control_arm_swing(command->value, command->value_max) :
        motor_control_arm_request(request, command->value);
    if (result != ARM_OK) {
        uart_write(result == ARM_ERR_NOT_CAL ? "ERR ARM NOT CALIBRATED\r\n" :
                   result == ARM_ERR_RANGE ? "ERR ARM RANGE\r\n" :
                   result == ARM_ERR_CURRENT ? "ERR ARM CURRENT\r\n" :
                   result == ARM_ERR_LOAD ? "ERR ARM LOAD\r\n" : "ERR ARM CALIBRATING\r\n");
        return;
    }
    g_ctl.commanded_mode = MOTOR_MODE_ARM;
    g_ctl.hold_on_entry = false;
    if (g_ctl.state == STARTUP_RUN) {
        if (!motor_control_enter_arm_mode()) {
            motor_control_arm_cancel();
            uart_write("ERR ARM MODE FAILED\r\n");
            return;
        }
    } else {
        g_ctl.start_requested = true;
        g_ctl.ready_qualifying = false;
    }
    if (request == ARM_REQ_CAL) {
        uart_write("OK ARMCAL STARTED\r\n");
    } else if (request == ARM_REQ_BACKLASH) {
        uart_write("OK ARMBL STARTED\r\n");
    } else if (request == ARM_REQ_MOVE) {
        uart_write("OK ARM TARGET=");
        uart_write_i32(command->value);
        uart_write("\r\n");
    } else if (request == ARM_REQ_SWING) {
        uart_write("OK ARMSWING A=");
        uart_write_i32(command->value);
        uart_write(" B=");
        uart_write_i32(command->value_max);
        uart_write("\r\n");
    } else {
        arm_status_t arm;
        motor_control_arm_status(&arm);
        uart_write("OK ARMHOLD ANG=");
        uart_write_i32(arm.angle_mdeg);
        uart_write("\r\n");
    }
}

static void handle_command(command_source_t source, joint_command_t *command, uint32_t now)
{
    motor_feedback_t *f = &g_feedback;
    const joint_command_type_t type = command->type;
    (void)motor_control_get_feedback(f);

    if (source == SOURCE_CAN_TEXT) {
        /* 0x2020 carries queries and parameters; motion goes through CiA 402. */
        const char *refused = joint_command_can_text_error(type);
        if (refused) {
            uart_write(refused);
            return;
        }
    }
    if (type == CMD_STOP) {
        /* STOP from any link: PWM off now, the CiA 402 drive back to
         * Switch On Disabled. */
        joint_can_local_stop(&g_can);
        (void)motor_control_set_enable(false);
    }
    /* 0x2020 lets only swing-arm motion through: it runs as local motion
     * while the CiA 402 drive is in Switch On Disabled. */
    if (joint_command_is_motion(type) && joint_can_owns_control(&g_can)) {
        uart_write("ERR CAN OWNS CONTROL\r\n");
        return;
    }
    if (type != CMD_INVALID && type != CMD_NONE && !joint_can_owns_control(&g_can)) {
        motor_control_host_heartbeat();
    }
    if ((type == CMD_SPEED || type == CMD_START || type == CMD_IFSPEED) &&
        absolute_i32(command->speed_mrpm) > (int32_t)motor_control_speed_limit_rpm() * 1000) {
        uart_write("ERR SPEED EXCEEDS MOTOR RMAX\r\n");
        return;
    }
    if (!f->motor_confirmed && joint_command_is_motion(type)) {
        g_ctl.start_requested = false;
        g_ctl.ready_qualifying = false;
        uart_write("ERR MOTOR SELECTION REQUIRED; USE MOTOR 1..4\r\n");
        return;
    }
    /* The closed loops cannot take over a rotor whose angle nobody measured. */
    if (f->mode == MOTOR_MODE_IF_SPEED && joint_command_is_motion(type) && type != CMD_IFSPEED) {
        uart_write("ERR IFSPEED RUNNING; STOP FIRST\r\n");
        return;
    }

    switch (type) {
    case CMD_PING:
        uart_write("OK PING\r\n");
        break;

    case CMD_CAN_ID:
    case CMD_CAN_RESET:
        if (!f->enabled && !f->pwm_main_output_enabled && !g_ctl.start_requested &&
            !joint_can_owns_control(&g_can) &&
            (g_ctl.state == STARTUP_WAIT_READY || g_ctl.state == STARTUP_FAULT)) {
            can_initialize(type == CMD_CAN_ID ? (uint8_t)command->value : g_can.node, now);
            uart_write(g_can_initialized ? (type == CMD_CAN_ID ? "OK CANID\r\n" : "OK CANRESET\r\n") :
                       "ERR CAN INIT\r\n");
        } else {
            uart_write("ERR CAN CONFIG REQUIRES STOP\r\n");
        }
        break;

    case CMD_PARAM_SAVE:
    case CMD_PARAM_LOAD:
    case CMD_PARAM_DEFAULT: {
        bool ok = false;
        if (configuration_window()) {
            ok = type == CMD_PARAM_SAVE ? motor_control_save_parameters() :
                 type == CMD_PARAM_LOAD ? motor_control_load_parameters() :
                                          motor_control_default_parameters();
        }
        if (ok) {
            uart_write(type == CMD_PARAM_SAVE ? "OK PARAMSAVE\r\n" :
                       type == CMD_PARAM_LOAD ? "OK PARAMLOAD\r\n" : "OK PARAMDEFAULT\r\n");
        } else {
            uart_write("ERR PARAMETERS STATE/STORAGE/BINDING/RANGE; SAVED LIMITS MUST INCLUDE ZERO\r\n");
        }
        break;
    }

    case CMD_PROFILE_SAVE:
        if (configuration_window() && motor_control_save_profile()) {
            uart_write("OK PROFILESAVE\r\n");
        } else {
            uart_write("ERR PROFILE REQUIRES STOPPED VALID CONFIGURATION\r\n");
        }
        break;

    case CMD_CURRENT_CONFIG:
        if (command->use_defaults) {
            motor_control_get_default_current_config(&command->current_config);
        }
        if (configuration_window() && motor_control_set_current_config(&command->current_config)) {
            uart_write("OK CURRENT\r\n");
        } else {
            uart_write("ERR CURRENT REQUIRES STOPPED AND VALID RANGE\r\n");
        }
        break;

    case CMD_CAL_SAVE:
    case CMD_CAL_LOAD:
    case CMD_CAL_CLEAR: {
        bool ok = false;
        if (configuration_window()) {
            ok = type == CMD_CAL_SAVE ? motor_control_save_calibration() :
                 type == CMD_CAL_LOAD ? motor_control_restore_calibration() :
                                        motor_control_clear_calibration();
        }
        if (!ok) {
            uart_write("ERR CALIBRATION STORAGE/STATE/BINDING; KEEP PWM OFF\r\n");
        } else {
            uart_write(type == CMD_CAL_SAVE ? "OK CALSAVE\r\n" :
                       type == CMD_CAL_LOAD ? "OK CALLOAD\r\n" : "OK CALCLEAR\r\n");
        }
        break;
    }

    case CMD_HOLD_CONFIG:
        if (command->use_defaults) {
            motor_control_get_default_position_hold_config(&command->hold_config);
        }
        if (configuration_window() && motor_control_set_position_hold_config(&command->hold_config)) {
            uart_write("OK HOLDCFG\r\n");
        } else {
            uart_write("ERR HOLDCFG REQUIRES STOPPED AND VALID RANGE\r\n");
        }
        break;

    case CMD_TUNE:
        if (configuration_window() && motor_control_set_loop_config(&command->loop_config)) {
            uart_write("OK TUNE\r\n");
        } else {
            uart_write("ERR TUNE REQUIRES CONFIRMED WAIT PWM OFF AND VALID RANGE\r\n");
        }
        break;

    case CMD_PERFORMANCE:
        if (configuration_window() && motor_control_set_performance(command->value != 0)) {
            uart_write("OK PERF=");
            uart_write_i32(command->value);
            uart_write("\r\n");
        } else {
            uart_write("ERR PERF REQUIRES CONFIRMED WAIT PWM OFF\r\n");
        }
        break;

    case CMD_POSITION_VELOCITY:
        if (configuration_window() && motor_control_set_position_max_speed((uint16_t)command->value)) {
            uart_write("OK PVEL\r\n");
        } else {
            uart_write("ERR PVEL REQUIRES WAIT AND 1..RMAX\r\n");
        }
        break;

    case CMD_POSITION_LIMIT:
        if (configuration_window() &&
            motor_control_set_position_limits(command->has_speed, command->value, command->value_max)) {
            uart_write("OK LIMIT\r\n");
        } else {
            uart_write("ERR LIMIT REQUIRES WAIT AND CURRENT POSITION IN RANGE\r\n");
        }
        break;

    case CMD_ZERO_POSITION:
        /* The new origin is only kept (saved) for a confirmed motor. */
        if (!f->motor_confirmed) {
            uart_write("ERR ZEROPOS REQUIRES MOTOR SELECTION; USE MOTOR 1..4\r\n");
        } else if (configuration_window() && motor_control_zero_position()) {
            g_ctl.commanded_position_counts = 0;
            uart_write("OK ZEROPOS\r\n");
        } else {
            uart_write("ERR ZEROPOS REQUIRES STOPPED LIMIT OFF\r\n");
        }
        break;

    case CMD_MOTOR:
        if (joint_can_owns_control(&g_can)) {
            uart_write("ERR CAN OWNS CONTROL\r\n");
            break;
        }
        if (configuration_window() && !f->enabled && !f->pwm_main_output_enabled &&
            f->fault_flags == MOTOR_FAULT_NONE && motor_control_select_motor(command->motor_type)) {
            reset_direction_tracking();
            g_ctl.state_since_ms = now;
            g_ctl.commanded_speed_mrpm = 0;
            g_ctl.commanded_position_counts = 0;
            g_ctl.commanded_mode = MOTOR_MODE_SPEED_CLOSED_LOOP;
            uart_write("OK MOTOR TYPE=");
            uart_write_u32((uint32_t)command->motor_type);
            uart_write("\r\n");
        } else {
            uart_write("ERR MOTOR REQUIRES WAIT PWM OFF NO FAULT NO QUEUED START\r\n");
        }
        break;

    case CMD_START:
        if (g_ctl.state == STARTUP_FAULT) {
            uart_write("ERR FAULT RESET REQUIRED\r\n");
        } else if (g_ctl.state != STARTUP_WAIT_READY) {
            uart_write("ERR ALREADY ACTIVE; USE SPEED OR STOP\r\n");
        } else if (!motor_control_ready_to_start()) {
            g_ctl.start_requested = false;
            uart_write("ERR NOT READY; CHECK TELEM READY/ENC/FLT\r\n");
        } else {
            g_ctl.commanded_mode = MOTOR_MODE_SPEED_CLOSED_LOOP;
            if (command->has_speed) { g_ctl.commanded_speed_mrpm = command->speed_mrpm; }
            g_ctl.ready_qualifying = false;
            g_ctl.start_requested = g_ctl.commanded_speed_mrpm != 0;
            if (g_ctl.start_requested) {
                uart_write("OK START QUEUED RPM=");
                uart_write_i32(g_ctl.commanded_speed_mrpm / 1000);
                uart_write("\r\n");
            } else {
                uart_write("OK START PRESET RPM=0; PWM OFF\r\n");
            }
        }
        break;

    case CMD_STOP:
        stop_motion(now);
        if (motor_control_arm_braking()) {
            uart_write(g_ctl.state != STARTUP_FAULT ? "OK STOP ARM BRAKE\r\n" :
                       "OK STOP ARM BRAKE; FAULT LATCHED\r\n");
        } else {
            uart_write(g_ctl.state != STARTUP_FAULT ? "OK STOP PWM OFF\r\n" :
                       "OK STOP PWM OFF; FAULT LATCHED\r\n");
        }
        break;

    case CMD_ARM_LOAD:
        if (motor_control_arm_set_load(command->value, command->value_max)) {
            uart_write("OK ARMLOAD G=");
            uart_write_i32(command->value);
            uart_write(" MM=");
            uart_write_i32(command->value_max);
            uart_write("\r\n");
        } else {
            uart_write("ERR ARMLOAD REQUIRES ARM STOPPED\r\n");
        }
        break;

    case CMD_ARM_CONFIG:
        uart_write(motor_control_arm_set_config(&command->arm_config) ? "OK ARMCFG\r\n" :
                   "ERR ARMCFG RANGE OR CALIBRATING\r\n");
        break;

    case CMD_ARM_FORGET:
        motor_control_arm_forget();
        uart_write("OK ARMFORGET\r\n");
        break;

    case CMD_ARM_LOG:
        print_arm_log();
        break;

    case CMD_ARM_BL_LOG:
        print_arm_backlash_log();
        break;

    case CMD_ARM_CAL:
    case CMD_ARM_MOVE:
    case CMD_ARM_HOLD:
    case CMD_ARM_SWING:
    case CMD_ARM_BACKLASH:
        handle_arm_motion(command);
        break;

    case CMD_IFSPEED:
        if (g_ctl.state == STARTUP_FAULT) {
            uart_write("ERR FAULT RESET REQUIRED\r\n");
            break;
        }
        if (f->mode == MOTOR_MODE_IF_SPEED) {
            (void)motor_control_set_if_speed_target(command->speed_mrpm);
        } else if (g_ctl.state != STARTUP_WAIT_READY || g_ctl.start_requested ||
                   motor_control_arm_braking()) {
            uart_write("ERR IFSPEED REQUIRES WAIT PWM OFF\r\n");
            break;
        } else if (command->speed_mrpm == 0) {
            uart_write("OK IFSPEED PRESET RPM=0; PWM OFF\r\n");
            break;
        } else if (!motor_control_start_if_speed(command->speed_mrpm)) {
            uart_write("ERR NOT READY; CHECK TELEM FLT\r\n");
            break;
        } else {
            g_ctl.commanded_mode = MOTOR_MODE_IF_SPEED;
            g_ctl.can_motion = false;
            g_ctl.state = STARTUP_RUN;
            g_ctl.state_since_ms = now;
        }
        uart_write("OK IFSPEED RPM=");
        uart_write_i32(command->speed_mrpm / 1000);
        uart_write("\r\n");
        break;

    case CMD_SPEED:
        if (g_ctl.state != STARTUP_WAIT_READY && g_ctl.state != STARTUP_RUN) {
            uart_write(g_ctl.state == STARTUP_FAULT ? "ERR FAULT RESET REQUIRED\r\n" :
                       "ERR SPEED REQUIRES WAIT OR RUN\r\n");
            break;
        }
        g_ctl.commanded_speed_mrpm = command->speed_mrpm;
        g_ctl.commanded_mode = MOTOR_MODE_SPEED_CLOSED_LOOP;
        if (g_ctl.state == STARTUP_RUN) {
            motor_control_set_speed_target(g_ctl.commanded_speed_mrpm);
            if (motor_control_enter_speed_closed_loop()) {
                uart_write("OK SPEED RPM=");
                uart_write_i32(g_ctl.commanded_speed_mrpm / 1000);
                uart_write("\r\n");
            } else {
                uart_write("ERR SPEED MODE FAILED\r\n");
            }
        } else if (g_ctl.commanded_speed_mrpm == 0) {
            g_ctl.start_requested = false;
            g_ctl.ready_qualifying = false;
            uart_write("OK SPEED PRESET RPM=0; PWM OFF\r\n");
        } else if (!motor_control_ready_to_start()) {
            g_ctl.start_requested = false;
            uart_write("ERR NOT READY; CHECK TELEM READY/ENC/FLT\r\n");
        } else {
            g_ctl.start_requested = true;
            g_ctl.ready_qualifying = false;
            uart_write("OK SPEED START QUEUED RPM=");
            uart_write_i32(g_ctl.commanded_speed_mrpm / 1000);
            uart_write("\r\n");
        }
        break;

    case CMD_POSITION:
    case CMD_MOVE:
    case CMD_HOLD: {
        if (g_ctl.state != STARTUP_WAIT_READY && g_ctl.state != STARTUP_RUN) {
            uart_write(g_ctl.state == STARTUP_FAULT ? "ERR FAULT RESET REQUIRED\r\n" :
                       "ERR POSITION REQUIRES WAIT OR RUN\r\n");
            break;
        }
        if (g_ctl.state == STARTUP_WAIT_READY && !motor_control_ready_to_start()) {
            g_ctl.start_requested = false;
            uart_write("ERR NOT READY; CHECK TELEM READY/ENC/FLT\r\n");
            break;
        }
        int64_t target = command->value;
        if (type == CMD_MOVE) {
            if (!motor_control_position_target_valid(f->position_counts)) {
                uart_write("ERR POSITION OUT OF RANGE; STOP AND ZEROPOS\r\n");
                break;
            }
            target += f->position_counts;
        } else if (type == CMD_HOLD) {
            target = f->position_counts;
        }
        if (!motor_control_position_target_valid(target) ||
            !motor_control_set_position_target((int32_t)target)) {
            uart_write("ERR POSITION LIMIT\r\n");
            break;
        }
        g_ctl.commanded_position_counts = (int32_t)target;
        g_ctl.commanded_mode = MOTOR_MODE_POSITION_CLOSED_LOOP;
        if (g_ctl.state == STARTUP_RUN) {
            if (!motor_control_enter_position_closed_loop()) {
                uart_write("ERR POSITION MODE FAILED\r\n");
                break;
            }
        } else {
            g_ctl.start_requested = true;
            g_ctl.ready_qualifying = false;
        }
        uart_write("OK POSITION COUNTS=");
        uart_write_i32(g_ctl.commanded_position_counts);
        uart_write("\r\n");
        break;
    }

    case CMD_VLIM:
        if (configuration_window() && motor_control_set_voltage_limit(command->voltage_limit_permille)) {
            uart_write("OK VLIM=");
            uart_write_u32(command->voltage_limit_permille);
            uart_write("\r\n");
        } else {
            uart_write("ERR VLIM REQUIRES WAIT PWM OFF AND MODEL RANGE\r\n");
        }
        break;

    case CMD_START_MODULATION:
        if (configuration_window() && !f->enabled &&
            motor_control_set_speed_start_modulation(command->startup_modulation_permille)) {
            uart_write("OK STARTMOD=");
            uart_write_u32(command->startup_modulation_permille);
            uart_write("\r\n");
        } else {
            uart_write("ERR STARTMOD REQUIRES WAIT PWM OFF\r\n");
        }
        break;

    case CMD_INFO:
        print_info();
        break;

    case CMD_CPU_FAULT:
        print_cpu_fault();
        break;

    case CMD_TELEM:
        print_telemetry(f, now);
        break;

    case CMD_PARAMS:
        print_parameters(f);
        break;

    case CMD_HELP:
        print_help();
        break;

    case CMD_RESET:
        if (g_ctl.state != STARTUP_FAULT) {
            uart_write("ERR RESET REQUIRES LATCHED FAULT\r\n");
        } else if (!f->fault_input_high) {
            uart_write("ERR RESET BLOCKED; PB10 ACTIVE\r\n");
        } else if (motor_control_arm_braking()) {
            /* A reset would drop the arm from where the brake holds it. */
            uart_write("ERR RESET BLOCKED; ARM BRAKING\r\n");
        } else if (soft_clear_comm_fault(now)) {
            uart_write("OK RESETTING SOFT\r\n");
        } else {
            reset_after_reply();
        }
        break;

    case CMD_NONE:
        break;

    case CMD_INVALID:
    default:
        uart_write("ERR COMMAND; SEND HELP\r\n");
        break;
    }
}

static bool fetch_command(command_source_t source, joint_command_t *command)
{
    char text[RS485_COMMAND_MAX + 1U];
    if (source == SOURCE_UART) {
        if (joint_rs485_command(&g_rs485, text)) {
            *command = joint_command_parse(text);
            return true;
        }
        return uart_poll_command(command);
    }
    if (!joint_rs485_command(&g_can_text, text)) { return false; }
    *command = joint_command_parse(text);
    return true;
}

/* ----------------------------------------------- startup state machine */

static bool direction_stationary_qualified(const motor_feedback_t *f, uint32_t now)
{
    bool low_speed = f->encoder_valid && f->speed_feedback_valid &&
        absolute_i32(f->speed_mrpm) <= START_DIRECTION_STABLE_MAX_SPEED_MRPM;
    bool zero_current = f->current_q_reference_ma == 0 &&
        absolute_i32(f->current_q_ma) <= START_DIRECTION_STABLE_MAX_CURRENT_MA;
    if (!low_speed || !zero_current) {
        g_ctl.stationary_qualifying = false;
        return false;
    }
    if (!g_ctl.stationary_qualifying) {
        g_ctl.stationary_qualifying = true;
        g_ctl.stationary_since_ms = now;
        g_ctl.stationary_anchor_angle = f->encoder_raw_angle;
        return false;
    }
    if (absolute_i32(raw_angle_delta(f->encoder_raw_angle, g_ctl.stationary_anchor_angle)) >
        START_DIRECTION_STABLE_MAX_DRIFT_COUNTS) {
        g_ctl.stationary_since_ms = now;
        g_ctl.stationary_anchor_angle = f->encoder_raw_angle;
        return false;
    }
    return (uint32_t)(now - g_ctl.stationary_since_ms) >= START_DIRECTION_STABLE_MS;
}

static void calibration_failed(uint32_t reason, const char *message)
{
    g_ctl.calibration_result = -1;
    g_ctl.probe_command_ma = 0;
    motor_control_latch_calibration_fault(reason);
    g_ctl.state = STARTUP_FAULT;
    uart_write(message);
}

static void report_settle_timeout(const char *what, const motor_feedback_t *f)
{
    uart_write("EVT DIRECTION ");
    uart_write(what);
    uart_write(" SETTLE TIMEOUT");
    field_i32("SPDm", f->speed_mrpm);
    field_u32("SPDV", f->speed_feedback_valid ? 1U : 0U);
    field_i32("IQ", f->current_q_ma);
    field_i32("IQref", f->current_q_reference_ma);
    uart_write("\r\n");
}

static bool enter_commanded_loop(const motor_feedback_t *f)
{
    if (g_ctl.commanded_mode == MOTOR_MODE_ARM) { return motor_control_enter_arm_mode(); }
    bool position = g_ctl.commanded_mode == MOTOR_MODE_POSITION_CLOSED_LOOP;
    if (g_ctl.hold_on_entry) {
        /* CiA 402 enable: hold where the loop starts, after any calibration
         * movement, not where the rotor was before alignment. */
        g_ctl.hold_on_entry = false;
        if (!motor_control_position_target_valid(f->position_counts)) { return false; }
        g_ctl.commanded_position_counts = (int32_t)f->position_counts;
    }
    if (!motor_control_set_position_target(g_ctl.commanded_position_counts) && position) { return false; }
    bool entered = position ?
        motor_control_enter_position_closed_loop() : motor_control_enter_speed_closed_loop();
    if (entered) {
        if (g_ctl.commanded_mode == MOTOR_MODE_POSITION_CLOSED_LOOP) {
            (void)motor_control_set_position_target(g_ctl.commanded_position_counts);
        } else {
            motor_control_set_speed_target(g_ctl.commanded_speed_mrpm);
        }
    }
    return entered;
}

static void service_wait_ready(const motor_feedback_t *f, uint32_t now)
{
    if (!g_ctl.start_requested || !motor_control_ready_to_start()) {
        g_ctl.ready_qualifying = false;
        return;
    }
    /* Calibration already verified this session (or restored from flash):
     * skip alignment and enter the loop directly from standstill. */
    /* The arm controller catches a sinking arm, so a braking arm need not stop. */
    if (motor_control_calibrated() && (absolute_i32(f->speed_mrpm) < 1000 ||
        (g_ctl.commanded_mode == MOTOR_MODE_ARM && motor_control_arm_braking()))) {
        (void)motor_control_set_position_target(g_ctl.commanded_position_counts);
        if (motor_control_set_enable(true)) {
            if (enter_commanded_loop(f)) {
                g_ctl.state = STARTUP_RUN;
                g_ctl.state_since_ms = now;
                g_ctl.start_requested = false;
                g_ctl.ready_qualifying = false;
                uart_write("EVT FAST START; CALIBRATION REUSED\r\n");
            } else {
                motor_control_latch_calibration_fault(JC_CAL_FAST_ENTRY);
                g_ctl.start_requested = false;
            }
        }
        return;
    }
    if (!g_ctl.ready_qualifying) {
        g_ctl.ready_qualifying = true;
        g_ctl.ready_since_ms = now;
        g_ctl.ready_anchor_angle = f->encoder_raw_angle;
    } else if (absolute_i32(raw_angle_delta(f->encoder_raw_angle, g_ctl.ready_anchor_angle)) >
               START_READY_MAX_MOVEMENT_COUNTS) {
        g_ctl.ready_since_ms = now;
        g_ctl.ready_anchor_angle = f->encoder_raw_angle;
    } else if ((uint32_t)(now - g_ctl.ready_since_ms) >= START_READY_QUALIFY_MS) {
        motor_control_set_open_loop_current(0U, START_ALIGN_CURRENT_MA);
        motor_control_set_open_loop_phase(0U);
        if (motor_control_set_enable(true)) {
            reset_direction_tracking();
            g_ctl.state = STARTUP_ALIGN;
            g_ctl.start_requested = false;
            g_ctl.state_since_ms = now;
            uart_write("EVT ALIGN START\r\n");
        } else {
            g_ctl.ready_qualifying = false;
        }
    }
}

static void service_startup(const motor_feedback_t *f, uint32_t now)
{
    switch (g_ctl.state) {
    case STARTUP_WAIT_READY:
        service_wait_ready(f, now);
        break;

    case STARTUP_ALIGN:
        if ((uint32_t)(now - g_ctl.state_since_ms) >= START_ALIGN_MS) {
            motor_control_set_open_loop_current(0U, START_ALIGN_CURRENT_MA);
            motor_control_set_open_loop_phase(0U);
            g_ctl.state = STARTUP_ZERO_SAMPLE;
            g_ctl.state_since_ms = now;
            g_ctl.ready_since_ms = now;
            g_ctl.ready_anchor_angle = f->encoder_raw_angle;
            uart_write("EVT ALIGN HOLD COMPLETE; E0 SAMPLE\r\n");
        }
        break;

    case STARTUP_ZERO_SAMPLE:
        if (absolute_i32(raw_angle_delta(f->encoder_raw_angle, g_ctl.ready_anchor_angle)) >
            START_ZERO_SAMPLE_MAX_DRIFT_COUNTS) {
            g_ctl.ready_anchor_angle = f->encoder_raw_angle;
            g_ctl.ready_since_ms = now;
        }
        if ((uint32_t)(now - g_ctl.state_since_ms) > START_ZERO_SAMPLE_TIMEOUT_MS) {
            /* The host recognises this exact unsolicited line. */
            calibration_failed(JC_CAL_ALIGN_UNSTABLE, "ERR ALIGNMENT NOT STABLE\r\n");
        } else if ((uint32_t)(now - g_ctl.ready_since_ms) >= START_ZERO_SAMPLE_MS) {
            bool configured = motor_control_configure_encoder(f->encoder_raw_angle);
            motor_control_set_speed_target(0);
            if (!configured || !motor_control_enter_direction_probe(0)) {
                calibration_failed(JC_CAL_ZERO_CONFIG, "EVT ZERO/DIRECTION CAL START FAILED\r\n");
            } else {
                reset_direction_tracking();
                g_ctl.state = STARTUP_DIRECTION_ARM;
                g_ctl.state_since_ms = now;
                uart_write("EVT DIRECTION PROBE SETTLE\r\n");
            }
        }
        break;

    case STARTUP_DIRECTION_ARM:
        if (direction_stationary_qualified(f, now)) {
            g_ctl.probe_anchor_position = f->position_counts;
            g_ctl.probe_attempt = 1U;
            g_ctl.probe_delta_counts = 0;
            if (motor_control_enter_direction_probe(START_DIRECTION_PROBE_CURRENT_MA)) {
                g_ctl.stationary_qualifying = false;
                g_ctl.probe_command_ma = START_DIRECTION_PROBE_CURRENT_MA;
                g_ctl.state = STARTUP_DIRECTION_PROBE;
                g_ctl.state_since_ms = now;
                uart_write("EVT DIRECTION PROBE TRY=1\r\n");
            } else {
                calibration_failed(JC_CAL_PROBE_ARM, "EVT DIRECTION PROBE ARM FAILED\r\n");
            }
        } else if ((uint32_t)(now - g_ctl.state_since_ms) >= START_DIRECTION_PHASE_TIMEOUT_MS) {
            report_settle_timeout("PRE-PROBE", f);
            calibration_failed(JC_CAL_PRE_SETTLE, "");
        }
        break;

    case STARTUP_DIRECTION_PROBE: {
        int64_t delta = f->position_counts - g_ctl.probe_anchor_position;
        uint32_t elapsed = (uint32_t)(now - g_ctl.state_since_ms);
        bool decision_ready = elapsed >= START_DIRECTION_PROBE_DECISION_MIN_MS;
        g_ctl.probe_delta_counts = delta;
        if (decision_ready && delta >= START_DIRECTION_PROBE_MIN_COUNTS) {
            (void)motor_control_enter_direction_probe(0);
            g_ctl.probe_command_ma = 0;
            g_ctl.flip_pending = false;
            g_ctl.direction_verified = true;
            g_ctl.stationary_qualifying = false;
            g_ctl.calibration_result = g_ctl.probe_attempt == 1U ? 1 : 2;
            g_ctl.state = STARTUP_DIRECTION_SETTLE;
            g_ctl.state_since_ms = now;
            uart_write("EVT DIRECTION PROBE POSITIVE");
            field_u32("TRY", g_ctl.probe_attempt);
            uart_write(" DELTA=");
            uart_write_i64(delta);
            uart_write("\r\n");
        } else if (decision_ready && delta <= -START_DIRECTION_PROBE_MIN_COUNTS) {
            (void)motor_control_enter_direction_probe(0);
            g_ctl.probe_command_ma = 0;
            if (g_ctl.probe_attempt == 1U) {
                g_ctl.flip_pending = true;
                g_ctl.direction_verified = false;
                g_ctl.stationary_qualifying = false;
                g_ctl.state = STARTUP_DIRECTION_SETTLE;
                g_ctl.state_since_ms = now;
                uart_write("EVT DIRECTION PROBE NEGATIVE; ZERO FLIP QUEUED DELTA=");
                uart_write_i64(delta);
                uart_write("\r\n");
            } else {
                calibration_failed(JC_CAL_WRONG_DIRECTION, "EVT DIRECTION CAL FAILED AFTER ZERO FLIP\r\n");
            }
        } else if (elapsed >= START_DIRECTION_PROBE_TIMEOUT_MS) {
            (void)motor_control_enter_direction_probe(0);
            calibration_failed(JC_CAL_NO_MOVEMENT, "EVT DIRECTION CAL NO MOVEMENT\r\n");
        } else if (elapsed >= START_DIRECTION_PROBE_BOOST_MS &&
                   g_ctl.probe_command_ma != START_DIRECTION_PROBE_BOOST_CURRENT_MA) {
            if (motor_control_enter_direction_probe(START_DIRECTION_PROBE_BOOST_CURRENT_MA)) {
                g_ctl.probe_command_ma = START_DIRECTION_PROBE_BOOST_CURRENT_MA;
                uart_write("EVT DIRECTION PROBE BOOST\r\n");
            }
        }
        break;
    }

    case STARTUP_DIRECTION_SETTLE:
        if (direction_stationary_qualified(f, now)) {
            if (g_ctl.flip_pending) {
                if (!motor_control_flip_electrical_zero() ||
                    !motor_control_enter_direction_probe(START_DIRECTION_PROBE_CURRENT_MA)) {
                    calibration_failed(JC_CAL_ZERO_FLIP, "EVT DIRECTION ZERO FLIP FAILED\r\n");
                } else {
                    g_ctl.probe_attempt = 2U;
                    g_ctl.probe_delta_counts = 0;
                    g_ctl.probe_anchor_position = f->position_counts;
                    g_ctl.probe_command_ma = START_DIRECTION_PROBE_CURRENT_MA;
                    g_ctl.flip_pending = false;
                    g_ctl.stationary_qualifying = false;
                    g_ctl.state = STARTUP_DIRECTION_PROBE;
                    g_ctl.state_since_ms = now;
                    uart_write("EVT DIRECTION ZERO FLIPPED; PROBE TRY=2\r\n");
                }
            } else if (g_ctl.direction_verified) {
                if (!enter_commanded_loop(f)) {
                    calibration_failed(JC_CAL_LOOP_ENTRY, "EVT DIRECTION CAL LOOP ENTRY FAILED\r\n");
                } else {
                    motor_control_confirm_calibration();
                    g_ctl.state = STARTUP_RUN;
                    g_ctl.state_since_ms = now;
                    uart_write(g_ctl.calibration_result == 1 ?
                               "EVT CALIBRATION PASS DIRECT" : "EVT CALIBRATION PASS ZERO_FLIPPED");
                    uart_write(" DELTA=");
                    uart_write_i64(g_ctl.probe_delta_counts);
                    field_text("MODE", control_mode_name(g_ctl.commanded_mode));
                    uart_write("\r\n");
                }
            }
        } else if ((uint32_t)(now - g_ctl.state_since_ms) >= START_DIRECTION_PHASE_TIMEOUT_MS) {
            report_settle_timeout("POST-PROBE", f);
            calibration_failed(JC_CAL_POST_SETTLE, "");
        }
        break;

    case STARTUP_RUN:
    case STARTUP_FAULT:
    default:
        break;
    }
}

static void service_control(uint32_t now)
{
    motor_feedback_t *f = &g_feedback;
    (void)motor_control_get_feedback(f);

    if (f->adc_self_test != g_ctl.last_adc_self_test) {
        g_ctl.last_adc_self_test = f->adc_self_test;
        uart_write(f->adc_self_test == MOTOR_ADC_SELF_TEST_ZERO ? "EVT ADC VREF STABLE; ZERO CAL\r\n" :
                   f->adc_self_test == MOTOR_ADC_SELF_TEST_PASS ?
                   "EVT ADC SELF TEST PASS; PWM OFF; MOTOR 1..4 REQUIRED\r\n" :
                   "EVT ADC SELF TEST RESTART; PWM OFF\r\n");
    }
    if (f->fault_flags != MOTOR_FAULT_NONE && g_ctl.state != STARTUP_FAULT) {
        g_ctl.state = STARTUP_FAULT;
        g_ctl.start_requested = false;
        motor_control_set_speed_target(0);
        (void)motor_control_set_enable(false);
        uart_write("EVT FAULT LATCHED");
        field_u32("FLT", f->fault_flags);
        uart_write("; PWM OFF; RESET REQUIRED\r\n");
    }
    if (g_ctl.state != STARTUP_FAULT && motor_control_arm_stop_wanted()) {
        stop_motion(now); /* failed calibration: lower the arm with the damping brake */
        uart_write("EVT ARMCAL FAILED; ARM BRAKE\r\n");
    }
    service_startup(f, now);
}

/* --------------------------------------------------------------- main */

int main(void)
{
    cpu_fault_boot();
    if (!system_clock_init()) {
        /* TIM1 is still unconfigured, so the gate driver inputs stay idle. */
        for (;;) { __WFI(); }
    }
    uart_init();
    rs485_init();
    motor_control_init(); /* PWM outputs configured but main output disabled */
    if (cpu_fault_pending()) { motor_control_latch_fault(MOTOR_FAULT_CPU); }
    systick_init();
    independent_watchdog_init();
    can_initialize(JOINT_CAN_NODE_ID, g_milliseconds);

    g_ctl = (controller_t){
        .state = STARTUP_WAIT_READY,
        .state_since_ms = g_milliseconds,
        .commanded_mode = MOTOR_MODE_SPEED_CLOSED_LOOP,
        .last_adc_self_test = MOTOR_ADC_SELF_TEST_WAIT_VREF,
    };
    uart_write("EVT BOOT FOC JOINT");
    field_u32("FWVER", FIRMWARE_VERSION);
    uart_write(" PWM OFF; MOTOR 1..4 REQUIRED\r\n");
    if (cpu_fault_valid()) { print_cpu_fault(); }

    uint32_t last_control_ms = g_milliseconds;
    for (;;) {
        motor_control_service();
        uint32_t now = g_milliseconds;
        independent_watchdog_service();
        can_service(now);
        /* NMT / fault resets wait until the arm brake has lowered the arm. */
        if ((g_can_fault_reset || g_can_node_reset) && !motor_control_arm_braking()) { can_reset_mcu(); }
        rs485_service(now);

        /* One command slot per source per pass: no link can starve another,
         * and STOP from any link is handled within one loop iteration. */
        for (unsigned source = 0U; source < SOURCE_COUNT; ++source) {
            finish_transport_replies();
            joint_command_t command;
            if (fetch_command((command_source_t)source, &command)) {
                handle_command((command_source_t)source, &command, now);
            }
        }
        finish_transport_replies();

        if (now != last_control_ms) {
            last_control_ms = now;
            service_control(now);
        }
    }
}

/* Linked with -nostartfiles (no crt0/crti, no C++ constructors): the
 * startup code still calls __libc_init_array, whose _init hook is empty. */
void _init(void);
void _init(void)
{
}

/* ------------------------------------------------------- interrupts */

void SysTick_Handler(void)
{
    ++g_milliseconds;
    motor_control_1ms_irq();
}

void USART1_IRQHandler(void)
{
    uint32_t status = USART1->ISR;
    if ((status & USART_ISR_RXNE_RXFNE) != 0U) {
        uint8_t byte = (uint8_t)USART1->RDR;
        uint16_t head = g_uart_rx_head;
        uint16_t next = (uint16_t)((head + 1U) & DEBUG_UART_RX_BUFFER_MASK);
        if (next == g_uart_rx_tail) {
            ++g_uart_rx_overflow;
        } else {
            g_uart_rx_buffer[head] = byte;
            __DMB();
            g_uart_rx_head = next;
        }
    }
    if ((status & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) != 0U) {
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        ++g_uart_rx_errors;
    }
    if (((USART1->CR1 & USART_CR1_TXEIE_TXFNFIE) != 0U) &&
        ((USART1->ISR & USART_ISR_TXE_TXFNF) != 0U)) {
        uint16_t tail = g_uart_tx_tail;
        if (tail == g_uart_tx_head) {
            USART1->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
        } else {
            USART1->TDR = g_uart_tx_buffer[tail];
            g_uart_tx_tail = (uint16_t)((tail + 1U) & DEBUG_UART_TX_BUFFER_MASK);
        }
    }
}

void USART2_IRQHandler(void)
{
    uint32_t status = USART2->ISR;
    /* RX/TX bytes move by DMA even while a motor IRQ owns the CPU. */
    if (status & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
        ++g_rs485_errors;
        g_rs485_rx_error = true;
    }
    if ((USART2->CR1 & USART_CR1_TCIE) && (USART2->ISR & USART_ISR_TC)) {
        if (DMA1_Channel4->CNDTR == 0) {
            rs485_release_tx();
        } else {
            USART2->ICR = USART_ICR_TCCF;
        }
    }
}
