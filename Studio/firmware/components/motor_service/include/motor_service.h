#pragma once
#include <stdint.h>
#include "can_backend.h"
#include "motor_initialization.h"
#include "motor_settling.h"
#include "motion_profile.h"

/* Cached transport observations only; no extra CAN/interrupt activity. */
typedef struct {
    uint32_t tx_attempts, tx_ok, rx_frames, ack, bit1, bit0, stuff, form, crc;
    uint32_t sts, err, rx_queued, rx_high_water, last_rx_id;
    int64_t last_rx_us;
    int64_t rx_poll_max_gap_us;
    bool fault, rx_overrun;
} MotorCanEvidence;

/* Single-owner diagnostic platform. CAN operations must be bounded,
 * health must report actual transport faults, time is monotonic in us,
 * and wait() must permit time and receive processing to advance. */
typedef struct {
    CanBackend can;
    /* Begin a read-only detection epoch; NULL on qualified transport. */
    const char *(*prepare_detection)(void);
    bool (*transport_clean)(void);
    void (*report_transport)(void);
    void (*capture_can_evidence)(MotorCanEvidence *);
    const char *(*recover_transport)(void);
    int64_t (*now_us)(void);
    void (*wait)(void);
    bool (*wait_until)(int64_t);
    CanBackendResult (*send_deadline)(const CanFrame *, int64_t, int64_t *);
    CanBackendResult (*receive_timed)(CanFrame *, int64_t *);
    const char *(*recover_isolated_sdo)(const CanFrame *);
    bool (*motion_transport_qualified)(void);
    const char *(*recover_idle_heartbeat)(void);
    void (*trace_reset)(void);
    void (*trace_freeze)(void);
    void (*trace_report)(void);
    /* Inspect queued heartbeat evidence without consuming frames. */
    bool (*queued_heartbeat)(uint8_t node, uint8_t nmt,
                             int64_t *timestamp_us);
} MotorServicePlatform;

typedef struct {
    uint8_t node, nmt, mode, save_flag, phase;
    uint16_t configured_node, controlword, statusword;
} MotorDetection;

/* Copies dependencies once; no reinitialization or lock reset. */
bool motor_service_init(const MotorServicePlatform *dependencies);
void motor_service_idle(void);
/* Report backend state; recovery is explicit and does not clear SDO locks. */
void motor_service_report_transport(void);
const char *motor_service_recover_transport(void);
/* Explicit terminal-only watchdog disable; no restart authorization. */
const char *motor_service_fault_disable(uint8_t expected, MotorInitReport *result);
// Returns NULL on success, otherwise an error token. Never writes motor state.
const char *motor_service_detect(MotorDetection *result);

/* Several motors on one bus, one tested at a time. The scan only listens.
 * Selecting a scanned node makes every later operation address that node while
 * the others are supervised: an idle motor that disappears, restarts, reports
 * an emergency, or reports itself enabled stops and disables the tested one.
 * With one motor on the bus nothing changes. */
#define MOTOR_BUS_MAX_NODES 6U
typedef struct { uint8_t node, nmt; } MotorBusNode;
const char *motor_service_bus_scan(MotorBusNode *nodes, unsigned *count);
const char *motor_service_select_node(uint8_t node);

/* Single isolated actuator; no drive-control or reset commands. */
const char *motor_service_apply_node(uint8_t expected, uint8_t target, MotorDetection *result);
const char *motor_service_save_node(uint8_t expected, MotorDetection *result);

/* Isolated initialization and temporary common parameter configuration. */
const char *motor_service_initialize(uint8_t expected, const MotorInitSettings *settings,
                                     MotorInitReport *result);

/* Live initialized session; single CAN owner. */
typedef struct {
    uint8_t state, mode;
    unsigned step, total;
    uint32_t position, velocity, statusword;
    const char *reason;
} MotorModeStatus;
const char *motor_service_mode_prepare(uint8_t mode, const MotorSettling *settling);
/* Operator-defined Mode 3 velocity table. Steps are staged one by one and
 * copied at Prepare. Each step holds one speed for a fixed time and the last
 * step must be 0 rpm. Travel is not limited; speed and total time are. */
#define MOTOR_PROFILE_MAX_STEPS 32U
/* 166 rpm is the rated speed (Nn) on the M6030G9B nameplate: joints J4, J5 and
 * J6, nodes 4 to 6. The other joints are different models and stay at 50 rpm.
 * Bench evidence so far ends at 51 rpm; see research.md, "Speed limit 166 rpm",
 * for the steps that must pass before 166 rpm counts as verified. */
#define MOTOR_PROFILE_COMMON_RPM 50
#define MOTOR_PROFILE_MIN_HOLD_MS 200U
#define MOTOR_PROFILE_MAX_TOTAL_MS 60000U
const char *motor_service_profile_clear(void);
const char *motor_service_profile_configure(uint8_t node, uint32_t max_rpm);
const char *motor_service_profile_step(unsigned index, int32_t rpm, uint32_t hold_ms);
void motor_service_profile_status(unsigned *count, uint32_t *total_ms);
const char *motor_service_mode_prepare_profile(const MotorSettling *settling, unsigned count);
const char *motor_service_mode_start(void);
const char *motor_service_mode_stop(void);
const char *motor_service_mode_end(void);
void motor_service_mode_status(MotorModeStatus *result);
/* Optional read-only copy of observations already acquired by the executor.
 * Times are monotonic. A zero acquisition time means unavailable. */
typedef struct {
    uint8_t node, mode, state;
    unsigned step;
    int32_t position, velocity, reference;
    uint16_t statusword, voltage;
    int64_t now_us, position_us, velocity_us, status_us, voltage_us, reference_us;
    /* Optional Mode 1/3 current (0x6078) and PWM (0x2613); zero time = not read. */
    int16_t current, pwm;
    int64_t current_us, pwm_us;
} MotorObservation;
/* Host opt-in: also read current and PWM in each running Mode 1/3 sample. */
void motor_service_dynamic_auxiliary(bool enabled);
bool motor_service_observation(MotorObservation *out);
/* Latest complete Mode 1/3 sample, with a per-run acquisition count.
 * Does not read CAN, advance the executor, or renew its lease. */
bool motor_service_dynamic_observation(MotorObservation *out, uint32_t *count);
bool motor_service_observation_slot(void);
/* Thread-safe notification only: UART ingress never touches CAN. */
void motor_service_signal_stop(void);
/* True only between live 2 ms interpolation cycles; single CAN owner. */
bool motor_service_realtime(void);
bool motor_service_sync_finalizing(void);
/* Single-owner diagnostic; called after dispatch, never from UART tasks. */
void motor_service_note_dispatch(int64_t elapsed_us);


/* Qualification is read-only, isolated from initialized motion sessions.
 * Buffer frames at CAN receipt and retrieve them only after capture ends. */
#define MOTOR_AQ_CAPACITY 256U
typedef struct {
    int64_t request_us, timestamp_us, late_response_us;
    CanFrame frame;
    uint32_t client_abort_code;
    uint8_t size;
    bool aborted, size_known, segmented, timed_out, retired;
} MotorAqRead;

typedef enum {
    AQ_CHECK_EQUAL, AQ_CHECK_DISABLED_STATUS, AQ_CHECK_IDLE_VELOCITY,
    AQ_CHECK_MAXIMUM, AQ_CHECK_READ, AQ_CHECK_WRITE
} MotorAqRule;

typedef struct {
    MotorAqRead response;
    const char *check, *error;
    uint32_t mask, expected, alternate, actual;
    uint16_t index;
    uint8_t sub, width;
    MotorAqRule rule;
    bool actual_valid;
} MotorAqPreparation;

/* Observers must only snapshot data on the CAN owner. No UART I/O here. */
void motor_service_aq_set_preparation_observer(void (*observe)(const MotorAqPreparation *, bool after));

typedef struct {
    int64_t started_us, ended_us;
    unsigned count, dropped;
    const char *reason;
    uint16_t timer_index, timer_before, timer_requested, timer_readback;
    const char *timer_restore;
} MotorAqStatus;

typedef struct {
    int64_t timestamp_us;
    CanFrame frame;
} MotorAqFrame;

/* Compact internal storage; public timestamps remain absolute int64_t. */
typedef struct {
    uint32_t relative_us;
    CanFrame frame;
} MotorAqStoredFrame;

/* Installed once by a target with timestamped CAN RX and dedicated storage. */
bool motor_service_aq_enable(MotorAqStoredFrame *frames, unsigned capacity);
const char *motor_service_aq_open(uint8_t node);
void motor_service_aq_close(void);
const char *motor_service_aq_read(uint16_t index, uint8_t sub, MotorAqRead *result);
/* Separate one-shot authorization. Ordinary AQ_START never disables a drive. */
const char *motor_service_aq_guarded_disable(bool torque_inhibited, bool disable_authorized);
const char *motor_service_aq_start(unsigned rate, unsigned duration_ms, unsigned planned_fps, unsigned timer_slot,
                                   unsigned timer_ms);
/* Optional bounded stationary capture of current, voltage and PWM SDOs.
 * Uses the existing RX buffer, guards and deadline-confirmed CAN owner. */
const char *motor_service_aq_start_hybrid(unsigned rate, unsigned duration_ms, unsigned planned_fps,
                                         unsigned timer_slot, unsigned timer_ms);
/* Finite stationary streaming, same CAN owner and storage. Count is total
 * captured; read cursor advances only after a complete UART enqueue. */
#define MOTOR_AQ_STREAM_MAX_MS 60000U
#define MOTOR_AQ_STREAM_MAX_FPS 440U
#define MOTOR_AQ_STREAM_MAX_FRAMES 60000U
#define MOTOR_AQ_STREAM_BATCH 7U
const char *motor_service_aq_start_stream(unsigned rate, unsigned duration_ms, unsigned planned_fps,
                                         unsigned timer_slot, unsigned timer_ms);
/* Opt-in PDO-anchored stationary stream; same safety guards and wire format. */
const char *motor_service_aq_start_aligned(unsigned rate, unsigned duration_ms, unsigned planned_fps,
                                          unsigned timer_slot, unsigned timer_ms);
bool motor_service_aq_stream_keepalive(void);
unsigned motor_service_aq_stream_cursor(void);
unsigned motor_service_aq_stream_peak(void);
unsigned motor_service_aq_stream_peek(MotorAqFrame *out, unsigned limit);
bool motor_service_aq_stream_consume(unsigned count);
bool motor_service_aq_active(void);
MotorAqStatus motor_service_aq_status(void);
bool motor_service_aq_frame(unsigned seq, int64_t *timestamp_us, CanFrame *frame);


/* Group execution; same CAN owner and Mode 7 axis lifecycle. */
typedef struct {
    uint8_t state, node;
    unsigned count, prepared;
    uint32_t cycles, total;
    int32_t target, actual, reference;
    uint16_t statusword;
    bool feedback_valid, disable_verified;
    const char *reason;
} MotorSyncStatus;
bool motor_service_sync_active(void);

typedef struct {
    uint8_t node;
    uint64_t timestamp_us;
    int32_t target;
    int32_t actual;
} MotorSyncTrace;

bool motor_service_sync_trace(unsigned index, MotorSyncTrace *out);

const char *motor_service_sync_clear(uint32_t duration_ms,uint32_t period_ms);
const char *motor_service_sync_axis(uint8_t node, int32_t offset, const MotorInitSettings *settings, uint32_t max_rpm, uint32_t tracking_limit);
const char *motor_service_sync_prepare(void);
const char *motor_service_sync_start(void);
const char *motor_service_sync_stop(void);
void motor_service_sync_status(unsigned axis, MotorSyncStatus *out);
