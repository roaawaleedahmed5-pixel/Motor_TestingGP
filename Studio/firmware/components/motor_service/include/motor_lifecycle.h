#pragma once
#include "motor_initialization.h"
#include <stdbool.h>

typedef enum { ENTRY_BLOCKED, ENTRY_DISABLED, ENTRY_COLD, ENTRY_WATCHDOG } MotorEntry;

bool motor_lifecycle_idle_velocity(uint32_t velocity);
/* AVATAR 6041h bit 10 reports target attainment, not drive enable state.
 * Use only for lifecycle state comparisons, not target attainment tests. */
bool motor_lifecycle_status_matches(uint32_t sw,uint32_t expected);
bool motor_lifecycle_disabled_status(uint32_t sw);
const char *motor_lifecycle_snapshot(const MotorInitIo *, MotorInitReport *);
const char *motor_lifecycle_entry_reason(const MotorInitReport *,uint8_t,bool);
MotorEntry motor_lifecycle_classify(const MotorInitReport *, uint8_t expected, bool pending_clearance_confirmed);
/* Common detailed reason for an entry that cannot proceed to Initialize. */
const char *motor_lifecycle_initialization_reason(const MotorInitReport *,uint8_t,bool);
bool motor_lifecycle_same_motion_state(const MotorInitReport *, const MotorInitReport *);
bool motor_lifecycle_unchanged(const MotorInitReport *, const MotorInitReport *);

/* Three fresh, stable observations must match exactly one approved state.
 * The caller supplies the already-qualified before/after configuration;
 * no pending-demand clearance, state transition or write is inferred. */
const char *motor_lifecycle_requalify_write(const MotorInitIo *,uint8_t,bool,
    const MotorInitReport *,MotorEntry,const MotorInitReport *,MotorEntry,bool *);

/* Terminal watchdog disable only. No heartbeat, target, SYNC, NMT or
 * configuration writes. Independent physical torque isolation is required. */
bool motor_lifecycle_fault_disable_eligible(const MotorInitReport *, uint8_t);
const char *motor_lifecycle_fault_disable(const MotorInitIo *, uint8_t, MotorInitReport *);

/* Disabled-state recovery. Neither heartbeat nor sync-off proves internal
 * target-buffer clearance. The caller must supply independent qualification. */
const char *motor_lifecycle_restore_watchdog(const MotorInitIo *, uint8_t,
    const MotorInitReport *, MotorInitReport *, bool);
const char *motor_lifecycle_normalize_sync(const MotorInitIo *, uint8_t,
    MotorInitReport *, MotorInitReport *, bool);

/* Rest check after a verified disable at the normal end of a Mode 7 run.
 * With torque removed the joint relaxes briefly: bench runs showed up to 32
 * raw (3.2 rpm) about 13 ms after the verified disable, gone by about 70 ms,
 * with less than 20 counts of movement. That relaxation is tolerated only
 * inside a short window and below a fixed speed. Normal settling uses the
 * common +/-3 rpm tolerance and consecutive samples. The
 * caller still checks position, statusword and current on every sample. */
#define MOTOR_REST_RELAX_US 150000LL
#define MOTOR_REST_RELAX_VELOCITY 50
#define MOTOR_REST_SAMPLES 7U
typedef struct { unsigned good; } MotorRestWindow;
typedef enum { REST_WAIT, REST_PASS, REST_MOVING } MotorRest;

/* Shared initialization/settling tolerance. Callers independently verify
 * position, drive state and other invariants on every sample. */
#define MOTOR_PREP_SETTLE_VELOCITY 30U /* 0x606C units: 0.1 rpm */
#define MOTOR_PREP_SETTLE_SAMPLES 10U
#define MOTOR_PREP_IDLE_SAMPLES 3U
bool motor_lifecycle_prepare_velocity(uint32_t velocity);
MotorRest motor_lifecycle_prepare_rest(unsigned *idle_samples, uint32_t velocity);
MotorRest motor_lifecycle_post_disable_rest(MotorRestWindow *window, uint32_t velocity,
                                            int64_t since_disable_us);

/* Only an explicitly enumerated local deadline failure can take the clean
 * quiescence path. Transport/protocol faults and uncertain PDOs stay locked. */
bool motor_lifecycle_clean_timing_fault(const char *reason, uint8_t mode,
    bool clean_route, bool pending, uint32_t cycles, uint32_t rpdo, uint32_t sync);
