#pragma once
#include <stdint.h>

/* AVATAR 0x6081 / 0x60FF speed-register range, not a motor rating. */
#define MOTOR_CANOPEN_MAX_RPM 3000

/* Internal outcome: exact ACK fault recovered, fresh correlated readback
 * differs from requested value. Not a generic SDO failure or permission
 * to replay. Only the isolated lifecycle FSM may requalify the state. */
#define MOTOR_INIT_WRITE_REQUALIFY "INIT_WRITE_REQUALIFY"

/* AVATAR entry qualification. All values are raw register values, except NMT
 * and the count of explicit disable downloads. No motion authorization. */
typedef struct {
    uint32_t node, nmt, mode, cw, sw, pwm, alarm, sync;
    uint32_t cache, velocity_target, position, velocity, current;
    uint32_t producer, consumer, current_limit, voltage;
    uint32_t profile_velocity, profile_acceleration, disable_writes;
} MotorInitReport;

/* Common temporary operating configuration, independent of mode. */
typedef struct {
    uint32_t producer, consumer_timeout, current_limit, profile_velocity, profile_acceleration;
    /* Explicit operator attestation after independent pending-demand qualification. */
    uint32_t pending_clearance_confirmed;
    /* Explicit nameplate supply selection, 0 = legacy 36 V. */
    uint32_t nominal_voltage;
    /* Optional volatile controller configuration; zero preserves gains. */
    uint32_t configure_gains, velocity_kp, velocity_ti_ms, position_kp;
} MotorInitSettings;

/* All operations use the same single-owner correlated SDO transport. */
typedef struct {
    void *context;
    const char *(*read)(void *, uint16_t, uint8_t, uint8_t, uint32_t *);
    const char *(*disable)(void *);
    const char *(*configure)(void *, uint16_t, uint8_t, uint8_t, uint32_t);
    const char *(*preoperational)(void *);
    const char *(*restore_heartbeat)(void *);
    const char *(*pause)(void *);
    uint8_t (*nmt)(void *);
} MotorInitIo;

const char *motor_initialization_run(const MotorInitIo *io, uint8_t expected,
                                     const MotorInitSettings *settings,
                                     MotorInitReport *result);

/* The caller must authorize the isolated disable. This step applies only
 * the cold-entry part of initialization and never normalizes or enables. */
const char *motor_initialization_guarded_disable(const MotorInitIo *io, uint8_t expected,
                                                 MotorInitReport *observed);
