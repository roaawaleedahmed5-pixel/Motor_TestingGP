#pragma once
#include <stdint.h>
#include <stdbool.h>

#define MOTION_CYCLE_US 2000U
/* Existing Mode 7 regression timing and feedback envelope, shared by
 * the single-axis and group executors. */
#define MOTION_SYNC_SLOT_US 1400
#define MOTION_RELEASE_LATE_US 250
#define MOTION_SYNC_LATE_US 100
#define MOTION_TRAVEL_COUNTS 24576
#define MOTION_TRACKING_COUNTS 2048
#define MOTION_HOLD_COUNTS 32
#define MOTION_HOLD_FINAL_CYCLES 100
#define MOTION_MAX_RAW_VELOCITY 600
typedef struct {
    uint32_t amplitude, leg_ms, hold_ms, rounds;
} MotionProfile;

/* Fixed Studio regression profile; no host configuration. */
extern const MotionProfile MOTION_REGRESSION_MODE7;

bool motion_profile_valid(const MotionProfile *p);
uint32_t motion_profile_block_cycles(const MotionProfile *p);
uint32_t motion_profile_total_cycles(const MotionProfile *p);
int32_t motion_profile_offset(const MotionProfile *p, uint32_t cycle);

/* Configurable group out-and-back trajectory; does not change regression. */
#define MOTION_GROUP_MIN_DURATION_MS 4000U
#define MOTION_GROUP_FAST_PERIOD_MS 2U
#define MOTION_GROUP_SLOW_PERIOD_MS 4U
/* Group terminal tolerance only; does not alter live tracking or arming. */
#define MOTION_GROUP_SETTLE_POSITION_COUNTS 128U
#define MOTION_GROUP_SETTLE_TIMEOUT_MS 3000U
bool motion_group_timing_valid(uint32_t duration_ms, uint32_t hold_ms, uint32_t period_ms);
uint32_t motion_group_sync_slot_us(uint32_t period_ms);
bool motion_group_duration_valid(uint32_t duration_ms, uint32_t hold_ms);
uint32_t motion_group_fraction(uint32_t duration_ms, uint32_t hold_ms, uint32_t cycle, uint32_t period_ms);
int32_t motion_group_offset(int32_t amplitude, uint32_t fraction);
/* Existing regression travel reserve, expanded with selected excursion. */
int64_t motion_group_travel_limit(int32_t offset);
