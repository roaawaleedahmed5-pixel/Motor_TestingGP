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
