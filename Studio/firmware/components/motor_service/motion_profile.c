#include "motion_profile.h"
#include <stddef.h>

const MotionProfile MOTION_REGRESSION_MODE7 = {
    .amplitude=16384, .leg_ms=2000, .hold_ms=500, .rounds=1
};

/* Candidate envelope derived from the existing DMODE7 trajectory:
 * never increase excursion or shorten legs/holds relative to that profile. */
bool motion_profile_valid(const MotionProfile *p)
{
    return p && p->amplitude >= 1 && p->amplitude <= 16384 &&
        p->leg_ms >= 2000 && p->leg_ms <= 4000 && !(p->leg_ms % 2) &&
        p->hold_ms >= 500 && p->hold_ms <= 1000 && !(p->hold_ms % 2) &&
        p->rounds >= 1 && p->rounds <= 3;
}
uint32_t motion_profile_block_cycles(const MotionProfile *p)
{
    return 4 * (p->leg_ms / 2) + 2 * (p->hold_ms / 2);
}
uint32_t motion_profile_total_cycles(const MotionProfile *p)
{
    return p->rounds * motion_profile_block_cycles(p);
}
int32_t motion_profile_offset(const MotionProfile *p, uint32_t cycle)
{
    if (!motion_profile_valid(p)) return 0;
    uint32_t n = p->leg_ms / 2, h = p->hold_ms / 2;
    uint32_t k = cycle % motion_profile_block_cycles(p);
    if (k < h || k >= h + 4*n) return 0;
    uint32_t q=k-h, leg=q/n, x=q%n;
    int64_t N=n, X=x;
    int32_t step=(int32_t)((int64_t)p->amplitude*X*X*(3*N-2*X)/(N*N*N));
    int32_t a=(int32_t)p->amplitude;
    return leg==0?step:leg==1?a-step:leg==2?-step:-a+step;
}

/* Q30 smoothstep: compute once per cycle for every selected axis. The
 * intermediate products fit uint64 even for long durations/large offsets. */
#define GROUP_ONE (UINT32_C(1)<<30)
bool motion_group_duration_valid(uint32_t duration_ms, uint32_t hold_ms)
{
    return duration_ms>=MOTION_GROUP_MIN_DURATION_MS && !(duration_ms%4) &&
        !(hold_ms%2) && hold_ms<=UINT32_MAX/2 &&
        duration_ms<=UINT32_MAX-2*hold_ms;
}

bool motion_group_timing_valid(uint32_t duration_ms,uint32_t hold_ms,uint32_t period_ms)
{
    return (period_ms==MOTION_GROUP_FAST_PERIOD_MS || period_ms==MOTION_GROUP_SLOW_PERIOD_MS) &&
        motion_group_duration_valid(duration_ms,hold_ms) &&
        !(duration_ms%(2*period_ms)) && !(hold_ms%period_ms);
}

uint32_t motion_group_sync_slot_us(uint32_t period_ms)
{
    /* Keep the original 600 us between SYNC and the next release. */
    return period_ms*1000U-(MOTION_CYCLE_US-MOTION_SYNC_SLOT_US);
}

uint32_t motion_group_fraction(uint32_t duration_ms,uint32_t hold_ms,uint32_t cycle,uint32_t period_ms)
{
    if(!motion_group_timing_valid(duration_ms,hold_ms,period_ms)) return 0;
    uint32_t leg=duration_ms/(2*period_ms),hold=hold_ms/period_ms;
    if(cycle<hold || cycle>=hold+2*leg) return 0;
    uint32_t x=cycle-hold;
    if(x>leg) x=2*leg-x;
    uint64_t u=(uint64_t)x*GROUP_ONE/leg;
    uint64_t u2=(u*u)>>30;
    return (uint32_t)((u2*(3ULL*GROUP_ONE-2*u))>>30);
}

int32_t motion_group_offset(int32_t amplitude,uint32_t fraction)
{
    int64_t value=(int64_t)amplitude*fraction;
    return (int32_t)(value/(int64_t)GROUP_ONE);
}

int64_t motion_group_travel_limit(int32_t offset)
{
    int64_t magnitude=offset<0?-(int64_t)offset:offset;
    int64_t limit=magnitude+MOTION_TRAVEL_COUNTS-MOTION_REGRESSION_MODE7.amplitude;
    return limit>MOTION_TRAVEL_COUNTS?limit:MOTION_TRAVEL_COUNTS;
}
