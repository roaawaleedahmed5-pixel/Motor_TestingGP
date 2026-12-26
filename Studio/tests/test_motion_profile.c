/* Pure trajectory arithmetic; no motor, CAN, or mocked hardware. */
#include "motion_profile.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    MotionProfile p=MOTION_REGRESSION_MODE7;
    assert(motion_profile_valid(&p));
    assert(motion_profile_block_cycles(&p)==4500);
    assert(motion_profile_total_cycles(&p)==4500);
    assert(motion_profile_offset(&p,0)==0);
    assert(motion_profile_offset(&p,249)==0);
    assert(motion_profile_offset(&p,250)==0);
    assert(motion_profile_offset(&p,500)==2560);
    assert(motion_profile_offset(&p,750)==8192);
    assert(motion_profile_offset(&p,1000)==13824);
    assert(motion_profile_offset(&p,1250)==16384);
    assert(motion_profile_offset(&p,2250)==0);
    assert(motion_profile_offset(&p,3250)==-16384);
    assert(motion_profile_offset(&p,4250)==0);
    assert(motion_profile_offset(&p,4499)==0);
    assert(motion_profile_offset(&p,4500)==0);
    for(unsigned k=0;k<4500;k++){
        int32_t x=motion_profile_offset(&p,k);
        assert(x>=-16384 && x<=16384);
    }
    p.rounds=3;
    assert(motion_profile_total_cycles(&p)==13500);
    p.leg_ms=2001;
    assert(!motion_profile_valid(&p));
    p.leg_ms=2000; p.amplitude=16385;
    assert(!motion_profile_valid(&p));
    /* Group range and duration no longer depend on single-axis amplitude. */
    assert(motion_group_duration_valid(303000,800));
    assert(!motion_group_duration_valid(4001,800));
    assert(!motion_group_duration_valid(UINT32_MAX,800));
    assert(motion_group_offset(3309568,motion_group_fraction(303000,800,400,2))==0);
    assert(motion_group_offset(3309568,motion_group_fraction(303000,800,400+75750,2))==3309568);
    assert(motion_group_offset(-3309568,motion_group_fraction(303000,800,400+75750,2))==-3309568);
    assert(motion_group_offset(3309568,motion_group_fraction(303000,800,400+151500,2))==0);
    assert(motion_group_timing_valid(333304,800,4));
    assert(!motion_group_timing_valid(333300,800,4));
    assert(!motion_group_timing_valid(4000,800,3));
    assert(motion_group_sync_slot_us(2)==1400 && motion_group_sync_slot_us(4)==3400);
    assert(motion_group_offset(3309568,motion_group_fraction(333304,800,200+41663,4))==3309568);
    assert(motion_group_fraction(333304,800,200+83326,4)==0);
    assert(motion_group_travel_limit(3309568)>3309568);
    assert(motion_group_travel_limit(-3309568)==motion_group_travel_limit(3309568));
    puts("MOTION_PROFILE PASS");
    return 0;
}
