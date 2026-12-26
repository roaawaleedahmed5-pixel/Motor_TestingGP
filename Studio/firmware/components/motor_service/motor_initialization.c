/* Shared initialization policy derived from DMODESW and drive_init.
 * No regression application code, ESP-IDF calls, mode change, heartbeat
 * automatic restart, parameter save, target download or enable.
 * Explicit Initialize may restore the controller heartbeat for a qualified
 * disabled watchdog stop; it never proves retained demand clearance.
 * Common parameters are temporary and never selected by a test mode. */
#include "motor_initialization.h"
#include "motor_lifecycle.h"
#include "motor_supply_profile.h"
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>

#define INIT_WRITE_ATTEMPTS 3U

static bool requalification_required(const char *e)
{
    return e && !strcmp(e,MOTOR_INIT_WRITE_REQUALIFY);
}


static bool gains_valid(const MotorInitSettings *s)
{
    return s->configure_gains == 0 || s->configure_gains == 2 || (s->configure_gains == 1 &&
        s->velocity_kp <= 10000 && s->velocity_ti_ms >= 2 &&
        s->velocity_ti_ms <= 2000 && s->position_kp >= 60 &&
        s->position_kp <= 30000);
}

static bool settings_valid(const MotorInitSettings *s)
{
    return s && gains_valid(s) && (s->producer == 100 || s->producer == 1000) &&
        (s->consumer_timeout == 1000 || s->consumer_timeout == 2000) &&
        (s->current_limit == 3503 || s->current_limit == 7003) &&
        (s->profile_velocity <= MOTOR_CANOPEN_MAX_RPM) &&
        (s->profile_acceleration == 100 || s->profile_acceleration == 1000) &&
        s->pending_clearance_confirmed <= 1 &&
        motor_supply_profile(s->nominal_voltage).nominal != 0;
}

/* Reissue only an explicit initialization command after proving the same
 * isolated state still exists. No retries on unclassified errors. */
static const char *cold_disable(const MotorInitIo *io,uint8_t expected,bool confirmed,
    const MotorInitReport *anchor,unsigned *writes)
{
    MotorInitReport after=*anchor;
    after.cw=0;after.pwm=0;after.sw=0x0434;
    for(unsigned attempt=1;attempt<=INIT_WRITE_ATTEMPTS;++attempt) {
        *writes=attempt;
        const char *e=io->disable(io->context);
        if(!requalification_required(e)) return e;
        bool applied=false;
        e=motor_lifecycle_requalify_write(io,expected,confirmed,anchor,ENTRY_COLD,
                                        &after,ENTRY_DISABLED,&applied);
        if(e) {
            printf("INIT_ACK_RECOVERY,WRITE_BLOCKED,index=6040,reason=%s,attempt=%u\n",e,attempt);
            return e;
        }
        printf("INIT_ACK_RECOVERY,WRITE_REQUALIFIED,index=6040,attempt=%u,state=%s\n",
               attempt,applied?"DISABLED":"UNCHANGED_COLD");
        if(applied) return NULL;
        if(attempt==INIT_WRITE_ATTEMPTS) break;
        printf("INIT_ACK_RECOVERY,WRITE_REISSUE,index=6040,attempt=%u,enable=0\n",attempt+1U);
    }
    return "INIT_DISABLE_RETRY_EXHAUSTED";
}

static const char *stable_entry(const MotorInitIo *io, uint8_t expected, bool confirmed,
                                const MotorInitReport *anchor, MotorEntry entry, MotorInitReport *sample)
{
    *sample = *anchor;
    /* The anchor and two more in-tolerance observations precede any download.
     * Position and retained demand must remain unchanged. */
    unsigned idle=1;
    for (unsigned i=1; i<MOTOR_PREP_SETTLE_SAMPLES; ++i) {
        const char *e=io->pause(io->context);
        if(e || (e=motor_lifecycle_snapshot(io,sample))) return e;
        if(motor_lifecycle_classify(sample,expected,confirmed)!=entry ||
           !motor_lifecycle_unchanged(anchor,sample)) return "INIT_ENTRY_UNSTABLE";
        MotorRest rest=motor_lifecycle_prepare_rest(&idle,sample->velocity);
        if(rest==REST_PASS) return NULL;
        if(rest==REST_MOVING) return "INIT_ENTRY_UNSTABLE";
    }
    return "INIT_ENTRY_UNSTABLE";
}

static const char *disable_and_verify(const MotorInitIo *io, uint8_t expected, bool confirmed,
                                      const MotorInitReport *anchor, unsigned *writes, MotorInitReport *sample)
{
    const char *e = cold_disable(io,expected,confirmed,anchor,writes);
    if (e) return e;
    unsigned idle = 0;
    for (unsigned i = 0; i < MOTOR_PREP_SETTLE_SAMPLES; ++i) {
        if ((i && (e = io->pause(io->context))) || (e = motor_lifecycle_snapshot(io,sample))) return e;
        /* Apply the shared velocity tolerance to the real sample, while
         * independently verifying disable and unchanged position/demand. */
        if (motor_lifecycle_classify(sample, expected, confirmed) != ENTRY_DISABLED ||
            !motor_lifecycle_unchanged(anchor, sample)) {

            printf("INIT_DISABLE_DIAG,"
                "sample=%u,node=%u,nmt=%u,mode=%u,"
                "cw=%04X,sw=%04X,pwm=%04X,alarm=%04X,"
                "velocity=%04X,current=%u,voltage=%u,"
                "position=%u,anchor_position=%u,"
                "sync=%u,cache=%08X,velocity_target=%08X,"
                "entry=%u,disabled=%u,unchanged=%u\n",
                i + 1U,
                (unsigned)sample->node,
                (unsigned)sample->nmt,
                (unsigned)sample->mode,
                (unsigned)sample->cw,
                (unsigned)sample->sw,
                (unsigned)sample->pwm,
                (unsigned)sample->alarm,
                (unsigned)sample->velocity,
                (unsigned)sample->current,
                (unsigned)sample->voltage,
                (unsigned)sample->position,
                (unsigned)anchor->position,
                (unsigned)sample->sync,
                (unsigned)sample->cache,
                (unsigned)sample->velocity_target,
                (unsigned)motor_lifecycle_classify(sample, expected, confirmed),
                (unsigned)(motor_lifecycle_classify(sample, expected, confirmed)
                            == ENTRY_DISABLED),
                (unsigned)motor_lifecycle_unchanged(anchor, sample));

            return "INIT_DISABLE_READBACK";
        }
        if (motor_lifecycle_prepare_rest(&idle,sample->velocity)==REST_PASS) return NULL;
    }
    return "INIT_DISABLE_SETTLING_TIMEOUT";
}

const char *motor_initialization_guarded_disable(const MotorInitIo *io, uint8_t expected,
                                                 MotorInitReport *observed)
{
    if (!io || !io->read || !io->disable || !io->pause || !io->nmt || !observed)
        return "INTERNAL";
    MotorInitReport anchor = {0};
    *observed = (MotorInitReport){0};
    const char *e = motor_lifecycle_snapshot(io,&anchor);
    if (e) return e;
    *observed = anchor;
    /* AQ authorization does not attest to clearance of a retained target. */
    e = motor_lifecycle_entry_reason(&anchor,expected,false);
    if (e) return e;
    MotorEntry entry = motor_lifecycle_classify(&anchor,expected,false);
    if (entry == ENTRY_DISABLED) return NULL;
    if (entry != ENTRY_COLD) return "INIT_UNQUALIFIED_ENTRY";
    if ((e = stable_entry(io,expected,false,&anchor,entry,observed))) return e;
    unsigned writes = 0;
    e = disable_and_verify(io,expected,false,&anchor,&writes,observed);
    observed->disable_writes = writes;
    return e;
}

/* Map only the five common volatile initialization fields. No generic
 * writes, save, target, mode, NMT or enable commands. */
static uint32_t *config_field(MotorInitReport *s,uint16_t index,uint8_t sub,uint8_t width)
{
    if(index==0x261d && sub==0 && width==2) return &s->current_limit;
    if(index==0x6081 && sub==0 && width==4) return &s->profile_velocity;
    if(index==0x6083 && sub==0 && width==4) return &s->profile_acceleration;
    if(index==0x1016 && sub==1 && width==4) return &s->consumer;
    if(index==0x1017 && sub==0 && width==2) return &s->producer;
    return NULL;
}

static const char *write_verify(const MotorInitIo *io,uint8_t expected,bool confirmed,
    MotorInitReport *state,uint16_t index,uint8_t sub,uint8_t width,uint32_t requested)
{
    uint32_t *old=config_field(state,index,sub,width);
    if(!old) return "INIT_CONFIG_FIELD";
    if(*old==requested) return NULL;
    MotorInitReport after=*state;
    *config_field(&after,index,sub,width)=requested;
    const char *e;
    for(unsigned attempt=1;attempt<=INIT_WRITE_ATTEMPTS;++attempt) {
        uint32_t cw=0,pwm=0,alarm=0,actual=0;
        if((e=io->read(io->context,0x6040,0,2,&cw)) ||
           (e=io->read(io->context,0x2613,0,2,&pwm)) ||
           (e=io->read(io->context,0x260e,0,2,&alarm))) return e;
        if(cw || pwm || alarm) return "INIT_CONFIG_NOT_DISABLED";
        e=io->configure(io->context,index,sub,width,requested);
        if(requalification_required(e)) {
            bool applied=false;
            e=motor_lifecycle_requalify_write(io,expected,confirmed,state,ENTRY_DISABLED,
                                            &after,ENTRY_DISABLED,&applied);
            if(e) {
                printf("INIT_ACK_RECOVERY,WRITE_BLOCKED,index=%04X,reason=%s,attempt=%u\n",
                       (unsigned)index,e,attempt);
                return e;
            }
            printf("INIT_ACK_RECOVERY,WRITE_REQUALIFIED,index=%04X,attempt=%u,state=%s\n",
                   (unsigned)index,attempt,applied?"APPLIED":"UNCHANGED_DISABLED");
            if(!applied) {
                if(attempt==INIT_WRITE_ATTEMPTS) return "INIT_CONFIG_RETRY_EXHAUSTED";
                printf("INIT_ACK_RECOVERY,WRITE_REISSUE,index=%04X,attempt=%u,enable=0\n",
                       (unsigned)index,attempt+1U);
                continue;
            }
        } else if(e) return e;
        if((e=io->read(io->context,index,sub,width,&actual)) ||
           (e=io->read(io->context,0x6040,0,2,&cw)) ||
           (e=io->read(io->context,0x2613,0,2,&pwm))) return e;
        if(actual!=requested || cw || pwm) return "INIT_CONFIG_READBACK";
        *old=requested; /* carry verified configuration into next recovery */
        return NULL;
    }
    return "INIT_CONFIG_RETRY_EXHAUSTED";
}

/* Gain updates are isolated from ordinary configuration. An uncertain
 * write never authorizes a replay or a subsequent enable. */
static const char *configure_gains(const MotorInitIo *io, uint8_t expected,
    bool confirmed, const MotorInitReport *anchor, const MotorInitSettings *settings)
{
    const uint16_t index[]={0x60f9,0x60f9,0x60fb};
    const uint8_t sub[]={1,2,1};
    const uint32_t desired[]={settings->velocity_kp,settings->velocity_ti_ms,settings->position_kp};
    uint32_t original[3]={0};
    MotorInitReport state={0};
    const char *e;
    for(unsigned i=0;i<3;++i)
        if((e=io->read(io->context,index[i],sub[i],2,&original[i]))) return e;

    printf("INIT_GAIN_BASELINE,node=%u,kpv=%lu,ti=%lu,kpp=%lu\n",(unsigned)expected,
        (unsigned long)original[0],(unsigned long)original[1],(unsigned long)original[2]);
    if(settings->configure_gains == 2) {
        if((e=motor_lifecycle_snapshot(io,&state))) return e;
        if(motor_lifecycle_classify(&state,expected,confirmed)!=ENTRY_DISABLED ||
           !motor_lifecycle_unchanged(anchor,&state))
            return "INIT_GAIN_STATE";
        return NULL;
    }
    if(((original[0]^desired[0])&1U) ||
       ((original[2]^desired[2])&1U))
        return "INIT_GAIN_PARITY";

    for(unsigned i=0;i<3;++i) {
        if((e=motor_lifecycle_snapshot(io,&state))) goto gain_failed;
        if(motor_lifecycle_classify(&state,expected,confirmed)!=ENTRY_DISABLED ||
           !motor_lifecycle_unchanged(anchor,&state)) {
            e="INIT_GAIN_STATE";
            goto gain_failed;
        }
        if(original[i]!=desired[i]) {
            if((e=io->configure(io->context,index[i],sub[i],2,desired[i])))
                goto gain_failed;
        }
        uint32_t actual=0;
        if((e=io->read(io->context,index[i],sub[i],2,&actual)))
            goto gain_failed;
        if(actual!=desired[i]) {
            e="INIT_GAIN_READBACK";
            goto gain_failed;
        }
    }

    for(unsigned i=0;i<3;++i) {
        uint32_t actual=0;
        if((e=io->read(io->context,index[i],sub[i],2,&actual)))
            goto gain_failed;
        if(actual!=desired[i]) {
            e="INIT_GAIN_FINAL_READBACK";
            goto gain_failed;
        }
    }

    if((e=motor_lifecycle_snapshot(io,&state))) goto gain_failed;
    if(motor_lifecycle_classify(&state,expected,confirmed)!=ENTRY_DISABLED ||
       !motor_lifecycle_unchanged(anchor,&state)) {
        e="INIT_GAIN_STATE";
        goto gain_failed;
    }
    printf("INIT_GAIN_VERIFIED,node=%u,kpv=%lu,ti=%lu,kpp=%lu\n",(unsigned)expected,
        (unsigned long)desired[0],(unsigned long)desired[1],(unsigned long)desired[2]);
    return NULL;

gain_failed:
    for(unsigned i=0;i<3;++i) {
        uint32_t actual=0;

        if(motor_lifecycle_snapshot(io,&state) ||
           motor_lifecycle_classify(&state,expected,confirmed)!=ENTRY_DISABLED ||
           !motor_lifecycle_unchanged(anchor,&state))
            return "INIT_GAIN_ROLLBACK_UNVERIFIED";

        if(io->read(io->context,index[i],sub[i],2,&actual))
            return "INIT_GAIN_ROLLBACK_UNVERIFIED";

        if(actual!=original[i]) {
            if(io->configure(io->context,index[i],sub[i],2,original[i]))
                return "INIT_GAIN_ROLLBACK_UNVERIFIED";
        }

        if(io->read(io->context,index[i],sub[i],2,&actual) ||
           actual!=original[i])
            return "INIT_GAIN_ROLLBACK_UNVERIFIED";
    }

    for(unsigned i=0;i<3;++i) {
        uint32_t actual=0;
        if(io->read(io->context,index[i],sub[i],2,&actual) ||
           actual!=original[i])
            return "INIT_GAIN_ROLLBACK_UNVERIFIED";
    }

    if(motor_lifecycle_snapshot(io,&state) ||
       motor_lifecycle_classify(&state,expected,confirmed)!=ENTRY_DISABLED ||
       !motor_lifecycle_unchanged(anchor,&state))
        return "INIT_GAIN_ROLLBACK_UNVERIFIED";

    printf("INIT_GAIN_ROLLBACK_VERIFIED,node=%u,kpv=%lu,ti=%lu,kpp=%lu\\n",
        (unsigned)expected,
        (unsigned long)original[0],
        (unsigned long)original[1],
        (unsigned long)original[2]);

    return e;
}

const char *motor_initialization_run(const MotorInitIo *io, uint8_t expected,
                                     const MotorInitSettings *settings,
                                     MotorInitReport *result)
{
    if (!io || !result || !io->read || !io->disable || !io->configure ||
        !io->preoperational || !io->restore_heartbeat || !io->pause || !io->nmt)
        return "INTERNAL";
    *result = (MotorInitReport){0};
    if (!settings_valid(settings)) return "INIT_SETTINGS_RANGE";
    MotorInitReport anchor = {0}, sample = {0};
    const char *e = motor_lifecycle_snapshot(io, &anchor);
    if (e) return e;
    *result = anchor; // Retain entry diagnostics on failure.
    MotorSupplyProfile supply=motor_supply_profile(settings->nominal_voltage);
    if(!motor_supply_matches(supply.nominal,anchor.voltage))
        return "INIT_SUPPLY_PROFILE_MISMATCH";
    /* The 24 V family has not yet been model-qualified for protection
     * changes. Preserve its observed protection setting. */
    if(!supply.regression_motion_qualified && settings->current_limit!=anchor.current_limit)
        return "INIT_PROFILE_CURRENT_PRESERVE";
    const bool confirmed=settings->pending_clearance_confirmed==1;
    if((e=motor_lifecycle_initialization_reason(&anchor,expected,confirmed))) return e;
    MotorEntry entry = motor_lifecycle_classify(&anchor, expected, confirmed);
    if(settings->current_limit>anchor.current_limit) return "INIT_CURRENT_INCREASE";
    if(settings->current_limit!=anchor.current_limit) {
        uint32_t old_time=anchor.current_limit%10, new_time=settings->current_limit%10;
        if(old_time && (!new_time || new_time>old_time)) return "INIT_CURRENT_DURATION_INCREASE";
    }
    if ((e = stable_entry(io,expected,confirmed,&anchor,entry,&sample))) return e;
    unsigned writes = 0;
    if (entry == ENTRY_WATCHDOG) {
        if((e=motor_lifecycle_restore_watchdog(io,expected,&anchor,&sample,confirmed))) return e;
    }
    if (entry == ENTRY_COLD) {
        e = disable_and_verify(io,expected,confirmed,&anchor,&writes,&sample);
        result->disable_writes = writes;
        if (e) return e;
    }
    if((e=motor_lifecycle_normalize_sync(io,expected,&anchor,&sample,confirmed))) return e;
    /* Retain the regression PRE-OP constraint for producer changes.
     * Do not issue NMT Start here; that belongs to later mode preparation. */
    if (sample.producer != settings->producer && sample.nmt != 127) {
        if ((e = io->preoperational(io->context))) return e;
        if ((e = motor_lifecycle_snapshot(io, &sample))) return e;
        if (motor_lifecycle_classify(&sample, expected, confirmed) != ENTRY_DISABLED ||
            !motor_lifecycle_same_motion_state(&anchor, &sample) || sample.nmt != 127)
            return "INIT_PREOP_READBACK";
    }
    const uint32_t consumer = 0x007f0000U | settings->consumer_timeout;
    if ((e = write_verify(io,expected,confirmed,&sample,0x261d,0,2,settings->current_limit)) ||
        (e = write_verify(io,expected,confirmed,&sample,0x6081,0,4,settings->profile_velocity)) ||
        (e = write_verify(io,expected,confirmed,&sample,0x6083,0,4,settings->profile_acceleration)) ||
        (e = write_verify(io,expected,confirmed,&sample,0x1016,1,4,consumer)) ||
        (e = write_verify(io,expected,confirmed,&sample,0x1017,0,2,settings->producer))) return e;
    if(settings->configure_gains &&
       (e=configure_gains(io,expected,confirmed,&sample,settings))) return e;
    /* Each changed field was already verified by fresh readback, with CW/PWM
     * rechecked after every write; another full 3x18-SDO snapshot loop adds
     * latency and can false-fail on harmless position vibration. */
    *result = sample;
    result->disable_writes = writes;
    return NULL;
}
