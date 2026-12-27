/* Private group orchestration, included by motor_service.c to share its
 * existing correlated exchanges, initialization and Mode 7 lifecycle.
 * Never creates another CAN owner or a second SDO response history. */
static int sync_index(uint8_t node)
{
    for(unsigned i=0;i<sync_run.count;++i)
        if(sync_run.axes[i].obs.node==node) return (int)i;
    return -1;
}
static bool sync_selected(uint8_t node)
{
    return sync_run.active && sync_index(node)>=0;
}
static void sync_select(unsigned i)
{
    current_test=&sync_run.axes[i];
    bus.selected=test.obs.node;
}

/* Selected axes have independent heartbeat histories. Unselected nodes
 * remain subject to the original peer supervision. */
static const char *sync_observe_other(const CanFrame *f)
{
    int i=sync_index(f->id & 0x7fU);
    if(i<0) return "SYNC_UNKNOWN_NODE";
    MotorTest *axis=&sync_run.axes[i];
    uint16_t base=f->id & 0x780U;
    if(base==0x580U || base==0x600U) return "SDO_CORRELATION";
    const char *error=NULL;
    if(base==0x700U) {
        error=observe_heartbeat(&axis->obs,f);
    } else if(base==0x080U) error="SYNC_EMERGENCY";
    else if((base==0x180U || base==0x280U || base==0x480U) && f->dlc==6) {
        uint16_t sw=f->data[4]|((uint16_t)f->data[5]<<8);
        /* A stopped watchdog can retain an operation-enabled statusword.
         * During the isolated entry audit only, inspect that documented
         * signature via SDO before classifying it. Once qualified, never
         * ignore an unexpected enabled report. */
        bool watchdog_audit=sync_run.state==MODE_READY && !sync_run.heartbeat &&
            axis->obs.nmt==4 && !sync_run.entry_checked[i];
        if(!axis->armed && (sw&0x3fU)==0x37U && !watchdog_audit)
            error="SYNC_UNEXPECTED_ENABLE";
        if(axis->armed && sw!=0x0037 && sw!=0x0437) error="SYNC_AXIS_STATUS";
    } else if(base!=0x380U || (f->dlc!=6 && f->dlc!=8)) error="SYNC_UNEXPECTED_FRAME";
    /* During terminal cleanup keep routing correlated SDO replies even if a
     * different axis reported a drive fault. No motion is released. */
    if(error && !sync_run.peer_error) sync_run.peer_error=error;
    return NULL;
}

/* Controller heartbeat restoration affects every selected axis.
 * Authorize recovery transitions only for unprepared, unarmed axes.
 * The shared initialization FSM still qualifies each drive. */
static void sync_authorize_heartbeat_recovery(void)
{
    if(sync_run.state!=MODE_READY) return;

    for(unsigned i=0;i<sync_run.count;++i) {
        MotorTest *axis=&sync_run.axes[i];

        if(i>=sync_run.prepared &&
           axis->status.state==MODE_OFF &&
           !axis->armed &&
           axis->obs.heartbeats &&
           axis->obs.nmt==4) {
            axis->obs.recovery_pending=true;
        }
    }
}

static const char *sync_heartbeat(void)
{
    if(test.heartbeat && !sync_run.heartbeat) {
        sync_authorize_heartbeat_recovery();
        sync_run.heartbeat=true;
    }
    if(!sync_run.heartbeat) return NULL;
    if(lock_reason || !platform.transport_clean()) return lock("MODE_TRANSPORT");
    if(now()<sync_run.heartbeat_due) return NULL;
    CanFrame f={0};
    if(!canopen_heartbeat_build(127,CANOPEN_HEARTBEAT_OPERATIONAL,&f) ||
       can_backend_send(&platform.can,&f)!=CAN_BACKEND_OK)
        return lock("CONTROLLER_HEARTBEAT_TX");
    sync_run.heartbeat_due=now()+100000;
    return NULL;
}

bool motor_service_sync_active(void) { return sync_run.active; }

const char *motor_service_sync_clear(uint32_t duration,uint32_t period_ms)
{
    if(sync_run.active || test.heartbeat || test.armed || aq.open || configuration.phase)
        return "MODE_RUNNING";
    if(lock_reason) return locked_response;
    /* Duration is the two movement legs; the existing holds are additional. */
    if(!motion_group_timing_valid(duration,studio_mode7_profile.hold_ms,period_ms))
        return "MOTION_PROFILE_RANGE";
    memset(&sync_run,0,sizeof sync_run);
    sync_run.duration=duration;
    sync_run.period_ms=period_ms;
    sync_run.period_us=period_ms*1000U;
    sync_run.sync_slot_us=motion_group_sync_slot_us(period_ms);
    printf("SYNC_CONFIG,period_ms=%lu,slot_us=%lu,duration_ms=%lu,hold_ms=%lu\n",
        (unsigned long)period_ms,(unsigned long)sync_run.sync_slot_us,(unsigned long)duration,
        (unsigned long)studio_mode7_profile.hold_ms);
    fflush(stdout);
    return NULL;
}
const char *motor_service_sync_axis(uint8_t node,int32_t offset,const MotorInitSettings *settings,uint32_t max_rpm,uint32_t tracking_limit)
{
    if(sync_run.active) return "MODE_RUNNING";
    (void)tracking_limit; /* Reserved legacy protocol field. */
    if(!sync_run.duration || !settings || !max_rpm || max_rpm>INT32_MAX/10U || sync_run.count>=MOTOR_BUS_MAX_NODES ||
       sync_index(node)>=0) return "SYNC_ARGUMENT";
    if(!settings->profile_velocity || settings->profile_velocity>max_rpm ||
       settings->profile_velocity>MOTOR_CANOPEN_MAX_RPM) return "SYNC_PROFILE_VELOCITY";
    /* Signed position arithmetic must fit even with the tracking reserve.
     * The actual reference is checked during preparation. */
    if(motion_group_travel_limit(offset)>INT32_MAX) return "POSITION_RANGE";
    if(!motor_supply_profile(settings->nominal_voltage).regression_motion_qualified)
        return "MOTOR_PROFILE_MOTION_UNQUALIFIED";
    unsigned b=0;
    while(b<bus.count && bus.nodes[b].node!=node) ++b;
    if(b==bus.count) return "BUS_SCAN_FIRST";
    unsigned i=sync_run.count++;
    sync_run.axes[i].obs=(Observation){.node=node,.request_node=node,.response_node=node,
        .nmt=bus.nodes[b].nmt,.heartbeats=bus.nodes[b].heartbeats,.last_heartbeat=bus.nodes[b].last};
    sync_run.axes[i].settings=*settings;
    sync_run.offsets[i]=offset;
    sync_run.max_rpm[i]=max_rpm;
    return NULL;
}
const char *motor_service_sync_prepare(void)
{
    if(sync_run.active || test.heartbeat || test.armed || aq.open || configuration.phase)
        return "MODE_RUNNING";
    if(lock_reason) return locked_response;
    if(sync_run.count<2 || sync_run.state!=MODE_OFF) return "SYNC_ARGUMENT";
    if(!platform.wait_until || !platform.send_deadline || !platform.receive_timed)
        return "MOTION_TIMING_UNAVAILABLE";
    if(platform.motion_transport_qualified && !platform.motion_transport_qualified())
        return "NATIVE_RETRY_MOTION_UNQUALIFIED";
    sync_run.active=true;
    sync_run.state=MODE_READY; /* Preparing */
    sync_run.reason="PREPARING";
    sync_run.index=sync_run.prepared=0;
    sync_run.planned_total=sync_run.total=(sync_run.duration+2*studio_mode7_profile.hold_ms)/sync_run.period_ms;
    sync_run.lease=now()+3000000;
    atomic_store(&stop_requested,false);
    sync_select(0);
    return NULL;
}
const char *motor_service_sync_start(void)
{
    if(!sync_run.active || sync_run.state!=MODE_PREPARED || lock_reason ||
       now()>sync_run.lease) return "PREPARE_FIRST";
    if(platform.motion_transport_qualified && !platform.motion_transport_qualified())
        return "NATIVE_RETRY_MOTION_UNQUALIFIED";
    sync_run.state=MODE_RUNNING;
    sync_run.reason="ARMING";
    sync_run.arming=true;
    sync_run.index=0;
    sync_run.lease=now()+3000000;
    return NULL;
}
static void sync_signal_stop(void) { atomic_store(&stop_requested,true); }
const char *motor_service_sync_stop(void)
{
    if(sync_run.active) sync_signal_stop();
    return NULL;
}
bool motor_service_sync_finalizing(void)
{
    return sync_run.active && sync_run.cleanup;
}

void motor_service_sync_status(unsigned i,MotorSyncStatus *out)
{
    if(!out) return;
    *out=(MotorSyncStatus){.state=sync_run.state,.count=sync_run.count,
        .prepared=sync_run.prepared,.cycles=sync_run.stream.cycles,.total=sync_run.total,
        .reason=sync_run.reason?sync_run.reason:"NONE"};
    if(sync_run.active && !sync_run.cleanup && now()<=sync_run.lease)
        sync_run.lease=now()+3000000;
    if(i>=sync_run.count) return;
    MotorTest *a=&sync_run.axes[i];
    StudioSyncAxis *f=&sync_run.stream.axes[i];
    out->node=a->obs.node;
    out->reference=a->reference;
    out->feedback_valid=f->feedback_us!=0;
    out->target=out->feedback_valid?f->feedback_target:a->reference;
    out->actual=out->feedback_valid?f->actual_position:signed32(a->status.position);
    out->statusword=out->feedback_valid?f->statusword:(uint16_t)a->status.statusword;
    out->disable_verified=sync_run.disabled[i];
    if(out->disable_verified) out->statusword=(uint16_t)a->status.statusword;
}

static Mode7HoldEvidence sync_hold[MOTOR_BUS_MAX_NODES];

static bool sync_guard(void *ctx)
{
    (void)ctx;
    const char *e=lock_reason?lock_reason:sync_run.peer_error?sync_run.peer_error:peer_check();
    uint8_t node=0;
    if(!e && !platform.transport_clean()) e="CAN_BACKEND";
    if(!e && atomic_load(&stop_requested)) e="STOP_REQUESTED";
    if(!e && now()>sync_run.lease) e="HOST_LEASE";
    if(!e) for(unsigned i=0;i<sync_run.count;++i) {
        if(!fresh(&sync_run.axes[i].obs)) {
            const Observation *o = &sync_run.axes[i].obs;
            int64_t queued_us = 0;
            bool queued = o->heartbeats && o->nmt == 5 &&
                platform.queued_heartbeat &&
                platform.queued_heartbeat(o->node, 5, &queued_us);

            int64_t check_us = now();

            if (!queued || queued_us <= o->last_heartbeat ||
                queued_us > check_us ||
                check_us - queued_us > 1500000LL)
                e="HEARTBEAT_STALE";
        }
        else if(sync_run.axes[i].obs.nmt!=5) e="NMT_NOT_OPERATIONAL";
        if(e) { node=sync_run.axes[i].obs.node; break; }
    }
    if(e) {
        if(!sync_run.guard_reason) {
            sync_run.guard_reason=e;
            sync_run.guard_node=node;
        }
        return false;
    }
    return true;
}
static bool sync_observe(void *ctx,const CanFrame *f,uint64_t ts)
{
    (void)ctx;
    int i=sync_index(f->id&0x7fU);
    if(i<0) {
        if(!peer_frame(f)) return false;
        peer_observe(f);
        return !peer_check();
    }
    if(sync_observe_other(f)) return false;
    /* Streaming heartbeat age uses the backend RX timestamp. */
    if ((f->id & 0x780U) == 0x700U && !sync_run.peer_error)
        sync_run.axes[i].obs.last_heartbeat=ts;
    MotorTest *a=&sync_run.axes[i];
    uint16_t base=f->id&0x780U;
    if(base==0x180U || base==0x280U || base==0x380U) {
        if(distance(signed32(mode7_le32(f->data)),a->reference)>motion_group_travel_limit(sync_run.offsets[i])) return false;
        if(base==0x380U) {
            if(f->dlc!=8) return false;
            uint32_t raw=mode7_le32(f->data+4);
            int32_t speed=raw<=65535?signed16(raw):signed32(raw);
            if(distance(speed,0)>sync_run.max_rpm[i]*10U) return false;
            unsigned hold_start=sync_run.planned_total-studio_mode7_profile.hold_ms/sync_run.period_ms;
            if(sync_run.stream.cycles>=hold_start) {
                int64_t begin=sync_run.release-(int64_t)(sync_run.stream.cycles-hold_start)*sync_run.period_us;
                if((int64_t)ts>=begin) mode7_hold_observe(&sync_hold[i],(int64_t)ts,
                    signed32(mode7_le32(f->data)),speed,a->reference,
                    MOTION_GROUP_SETTLE_POSITION_COUNTS,MOTOR_PREP_SETTLE_VELOCITY);
            }
        }
    }
    return !sync_run.peer_error;
}
static bool sync_feedback(void *ctx,unsigned i,int32_t actual,uint16_t sw,uint64_t ts)
{
    (void)ctx;(void)sw;(void)ts;
    int64_t travel=distance(actual,sync_run.axes[i].reference);
    uint64_t error=(uint64_t)distance(actual,sync_run.stream.axes[i].applied_target);
    ++sync_run.tracking[i].samples;
    sync_run.tracking[i].sum+=error;
    sync_run.tracking[i].sum_squared+=(double)error*(double)error;
    if(error>sync_run.tracking[i].peak)
        sync_run.tracking[i].peak=error;

    /* Initial hold must remain stationary. At the final hold, require
     * strict rest for COMPLETE, not as an immediate abort before settling.
     * Tracking is measured; excursion and initial hold remain supervised. */
    bool initial_hold=sync_run.stream.cycles<studio_mode7_profile.hold_ms/sync_run.period_ms;
    return travel<=motion_group_travel_limit(sync_run.offsets[i]) &&
        (!initial_hold || travel<=MOTION_HOLD_COUNTS);
}
static uint64_t sync_now(void *ctx) { (void)ctx; return (uint64_t)now(); }

static CanBackendResult sync_receive(void *ctx,CanFrame *f,uint64_t deadline,uint64_t *stamp)
{
    (void)ctx;
    do {
        int64_t t=0;
        CanBackendResult rc=platform.receive_timed(f,&t);
        if(rc==CAN_BACKEND_OK) { *stamp=(uint64_t)t; return rc; }
        if(rc!=CAN_BACKEND_WOULD_BLOCK || (uint64_t)now()>=deadline || !sync_guard(NULL)) return rc;
    } while(true);
}
static CanBackendResult sync_send(void *ctx,const CanFrame *f,uint64_t deadline,uint64_t *done)
{
    (void)ctx;
    int64_t slot=sync_run.release+sync_run.sync_slot_us, t=0;
    if(f->id==0x080U) {
        /* Preserve original absolute SYNC slot; service incoming traffic
         * while waiting. Never emit SYNC after the slot tolerance expires. */
        while(now()<slot) {
            CanFrame pending={0}; int64_t rx=0;
            CanBackendResult rc=platform.receive_timed(&pending,&rx);
            if(rc==CAN_BACKEND_OK) {
                if((pending.id&0x780U)==0x480U || !sync_observe(NULL,&pending,(uint64_t)rx))
                    return CAN_BACKEND_ERROR;
            } else if(rc!=CAN_BACKEND_WOULD_BLOCK) return rc;
            if(!sync_guard(NULL)) return CAN_BACKEND_ERROR;
        }
        if(now()-slot>MOTION_SYNC_LATE_US || !sync_guard(NULL)) return CAN_BACKEND_ERROR;
    } else {
        if(now()>=slot) return CAN_BACKEND_ERROR;
        deadline=(uint64_t)slot;
    }
    CanBackendResult rc=platform.send_deadline(f,(int64_t)deadline,&t);
    *done=(uint64_t)t;
    return rc;
}

/* Group terminal settling: no target output, and no relaxed drive-status
 * or current checks. Require consecutive fresh samples inside the final
 * position window and the shared preparation velocity tolerance. */
static const char *sync_settle_disabled(int32_t anchor)
{
    int64_t deadline=now()+(int64_t)MOTION_GROUP_SETTLE_TIMEOUT_MS*1000;
    unsigned good=0;
    while(now()<deadline) {
        uint32_t current=0;
        const char *e=mode_sample();
        if(e) return e;
        if((e=mode_read(0x6078,0,2,&current))) return e;
        if(!motor_lifecycle_disabled_status(test.status.statusword) ||
           current>test.settings.current_limit) return "MODE7_STATIONARY_STATE";
        if(distance(signed32(test.status.position),anchor)<=MOTION_GROUP_SETTLE_POSITION_COUNTS &&
           motor_lifecycle_prepare_velocity(test.status.velocity)) {
            if(++good>=MOTOR_REST_SAMPLES) return NULL;
        } else good=0;
        if((e=init_pause(&test.obs))) return e;
    }
    return "MODE7_STATIONARY_TIMEOUT";
}

static void sync_finish(const char *reason,bool stopped)
{
    const int64_t terminal_us=now();
    if(platform.trace_freeze) platform.trace_freeze();
    MotorCanEvidence fault_can={0};
    if(platform.capture_can_evidence) platform.capture_can_evidence(&fault_can);
    const bool was_streaming=sync_run.state==MODE_RUNNING && !sync_run.arming;
    const bool fault_transport_clean=platform.transport_clean();
    const char *fault_peer=sync_run.peer_error;
    uint8_t fault_nmt[MOTOR_BUS_MAX_NODES]={0};
    int64_t fault_hb[MOTOR_BUS_MAX_NODES]={0};

    for(unsigned i=0;i<sync_run.count;++i) {
        fault_nmt[i]=sync_run.axes[i].obs.nmt;
        if(sync_run.axes[i].obs.heartbeats)
            fault_hb[i]=sync_run.axes[i].obs.last_heartbeat;
    }

    /* Distinguish communication faults from recoverable motion faults. */
    bool communication_fault = !fault_transport_clean ||
        fault_peer || lock_reason || sdo_uncertain;

    for(unsigned i=0;i<sync_run.count;++i) {
        if(!fresh(&sync_run.axes[i].obs) ||
           sync_run.axes[i].obs.nmt!=5)
            communication_fault=true;
    }

    sync_run.state=MODE_STOPPING;
    sync_run.cleanup=true;

    if(communication_fault) {
        sync_run.heartbeat=false;
        for(unsigned i=0;i<sync_run.count;++i)
            sync_run.axes[i].heartbeat=false;
    }

    /* First disable every armed axis. Never spend settling time on one
     * while another remains enabled. No SYNC or target replay on failure. */
    const char *disable_result[MOTOR_BUS_MAX_NODES]={0};
    for(unsigned i=0;i<sync_run.count;++i) {
        sync_select(i);
        if(!test.armed) continue;
        const char *e=NULL;
        if(lock_reason) e="LOCKED";
        else if(sdo_uncertain) e="SDO_UNCERTAIN";
        else if(!platform.transport_clean()) e="CAN_BACKEND";
        else {
            test.status.state=MODE_STOPPING;
            terminal_disable_scope=true;
            e=mode_wr(0x6040,2,0);
            if(!e) e=mode_eq(0x2613,0,2,0);
            terminal_disable_scope=false;
        }
        if(e) { if(!reason) reason=e; }
        else { test.armed=false; sync_run.disabled[i]=true; sync_run.disabled_at[i]=now(); }
        disable_result[i]=e?e:"REGISTER_VERIFIED";
    }
    for(unsigned i=0;i<sync_run.count;++i)
        if(disable_result[i])
            printf("SYNC_DISABLE,node=%u,result=%s\n",(unsigned)sync_run.axes[i].obs.node,disable_result[i]);
    fflush(stdout);
    printf("SYNC_FINALIZE,node=0,stage=BEGIN\n");
    fflush(stdout);
    if(was_streaming && reason && platform.trace_report)
        platform.trace_report();

    /* Diagnostics are emitted only after every disable has been attempted.
     * Do not add UART output or CAN requests to live interpolation. */
    if(was_streaming) {
        const StudioSyncGroup *g=&sync_run.stream;
        printf("SYNC_TIMING,period_us=%lu,slot_us=%lu,cycles=%lu,stage=%s,node=%u,tx_confirmed=%u,last_rx_id=%03X,last_rx_us=%llu,tx_done_us=%llu,release_late_us=%lld,wake_late_us=%lld,missed_lead=%lu\n",
            (unsigned long)sync_run.period_us,(unsigned long)sync_run.sync_slot_us,
            (unsigned long)g->cycles,g->stage?g->stage:"NONE",(unsigned)g->exchange_node,
            (unsigned)g->tx_confirmed,(unsigned)g->last_rx_id,(unsigned long long)g->last_rx_us,(unsigned long long)g->last_tx_done_us,
            (long long)sync_run.timing.max_entry_late_us,(long long)sync_run.timing.max_wake_late_us,
            (unsigned long)sync_run.timing.missed_lead);
        for(unsigned i=0;i<g->count;++i) {
            const StudioSyncAxis *a=&g->axes[i];
            const double mse = sync_run.tracking[i].samples ?
                sync_run.tracking[i].sum_squared /
                sync_run.tracking[i].samples : 0.0;

            printf("SYNC_TRACK_STATS,node=%u,samples=%lu,peak_counts=%llu,sum_counts=%llu,mean_squared_counts=",
                (unsigned)a->node,
                (unsigned long)sync_run.tracking[i].samples,
                (unsigned long long)sync_run.tracking[i].peak,
                (unsigned long long)sync_run.tracking[i].sum);

            if (mse >= 0.0 && mse < 18446744073709551616.0) {
                unsigned long long whole = (unsigned long long)mse;
                unsigned frac = (unsigned)((mse - (double)whole) * 1000.0 + 0.5);
                if (frac >= 1000U) {
                    ++whole;
                    frac = 0;
                }
                printf("%llu.%03u\n", whole, frac);
            } else {
                puts("nan");
            }

            printf("SYNC_AXIS_TIMING,node=%u,replies=%lu,last_reply_us=%lu,max_reply_us=%lu,last_feedback_us=%llu\n",
                (unsigned)a->node,(unsigned long)a->replies,(unsigned long)a->last_reply_us,
                (unsigned long)a->max_reply_us,(unsigned long long)a->feedback_us);

            if(reason) {
                printf("SYNC_AXIS_FAULT,node=%u,nmt=%u,hb_age_us=%lld,feedback_age_us=%lld,valid=%u,target=%ld,actual=%ld,sw=%04X\n",
                    (unsigned)a->node,
                    (unsigned)fault_nmt[i],
                    (long long)(fault_hb[i]?terminal_us-fault_hb[i]:-1),
                    (long long)(a->feedback_us?terminal_us-(int64_t)a->feedback_us:-1),
                    (unsigned)(a->feedback_us!=0),
                    (long)a->feedback_target,
                    (long)a->actual_position,
                    (unsigned)a->statusword);
            }
        }
        if(reason && platform.capture_can_evidence) {
            const MotorCanEvidence *b=&sync_run.cycle_can,*f=&fault_can;
            printf("SYNC_RX_POLL,max_gap_us=%lld\n",
                (long long)f->rx_poll_max_gap_us);
            printf("SYNC_CAN_AT_FAULT,sts=%02lX,err=%04lX,tec=%lu,rec=%lu,fault=%u,rx_overrun=%u,rx_queued=%lu,rx_high_water=%lu,last_rx_id=%03lX,last_rx_us=%lld\n",
                (unsigned long)f->sts,(unsigned long)f->err,(unsigned long)(f->err&255U),
                (unsigned long)((f->err>>8)&127U),(unsigned)f->fault,(unsigned)f->rx_overrun,
                (unsigned long)f->rx_queued,(unsigned long)f->rx_high_water,(unsigned long)f->last_rx_id,(long long)f->last_rx_us);
            printf("SYNC_CAN_CYCLE_DELTA,tx_attempts=%lu,tx_ok=%lu,rx_frames=%lu,ack=%lu,bit1=%lu,bit0=%lu,stuff=%lu,form=%lu,crc=%lu\n",
                (unsigned long)(f->tx_attempts-b->tx_attempts),(unsigned long)(f->tx_ok-b->tx_ok),
                (unsigned long)(f->rx_frames-b->rx_frames),(unsigned long)(f->ack-b->ack),
                (unsigned long)(f->bit1-b->bit1),(unsigned long)(f->bit0-b->bit0),
                (unsigned long)(f->stuff-b->stuff),(unsigned long)(f->form-b->form),(unsigned long)(f->crc-b->crc));
        }
        fflush(stdout);
    }
    if(sync_run.stream.fault_detail) {
        const StudioSyncGroup *g=&sync_run.stream;
        printf("SYNC_TPDO_DIAG,node=%u,cycle=%lu,detail=%s,expected_id=%03X,wait_us=%lld,deadline_delta_us=%lld,rx_result=%d,rx_id=%03X,rx_us=%llu,rx_remaining=%u,peer=%s,transport_clean=%u\n",
            (unsigned)g->fault_node,(unsigned long)g->cycles,g->fault_detail,0x480U+g->fault_node,
            (long long)((int64_t)g->fault_time_us-(int64_t)g->fault_tx_done_us),
            (long long)((int64_t)g->fault_time_us-(int64_t)g->fault_deadline_us),
            g->fault_rx_result,(unsigned)g->fault_rx_id,(unsigned long long)g->fault_rx_us,
            g->fault_rx_remaining,fault_peer?fault_peer:"NONE",
            (unsigned)fault_transport_clean);
        if(g->fault_rx_id && g->fault_rx_dlc)
            printf("SYNC_TPDO_FRAME,node=%u,dlc=%u,statusword=%04X,actual=%ld\n",
                (unsigned)g->fault_node,(unsigned)g->fault_rx_dlc,
                (unsigned)g->fault_statusword,(long)g->fault_actual);
        fflush(stdout);
    }
    if(reason && !strcmp(reason,"MODE7_PRE_DISABLE_STATIONARY")) {
        for(unsigned i=0;i<sync_run.count;++i) {
            const Mode7HoldEvidence *h=&sync_hold[i];
            printf("SYNC_HOLD_DIAG,node=%u,frames=%u,good=%u,velocity_raw=%ld,position_error=%lld,age_us=%lld,max_gap_us=%lld,ready=%u\n",
                (unsigned)sync_run.axes[i].obs.node,h->frames,h->good,(long)h->velocity,
                (long long)((int64_t)h->position-sync_run.axes[i].reference),
                (long long)(h->frames?terminal_us-h->last_frame_us:-1),
                (long long)h->max_gap_us,(unsigned)mode7_hold_ready(h,terminal_us));
        }
        fflush(stdout);
    }
    if(sync_run.guard_reason) {
        printf("SYNC_GUARD_DIAG,node=%u,reason=%s\n",(unsigned)sync_run.guard_node,sync_run.guard_reason);
        fflush(stdout);
    }
    if(sync_run.stream.faulted) platform.report_transport();
    /* Preserve the existing pending-target rule: never restore a PDO mapping
     * or re-arm if a group cycle was interrupted before confirmed SYNC. */
    if(sync_run.stream.pending && !reason) reason="MODE7_PENDING_TARGET";
    if(!communication_fault && !sync_run.stream.pending &&
       !lock_reason && !sdo_uncertain) {
        for(unsigned i=0;i<sync_run.count;++i) {
            sync_select(i);
            if(!test.m7_configured || test.armed) continue;
            int64_t cleanup_start=now();
            printf("SYNC_FINALIZE,node=%u,stage=SAMPLE_BEGIN\n",
                (unsigned)test.obs.node);
            fflush(stdout);
            const char *e=mode_sample();
            printf("SYNC_FINALIZE,node=%u,stage=SAMPLE_END,result=%s,elapsed_us=%lld\n",
                (unsigned)test.obs.node,e?e:"OK",
                (long long)(now()-cleanup_start));
            fflush(stdout);
            if(!e) {
                int32_t anchor=(stopped || reason)?signed32(test.status.position):test.reference;
                if(distance(anchor,test.reference)>motion_group_travel_limit(sync_run.offsets[i])) e="MODE7_TRAVEL";
                else if(stopped || reason || !sync_run.disabled_at[i])
                    e=mode7_stationary(anchor,false,false);
                else {
                    cleanup_start=now();
                    printf("SYNC_FINALIZE,node=%u,stage=SETTLE_BEGIN\n",
                        (unsigned)test.obs.node);
                    fflush(stdout);
                    e=sync_settle_disabled(anchor);
                    printf("SYNC_FINALIZE,node=%u,stage=SETTLE_END,result=%s,elapsed_us=%lld\n",
                        (unsigned)test.obs.node,e?e:"OK",
                        (long long)(now()-cleanup_start));
                    fflush(stdout);
                }
            }
            if(!e && sync_run.stream.cycles) {
                e=mode_eq(0x607a,0,4,(uint32_t)sync_run.stream.axes[i].applied_target);
                if(!e) e=mode_eq(0x261c,0,2,1);
            }
            if(!e) {
                cleanup_start=now();
                printf("SYNC_FINALIZE,node=%u,stage=RESTORE_BEGIN\n",
                    (unsigned)test.obs.node);
                fflush(stdout);
                e=mode7_restore();
                printf("SYNC_FINALIZE,node=%u,stage=RESTORE_END,result=%s,elapsed_us=%lld\n",
                    (unsigned)test.obs.node,e?e:"OK",
                    (long long)(now()-cleanup_start));
                fflush(stdout);
            }
            if(!e) sync_run.disabled[i]=true;
            if(e && !reason) reason=e;
        }
    }
    bool unverified=false;
    for(unsigned i=0;i<sync_run.count;++i)
        if(sync_run.axes[i].armed || sync_run.axes[i].m7_configured) unverified=true;
    if(!reason && (unverified || lock_reason || sdo_uncertain)) reason="SYNC_DISABLE_UNVERIFIED";
    if(unverified || sync_run.stream.pending || lock_reason || sdo_uncertain ||
       (reason && sync_run.stream.faulted &&
        !motor_lifecycle_clean_timing_fault(reason,7,platform.transport_clean(),
            sync_run.stream.pending,sync_run.stream.cycles,sync_run.stream.cycles,sync_run.stream.cycles)))
        lock(reason?reason:"SYNC_PENDING");
    /* A bus fault prevents claiming disable. Existing drive watchdog
     * remains the fallback when a correlated disable cannot be obtained. */
    sync_run.state=reason?MODE_FAULT:stopped?MODE_STOPPED:MODE_COMPLETE;
    sync_run.reason=reason?reason:stopped?"STOPPED":"COMPLETE";

    if(reason) {
        for(unsigned i=0;i<sync_run.count;++i) {
            printf("SYNC_AXIS_TERMINAL,node=%u,disabled=%u,armed=%u,m7_configured=%u,reason=%s\n",
                (unsigned)sync_run.axes[i].obs.node,
                (unsigned)sync_run.disabled[i],
                (unsigned)sync_run.axes[i].armed,
                (unsigned)sync_run.axes[i].m7_configured,
                reason);
        }
        fflush(stdout);
    }

    sync_run.active=sync_run.heartbeat=sync_run.cleanup=sync_run.arming=false;
    current_test=&single_test;
    bus.selected=0;
    atomic_store(&stop_requested,false);
}

/* Acquire stable heartbeat evidence before initialization.
 * No recovery commands or motor configuration writes here. */
static const char *sync_acquire_heartbeats(void)
{
    const char *error=NULL;
    bool stable=false;

    if(sync_run.heartbeat || sync_run.prepared)
        return "HEARTBEAT_ACQUISITION_STATE";

    for(unsigned i=0;i<sync_run.count;++i)
        if(sync_run.axes[i].armed ||
           sync_run.axes[i].heartbeat)
            return "HEARTBEAT_ACQUISITION_STATE";

    for(unsigned i=0;i<sync_run.count;++i) {
        Observation *o=&sync_run.axes[i].obs;
        o->heartbeats=0;
        heartbeat_acquisition[i]=o;
    }

    const int64_t deadline=now()+6500000LL;

    while(now()<deadline) {
        if(atomic_load(&stop_requested)) {
            error="STOP_REQUESTED";
            break;
        }

        error=drain(&test.obs,true);
        if(error) break;

        stable=true;
        for(unsigned i=0;i<sync_run.count;++i) {
            Observation *o=&sync_run.axes[i].obs;
            if(!fresh(o) || o->heartbeats<3)
                stable=false;
        }

        if(stable) break;
        platform.wait();
    }

    for(unsigned i=0;i<MOTOR_BUS_MAX_NODES;++i)
        heartbeat_acquisition[i]=NULL;

    if(error) return error;
    return stable?NULL:"HEARTBEAT_MISSING";
}

static void sync_tick(void)
{
    const char *e=NULL;
    if(atomic_load(&stop_requested) || now()>sync_run.lease) {
        sync_finish(NULL,true);
        return;
    }
    if(sync_run.state==MODE_READY) {
        unsigned i=sync_run.index;
        sync_select(i);
        if(i==0) {
            /* Refresh the actual heartbeat history after editing the GUI;
             * scan data may be old, so do not treat it as live evidence. */
            e=sync_acquire_heartbeats();
            if(e) {
                sync_finish(e,atomic_load(&stop_requested));
                return;
            }
            /* Node 127 heartbeat is broadcast. Qualify every selected
             * entry before any heartbeat can restore the watchdog. Known
             * retained watchdog-enable signatures may use the existing
             * isolated disable-and-readback route, never a blind reset. */
            bool needs_disable[MOTOR_BUS_MAX_NODES]={0};
            for(unsigned j=0;j<sync_run.count;++j) {
                sync_select(j);
                MotorInitReport entry={0};
                MotorInitIo io={.context=&test.obs,.read=init_read,.nmt=init_nmt};
                open_isolated_recovery(&test.obs,45000000LL);
                e=motor_lifecycle_snapshot(&io,&entry);
                close_isolated_recovery(&test.obs,e);
                bool confirmed=test.settings.pending_clearance_confirmed==1;
                if(!e && !motor_supply_matches(test.settings.nominal_voltage,entry.voltage))
                    e="INIT_SUPPLY_PROFILE_MISMATCH";
                if(!e) {
                    e=motor_lifecycle_initialization_reason(&entry,test.obs.node,confirmed);
                    if(e && confirmed && motor_lifecycle_fault_disable_eligible(&entry,test.obs.node)) {
                        needs_disable[j]=true;
                        e=NULL;
                    }
                }
                test.status.statusword=entry.sw;
                test.status.position=entry.position;
                test.status.velocity=entry.velocity;
                const char *why=e?e:sync_run.peer_error?sync_run.peer_error:peer_check();
                report_init_entry("SYNC_ENTRY",test.obs.node,&entry,
                    why?why:needs_disable[j]?"WATCHDOG_DISABLE_REQUIRED":"QUALIFIED");
                if(why) { sync_finish(why,false); return; }
                sync_run.entry_checked[j]=!needs_disable[j];
                if(atomic_load(&stop_requested)) { sync_finish(NULL,true);return; }
            }
            /* All other axes are qualified. No controller heartbeat, target,
             * mode or SYNC command is sent until each candidate proves
             * disabled using the common watchdog fault-disable procedure. */
            for(unsigned j=0;j<sync_run.count;++j) if(needs_disable[j]) {
                sync_select(j);
                MotorInitReport entry={0};
                MotorInitIo io={.context=&test.obs,.read=init_read,.disable=init_disable,
                                .pause=init_pause,.nmt=init_nmt};
                test.obs.initialization_changed=false;
                open_isolated_recovery(&test.obs,45000000LL);
                e=motor_lifecycle_fault_disable(&io,test.obs.node,&entry);
                close_isolated_recovery(&test.obs,e);
                if(!e) e=motor_lifecycle_initialization_reason(&entry,test.obs.node,true);
                report_init_entry("SYNC_WATCHDOG_DISABLE",test.obs.node,&entry,e?e:"REGISTER_VERIFIED");
                if(e) {
                    if(test.obs.initialization_changed) lock(e);
                    sync_finish(e,false);return;
                }
                sync_run.entry_checked[j]=true;
                sync_run.disabled[j]=true;
                test.status.statusword=entry.sw;
                if(sync_run.peer_error || peer_check()) {
                    sync_finish(sync_run.peer_error?sync_run.peer_error:peer_check(),false);return;
                }
                if(atomic_load(&stop_requested)) { sync_finish(NULL,true);return; }
            }
            sync_select(i);
        }
        MotorInitReport report={0};
        MotorInitSettings settings=test.settings;
        if((e=motor_service_initialize(test.obs.node,&settings,&report)) ||
           (e=mode7_prepare()) || sync_run.peer_error || peer_check()) {
            bool stop=atomic_load(&stop_requested) ||
                (e && (!strcmp(e,"MOTION_PREFLIGHT_CANCELLED") || !strcmp(e,"MODE_STOP_REQUESTED")));
            sync_finish(stop?NULL:e?e:sync_run.peer_error?sync_run.peer_error:peer_check(),stop);
            return;
        }
        printf("SYNC_PROFILE_VELOCITY,node=%u,requested=%lu,readback=%lu\n",
            (unsigned)test.obs.node,(unsigned long)settings.profile_velocity,
            (unsigned long)report.profile_velocity);
        /* Recovery authorization belongs to initialization only. */
        test.obs.recovery_pending=false;
        sync_run.disabled[i]=true;
        ++sync_run.prepared;
        if(++sync_run.index==sync_run.count) {
            uint8_t nodes[MOTOR_BUS_MAX_NODES];
            int32_t refs[MOTOR_BUS_MAX_NODES];
            for(unsigned j=0;j<sync_run.count;++j) {
                nodes[j]=sync_run.axes[j].obs.node; refs[j]=sync_run.axes[j].reference;
            }
            if(!studio_sync_group_init(&sync_run.stream,nodes,refs,sync_run.count)) {
                sync_finish("SYNC_ARGUMENT",false); return;
            }
            sync_run.state=MODE_PREPARED;
            sync_run.reason="NONE";
        }
        /* Preparation is disabled-only and can exceed a status request; the
         * host has to poll again before Start is accepted. */
        sync_run.lease=now()+3000000;
        return;
    }
    if(sync_run.state==MODE_PREPARED) {
        if((e=drain(&test.obs,true)) || sync_run.peer_error || peer_check())
            sync_finish(e?e:sync_run.peer_error?sync_run.peer_error:peer_check(),false);
        return;
    }
    if(sync_run.arming) {
        sync_select(sync_run.index);
        test.status.state=MODE_RUNNING;
        test.lease=sync_run.lease;
        sync_run.disabled[sync_run.index]=false;
        if((e=mode7_arm_axis()) || sync_run.peer_error || peer_check()) {
            bool stop=atomic_load(&stop_requested) || (e && !strcmp(e,"MODE_STOP_REQUESTED"));
            sync_finish(stop?NULL:e?e:sync_run.peer_error?sync_run.peer_error:peer_check(),stop);
            return;
        }
        if(++sync_run.index==sync_run.count) {
            sync_run.arming=false;
            sync_run.reason="NONE";
            sync_run.release=now()+sync_run.period_us;
            memset(sync_hold,0,sizeof sync_hold);
            if(platform.trace_reset) platform.trace_reset();
        }
        return;
    }
    if(platform.capture_can_evidence) platform.capture_can_evidence(&sync_run.cycle_can);
    sync_run.stream.stage="RELEASE"; sync_run.stream.exchange_node=0;
    sync_run.stream.tx_confirmed=false; sync_run.stream.last_tx_done_us=0;
    if(!motion_wait_release(platform.now_us,platform.wait_until,sync_run.release,&sync_run.timing) ||
       now()-sync_run.release>MOTION_RELEASE_LATE_US) { sync_finish("MOTION_RELEASE_DEADLINE",false); return; }
    if(now()>=sync_run.heartbeat_due) {
        sync_run.stream.stage="HEARTBEAT";
        CanFrame f={0}; int64_t done=0;
        if(!canopen_heartbeat_build(127,CANOPEN_HEARTBEAT_OPERATIONAL,&f) ||
           platform.send_deadline(&f,sync_run.release+sync_run.sync_slot_us,&done)!=CAN_BACKEND_OK) {
            sync_finish("MOTION_HEARTBEAT_TX",false); return;
        }
        sync_run.heartbeat_due=done+100000;
    }
    int32_t targets[MOTOR_BUS_MAX_NODES];
    uint32_t fraction=motion_group_fraction(sync_run.duration,studio_mode7_profile.hold_ms,
                                            sync_run.stream.cycles,sync_run.period_ms);
    for(unsigned i=0;i<sync_run.count;++i)
        targets[i]=sync_run.axes[i].reference+motion_group_offset(sync_run.offsets[i],fraction);
    const CanBackendConfirmedCycle transport={.now_us=sync_now,.send_confirmed=sync_send,.receive_until=sync_receive};
    StudioSyncIo io={.transport=&transport,.guard=sync_guard,.observe=sync_observe,.feedback=sync_feedback,
        .staging_deadline_us=(uint64_t)(sync_run.release+sync_run.sync_slot_us)};
    e=studio_sync_group_cycle(&sync_run.stream,&io,targets,sync_run.count,(uint64_t)(sync_run.release+sync_run.period_us));
    if(e) {
        bool stop=atomic_load(&stop_requested) || now()>sync_run.lease;
        sync_finish(stop && !sync_run.stream.pending?NULL:e,stop); return;
    }
    sync_run.release+=sync_run.period_us;
    if(sync_run.stream.cycles>=sync_run.planned_total) {
        bool settled=true;
        int64_t check_us=now();
        for(unsigned i=0;i<sync_run.count;++i)
            if(!mode7_hold_ready(&sync_hold[i],check_us)) settled=false;
        if(settled) {
            sync_run.total=sync_run.stream.cycles;
            sync_finish(NULL,false);
        } else if(sync_run.stream.cycles==sync_run.planned_total) {
            /* Continue the zero-offset hold for the group settling budget.
             * No additional travel is commanded. */
            sync_run.total=sync_run.planned_total+(uint32_t)((MOTION_GROUP_SETTLE_TIMEOUT_MS*1000U)/sync_run.period_us);
            sync_run.reason="SETTLING";
        } else if(sync_run.stream.cycles>=sync_run.total)
            sync_finish("MODE7_PRE_DISABLE_STATIONARY",false);
    }
}

#include "sync_characterization.inc"
