/* Detection and explicit address commissioning based on D05/DADDR.
 * Single actuator/controller, independent torque isolation required.
 * Address/save, isolated initialization and explicit bench mode tests.
 */
#include "motor_service.h"
#include "motor_lifecycle.h"
#include "motor_supply_profile.h"
#include "canopen_sdo.h"
#include "canopen_nmt.h"
#include "canopen_heartbeat.h"
#include <limits.h>
#include "motion_scheduler.h"
#include "motion_stream.h"
#include "sync_service.h"
#include <stdatomic.h>
#include <string.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

static MotorServicePlatform platform;
static bool initialized;
static const char *lock_reason;
static bool idle_transport_lock;
/* A recovered controller is not a fresh SDO transaction history. */
static bool sdo_uncertain, fault_diagnostics_eligible, diagnostic_epoch;
static char locked_response[64];

typedef struct {
    uint8_t node, nmt, request_node, response_node, alternate_response;
    unsigned heartbeats;
    unsigned init_ack_recoveries;
    int64_t init_ack_deadline;
    bool init_recovery_scope;
    bool preop_pending, start_pending, recovery_pending, initialization_changed;
    int64_t last_heartbeat;
} Observation;

/* CAN ownership is unchanged. All session work runs on the CAN owner. */
enum { MODE_OFF, MODE_READY, MODE_PREPARED, MODE_RUNNING, MODE_STOPPING,
       MODE_COMPLETE, MODE_FAULT, MODE_STOPPED };
typedef struct {
    MotorModeStatus status;
    Observation obs;
    MotorInitSettings settings;
    MotorSettling settling;
    MotorSettleWindow settle_window;
    int64_t heartbeat_due, lease, deadline, steady;
    /* Periodic Mode 1/3 status sampling is paced like V5 (50 ms after each
     * completed sample). Heartbeat, stop and lease checks still run every loop. */
    int64_t next_poll;
    int32_t reference, target;
    unsigned stage, samples;
    bool heartbeat, armed, end_after_stop;
    bool finalizing, final_stopped;
    bool m7_configured, m7_disable_attempted;
    uint32_t m7_previous_type;
    MotionStream m7;
    /* Custom Mode 3 table copied at Prepare; unused by fixed regressions. */
    bool custom, tracked;
    int64_t step_start;
    int32_t speed_base; /* highest speed still allowed while changing step */
} MotorTest;
/* Active Mode 3 profile: owned exclusively by the single-motor executor. */
static struct { int16_t rpm; uint16_t hold_ms; } active_profile[MOTOR_PROFILE_MAX_STEPS];
static MotorTest single_test;
static MotorTest *current_test=&single_test;
#define test (*current_test)
/* Group owns the same executor contexts, one per selected drive. */
static struct {
    MotorTest axes[MOTOR_BUS_MAX_NODES];
    int32_t offsets[MOTOR_BUS_MAX_NODES];
    uint32_t max_rpm[MOTOR_BUS_MAX_NODES];
    struct {
        uint32_t samples;
        uint64_t peak;
        uint64_t sum;
        double sum_squared;
    } tracking[MOTOR_BUS_MAX_NODES];
    StudioSyncGroup stream;
    unsigned count, index;
    uint32_t duration, total, planned_total, period_ms, period_us, sync_slot_us;
    MotorCanEvidence cycle_can;
    uint8_t state;
    bool active, heartbeat, preflight_done, cleanup, arming;
    bool disabled[MOTOR_BUS_MAX_NODES], entry_checked[MOTOR_BUS_MAX_NODES];
    int64_t disabled_at[MOTOR_BUS_MAX_NODES];
    unsigned prepared;
    int64_t lease, heartbeat_due, release;
    const char *reason, *peer_error, *guard_reason;
    uint8_t guard_node;
    MotionReleaseTiming timing;
} sync_run;
static void sync_tick(void);
static const char *sync_heartbeat(void);
static bool sync_selected(uint8_t node);
static const char *sync_observe_other(const CanFrame *f, int64_t received_us);
static const char *observe_heartbeat(Observation *o, const CanFrame *f, int64_t received_us);
static void sync_signal_stop(void);
/* Table being loaded by the host. Never read by a running test. */
static struct {
    unsigned count;
    uint32_t total_ms;
    uint8_t node;
    uint32_t max_rpm;
    struct { int16_t rpm; uint16_t hold_ms; } steps[MOTOR_PROFILE_MAX_STEPS];
} staged_profile;
/* Mode 7 terminal evidence: no formatting or extra SDO traffic inside the
 * 2 ms stream. Count distinct, spaced TPDO3 observations during the existing
 * final hold. Missing evidence can only prevent COMPLETE, never delay disable. */
/* Studio J6 regression: 800 ms fixed holds at both ends, within the
 * existing MotionProfile envelope. Preflight and live stream use one profile.
 * No dynamic extension for missing feedback. */
static const MotionProfile studio_mode7_profile = {
    .amplitude=16384, .leg_ms=2000, .hold_ms=800, .rounds=1
};
#define M7_STATIONARY_TIMEOUT_US 1200000LL
#define M7_HOLD_GOOD_REQUIRED 7U
#define M7_HOLD_SAMPLE_US 20000LL
#define M7_HOLD_MAX_GAP_US 100000LL
#define M7_POST_TRACE_CAP 16U
typedef struct {
    int64_t last_frame_us, last_count_us, min_gap_us, max_gap_us;
    int32_t position, velocity;
    unsigned good, frames;
} Mode7HoldEvidence;
typedef struct {
    int64_t time_us;
    int32_t position, velocity;
    uint32_t statusword, current;
    bool current_valid;
    uint8_t nmt;
} Mode7PostSample;
static struct {
    Mode7HoldEvidence hold;
    bool capture_post, hold_required, hold_qualified;
    int64_t disable_begin_us, disable_verified_us, hold_age_us;
    unsigned post_count;
    Mode7PostSample post[M7_POST_TRACE_CAP];
} m7_terminal;
/* Diagnostic-only snapshot; preserve the original guard priority and
 * wire-level fault reason. No I/O or formatting in the timed stream. */
static struct {
    const char *guard_cause, *prior_lock;
    bool started, captured;
    uint8_t nmt;
    unsigned heartbeat_frames, frames_at_end;
    int64_t last_heartbeat_us, min_gap_us, max_gap_us;
    int64_t at_us, age_us;
} m7_transport;
/* Read-only follow-up after an already latched, verified-disable velocity
 * fault. Keep the original lock, heartbeat cessation and all safety limits.
 * Idle CAN ownership already drains these frames. No additional bus I/O. */
#define M7_PASSIVE_TRACE_US 800000LL
#define M7_PASSIVE_TRACE_CAP 32U
static struct {
    bool active;
    uint8_t node;
    int64_t start_us, end_us, disable_us;
    unsigned count, dropped;
    struct { int64_t observed_us; CanFrame frame; } samples[M7_PASSIVE_TRACE_CAP];
} m7_passive;
static void mode7_passive_observe(const CanFrame *f);
static void mode7_passive_finish(const char *reason);
static atomic_bool stop_requested;
static bool terminal_disable_scope;
#define MODE_POLL_INTERVAL_US 50000LL
static void mode_tick(void);
static const char *mode_heartbeat(void);
static void mode7_tick(void);
static const char *mode7_prepare(void);
static const char *mode7_restore(void);
static const char *mode7_quiesce(bool stopped);
static const char *init_pause(void *);
static uint8_t init_nmt(void *);
static const char *init_read(void *,uint16_t,uint8_t,uint8_t,uint32_t *);
static bool open_isolated_recovery(Observation *,int64_t);
static void close_isolated_recovery(Observation *,const char *);

/* One commissioning operation at a time, held in MCU RAM, never auto-saved.
 * A live heartbeat can change before the stored address is activated. */
static struct {
    uint8_t phase, target, active, request_node, response_node;
    int64_t last_heartbeat;
    bool continuity_lost, interruption_seen;
} configuration;

typedef struct {
    uint16_t index;
    uint8_t sub, node;
} AqUploadKey;

static struct {
    Observation obs;
    MotorAqStatus status;
    int64_t deadline;
    bool active, open, restore_pending, preparing, guarded_disable;
    MotorAqStoredFrame *frames;
    AqUploadKey retired[24];
    unsigned retired_count;
    /* Stationary hybrid acquisition: one outstanding read, fixed phase per
     * signal, no extra storage and no retries after an uncertain exchange. */
    unsigned hybrid_rate, hybrid_next;
    bool hybrid_pending, stream, aligned;
    unsigned aligned_target, aligned_anchors;
    int64_t aligned_anchor_us;
    unsigned stream_read, stream_peak;
    int64_t stream_lease;
    int64_t hybrid_sent_us, hybrid_reply_deadline;
} aq;
static const uint16_t hybrid_objects[] = {0x6078U, 0x6079U, 0x2613U};
#define AQ_HYBRID_SIGNALS 3U
#define AQ_HYBRID_MIN_REPLY_US 1000LL
#define AQ_ALIGNED_SPACING_US 2500LL
#define AQ_ALIGNED_PERIOD_MARGIN_US 2000LL

static void (*aq_preparation_observer)(const MotorAqPreparation *, bool after);

void motor_service_aq_set_preparation_observer(void (*observe)(const MotorAqPreparation *, bool after))
{
    aq_preparation_observer = observe;
}

static void aq_note_preparation(const MotorAqPreparation *step, bool after)
{
    if (aq.preparing && aq_preparation_observer) aq_preparation_observer(step, after);
}

static void aq_poll(void);
static const char *aq_restore_timer(void);

static int64_t now(void) { return platform.now_us(); }

static MotorObservation mode_observation;
static MotorObservation dynamic_observation;
static uint32_t dynamic_count;
static bool dynamic_auxiliary;
static bool capture_initialization;
static int32_t signed32(uint32_t value);
static int32_t signed16(uint32_t value);

static const char *lock(const char *reason)
{
    diagnostic_epoch=false;
    if (!lock_reason) {
        lock_reason = reason;
        snprintf(locked_response, sizeof locked_response, "LOCKED_%s", reason);
    }
    return reason;
}

/* Observe continuity during commissioning only. Not proof of motor identity
 * or physical power history; the operator must repower the same motor. */
static void track_configuration(const CanFrame *f)
{
    if (!configuration.phase) return;
    int64_t t = now();
    bool gap = t - configuration.last_heartbeat > 1500000;
    if (configuration.phase == 1 && gap) configuration.continuity_lost = true;
    if (configuration.phase == 2 && gap) configuration.interruption_seen = true;
    if (!f || f->id < 0x701U || f->id > 0x77EU) return;
    uint8_t n = (uint8_t)(f->id - 0x700U);
    if (configuration.phase == 1) {
        if (n != configuration.active || f->dlc != 1 || f->data[0] != 5)
            configuration.continuity_lost = true;
        else configuration.last_heartbeat = t;
    } else if ((n == configuration.active || n == configuration.target) && f->dlc == 1) {
        if (f->data[0] == 0) configuration.interruption_seen = true;
        configuration.last_heartbeat = t;
    }
}

/* Motors found by the last scan. The selected one is tested; the others are
 * peers. Peer problems are recorded here and never lock the bus themselves, so
 * the executor can still disable the tested motor over a clean route. */
static struct {
    struct { uint8_t node, nmt; unsigned heartbeats; int64_t last, min_gap, max_gap; }
        nodes[MOTOR_BUS_MAX_NODES];
    unsigned count;
    uint8_t selected;
    const char *fault;
} bus;

static void peer_fault(const char *reason) { if (!bus.fault) bus.fault = reason; }

/* True when the frame belongs to a motor that is not being tested. SDO frames
 * are never peer traffic: only the selected motor is ever asked anything. */
static bool peer_frame(const CanFrame *f)
{
    uint16_t base = f->id & 0x780U;
    uint8_t node = (uint8_t)(f->id & 0x7FU);
    return bus.selected && node && node != bus.selected && node != 127U &&
        (base == 0x080U || base == 0x180U || base == 0x280U || base == 0x380U ||
         base == 0x480U || base == 0x700U);
}

static void peer_observe(const CanFrame *f)
{
    uint16_t base = f->id & 0x780U;
    unsigned i = 0;
    while (i < bus.count && bus.nodes[i].node != (f->id & 0x7FU)) ++i;
    if (i == bus.count) { peer_fault("PEER_UNKNOWN_NODE"); return; }
    if (base == 0x080U) peer_fault("PEER_EMERGENCY");
    else if (base == 0x700U) {
        uint8_t nmt = f->data[0];
        if (f->dlc != 1 || (nmt != 4 && nmt != 5 && nmt != 127)) {
            peer_fault("PEER_RESTARTED");
            return;
        }
        /* An idle motor follows the controller heartbeat between states 4 and 5
         * when a session starts or ends. During motion it must not change. */
        if ((test.armed || (sync_run.active && sync_run.state==MODE_RUNNING)) && nmt != bus.nodes[i].nmt) peer_fault("PEER_STATE_CHANGED");
        bus.nodes[i].nmt = nmt;
        bus.nodes[i].last = now();
    } else if (base == 0x180U && f->dlc == 6 && (f->data[4] & 0x3fU) == 0x37U)
        peer_fault("PEER_ENABLED");
}

static const char *peer_check(void)
{
    if (!bus.selected) return NULL;
    if (bus.fault) return bus.fault;
    for (unsigned i = 0; i < bus.count; ++i)
        if (bus.nodes[i].node != bus.selected && !sync_selected(bus.nodes[i].node) && now() - bus.nodes[i].last > 1500000)
            return "PEER_HEARTBEAT_LOST";
    return NULL;
}

/* Shared heartbeat transition validation. */
/* Non-NULL only during passive entry qualification. */
static Observation *heartbeat_acquisition[MOTOR_BUS_MAX_NODES];

static bool heartbeat_is_acquiring(const Observation *o)
{
    for(unsigned i=0;i<MOTOR_BUS_MAX_NODES;++i)
        if(heartbeat_acquisition[i]==o) return true;
    return false;
}

static const char *observe_heartbeat(Observation *o, const CanFrame *f, int64_t received_us)
{
        if (f->dlc != 1 || (f->data[0] != 4 && f->data[0] != 5 &&
                             f->data[0] != 127)) return "HEARTBEAT_STATE";
        if (heartbeat_is_acquiring(o) &&
            o->heartbeats &&
            (o->nmt == 5 || o->nmt == 127) &&
            f->data[0] == 4) {
            o->heartbeats = 0;
        }
        if (o->heartbeats && o->nmt != f->data[0] &&
            !(o->preop_pending && o->nmt == 5 && f->data[0] == 127) &&
            !(o->start_pending && o->nmt == 127 && f->data[0] == 5) &&
            !(o->recovery_pending && o->nmt == 4 && (f->data[0] == 5 || f->data[0] == 127)))
            return "HEARTBEAT_CHANGED";
        if (o->preop_pending && f->data[0] == 127) o->preop_pending = false;
        if (o->start_pending && f->data[0] == 5) o->start_pending = false;
        if (o->recovery_pending && (f->data[0] == 5 || f->data[0] == 127)) o->recovery_pending = false;
        o->nmt = f->data[0];
        o->heartbeats++;
        o->last_heartbeat = received_us;
    return NULL;
}

static const char *observe_at(Observation *o, const CanFrame *f, int64_t received_us)
{
    if (sync_run.active && o==&test.obs &&
        (f->id & 0x7fU)!=o->node && sync_selected(f->id & 0x7fU))
        return sync_observe_other(f, received_us);
    if (peer_frame(f)) { peer_observe(f); return NULL; }
    track_configuration(f);
    uint8_t node = (uint8_t)(f->id & 0x7FU);
    if (node < 1 || node > 126) return "UNEXPECTED_FRAME";
    /* Validate ownership before modifying heartbeat evidence. */
    if (o->node && o->node != node) return "MULTIPLE_NODES";
    uint16_t base = f->id & 0x780U;
    if (base == 0x700U) {
        const char *e = observe_heartbeat(o, f, received_us);
        if (e) return e;
    } else if (!((base == 0x180U && f->dlc == 6) ||
                 (base == 0x280U && f->dlc == 6) ||
                 (base == 0x380U && (f->dlc == 6 || f->dlc == 8)) ||
                 (base == 0x480U && f->dlc == 6))) {
        return "UNEXPECTED_FRAME";
    }
    o->node = node;
    return NULL;
}

static const char *observe(Observation *o, const CanFrame *f)
{
    return observe_at(o, f, now());
}

bool motor_service_init(const MotorServicePlatform *dependencies)
{
    // One initialization per boot; reinitialization cannot clear a fault lock.
    if (initialized || !dependencies ||
        !can_backend_valid(&dependencies->can) ||
        !dependencies->prepare_detection || !dependencies->transport_clean ||
        !dependencies->report_transport || !dependencies->recover_transport || !dependencies->now_us ||
        !dependencies->wait) return false;
    platform = *dependencies;
    initialized = true;
    return true;
}

void motor_service_idle(void)
{
    if (!initialized) return;
    if (sync_run.active) { sync_tick(); return; }
    if (test.heartbeat) { mode_tick(); return; }
    if (aq.open) { aq_poll(); return; }
    // No SDO request is outstanding here. Stale/foreign SDO traffic is a fault.
    for (unsigned i = 0; i < 64; ++i) {
        CanFrame f = {0};
        CanBackendResult rc = can_backend_receive(&platform.can, &f);
        if (rc == CAN_BACKEND_WOULD_BLOCK) break;
        if (rc != CAN_BACKEND_OK) {
            if(!lock_reason && !configuration.phase && !test.armed &&
               !test.m7_configured && !test.m7.pending &&
               (test.status.state==MODE_OFF || test.status.state==MODE_COMPLETE ||
                test.status.state==MODE_STOPPED)) idle_transport_lock=true;
            lock("RX_BACKEND");
            mode7_passive_finish("RX_BACKEND"); break;
        }
        if (f.id >= 0x580U && f.id <= 0x67FU) {
            idle_transport_lock=false;
            sdo_uncertain=true;
            lock("UNSOLICITED_SDO");
        }
        mode7_passive_observe(&f);
        track_configuration(&f);
    }
    track_configuration(NULL);
    if(m7_passive.active && now()>=m7_passive.end_us)
        mode7_passive_finish("WINDOW_COMPLETE");
}

void motor_service_report_transport(void)
{
    if (initialized) platform.report_transport();
}

const char *motor_service_recover_transport(void)
{
    if (!initialized) return "NOT_INITIALIZED";
    mode7_passive_finish("RECOVERY_REQUESTED");
    if(test.armed || test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING)
        return "MODE_RUNNING";
    if(test.heartbeat && !lock_reason) {
        const char *e=motor_service_mode_end();
        if(e) return e;
    }
    test.heartbeat=false;
    platform.report_transport();
    const char *reason=platform.recover_transport();
    if(reason) {platform.report_transport();return reason;}
    // Inspect fresh traffic before deciding whether the old idle lock can clear.
    motor_service_idle();
    if(lock_reason && idle_transport_lock && !configuration.phase &&
       !test.m7_configured && !test.m7.pending && platform.transport_clean()) {
        lock_reason=NULL;idle_transport_lock=false;
    }
    if(!platform.transport_clean()) {platform.report_transport();return "TRANSPORT";}
    if(!lock_reason) test.status=(MotorModeStatus){.state=MODE_OFF,.reason="NONE"};
    else {
        diagnostic_epoch=fault_diagnostics_eligible && !sdo_uncertain && !configuration.phase;
        printf("MOTOR_LIFECYCLE,TRANSPORT_ONLY,motor_lock=%s,diagnostic_access=%u,rearm=0\n",
               lock_reason,(unsigned)diagnostic_epoch);
    }
    platform.report_transport();
    return NULL;
}

/* AQ must retain unexpected PDO identifiers and lengths as evidence. Use
 * the existing heartbeat parser and fault rules without assuming PDO layout. */
static const char *aq_observe(Observation *o, const CanFrame *frame)
{
    if (peer_frame(frame)) return observe(o, frame);
    if (frame->id >= 0x701U && frame->id <= 0x77eU) return observe(o, frame);
    if (frame->id >= 0x81U && frame->id <= 0xfeU) return "AQ_EMCY";
    return NULL;
}

/* Only survey reads of these optional fields can use timeout recovery.
 * Internal capture and timer verification reads still require a response. */
static bool aq_optional_survey_read(uint16_t index, uint8_t sub)
{
    return (sub == 0U && (index == 0x1000U || index == 0x1008U || index == 0x1009U ||
                         index == 0x100aU || index == 0x260aU || index == 0x260bU)) ||
           (index == 0x1018U && sub <= 4U) ||
           ((index == 0x60f9U || index == 0x60fbU) && sub <= 2U) ||
           (index >= 0x1800U && index <= 0x1803U && (sub == 3U || sub == 5U));
}

static bool aq_retired(uint8_t node, uint16_t index, uint8_t sub)
{
    for (unsigned i = 0; i < aq.retired_count; ++i) {
        AqUploadKey key = aq.retired[i];
        if (key.node == node && key.index == index && key.sub == sub) return true;
    }
    return false;
}

/* An initiation or abort identifies the retired upload. A segment, download
 * acknowledgement or unrelated SDO is still an ambiguous response. */
static bool aq_late_upload(const Observation *o, const CanFrame *f)
{
    uint8_t cs = f->data[0];
    return f->id == 0x580U + o->response_node && f->dlc == 8U &&
        ((cs >= 0x40U && cs <= 0x42U) || (cs & 0xf3U) == 0x43U || cs == 0x80U) &&
        aq_retired(o->response_node, f->data[1] | ((uint16_t)f->data[2] << 8), f->data[3]);
}

static const char *drain(Observation *o, bool exchange_started)
{
    const char *hb = mode_heartbeat();
    if (hb) return hb;
    for (unsigned i = 0; i < 64; ++i) {
        CanFrame f = {0};
        CanBackendResult rc = can_backend_receive(&platform.can, &f);
        if (rc == CAN_BACKEND_WOULD_BLOCK)
            return platform.transport_clean() ? NULL :
                (exchange_started ? lock("TRANSPORT") : "TRANSPORT");
        if (rc != CAN_BACKEND_OK) return lock("RX_BACKEND");
        if (f.id >= 0x580U && f.id <= 0x67FU) {
            if (o == &aq.obs && aq_late_upload(o, &f)) continue;
            sdo_uncertain=true;
            return lock("UNSOLICITED_SDO");
        }
        const char *e = o == &aq.obs ? aq_observe(o, &f) : observe(o, &f);
        if (e) return exchange_started ? lock(e) : e;
    }
    return exchange_started ? lock("RX_BACKLOG") : "RX_BACKLOG";
}

#define HEARTBEAT_TIMEOUT_US 1500000LL

static bool heartbeat_fresh_at(int64_t received, int64_t current)
{
    return received <= current &&
           current - received <= HEARTBEAT_TIMEOUT_US;
}

static bool fresh(const Observation *o)
{
    return o->heartbeats && heartbeat_fresh_at(o->last_heartbeat, now());
}

static bool aq_abort_upload(const CanFrame *request, uint32_t code, MotorAqRead *record)
{
    CanFrame cancel = *request;
    cancel.data[0] = 0x80U;
    for (unsigned i = 0; i < 4U; ++i) cancel.data[4U+i] = (uint8_t)(code >> (8U*i));
    if (can_backend_send(&platform.can, &cancel) != CAN_BACKEND_OK) return false;
    record->client_abort_code = code;
    return true;
}

static const char *aq_recover_upload_timeout(Observation *o, const CanFrame *request,
                                            uint16_t index, uint8_t sub, MotorAqRead *record)
{
    if (lock_reason || test.heartbeat || test.armed || aq.active || aq.restore_pending ||
        configuration.phase || atomic_load(&stop_requested)) return lock("SDO_TIMEOUT");
    if (!platform.transport_clean()) return lock("TRANSPORT");
    if (!fresh(o)) return lock("HEARTBEAT_STALE");
    if (aq.retired_count == sizeof aq.retired / sizeof aq.retired[0])
        return lock("AQ_SDO_RETIRE_LIMIT");
    if (!aq_abort_upload(request, 0x05040000U, record)) return lock("AQ_SDO_CANCEL_TX");

    /* CANopen has no request ID. Drain around the client abort, then retain
     * the exact tuple for this boot so an arbitrarily late reply cannot match
     * a later retry. The abort is sent once and is not an object download. */
    aq.retired[aq.retired_count++] = (AqUploadKey){index, sub, o->response_node};
    const int64_t deadline = now() + 50000;
    do {
        CanFrame frame = {0};
        int64_t received_us;
        CanBackendResult rc = platform.receive_timed(&frame, &received_us);
        if (rc == CAN_BACKEND_WOULD_BLOCK) {
            if (!platform.transport_clean()) return lock("TRANSPORT");
            if (!fresh(o)) return lock("HEARTBEAT_STALE");
            if (atomic_load(&stop_requested)) return lock("SDO_TIMEOUT");
            platform.wait();
            continue;
        }
        if (rc != CAN_BACKEND_OK) return lock("SDO_RX");
        if (aq_late_upload(o, &frame)) {
            if (!record->late_response_us && frame.data[1] == (uint8_t)index &&
                frame.data[2] == (uint8_t)(index >> 8) && frame.data[3] == sub)
                record->late_response_us = received_us;
        } else {
            if (frame.id >= 0x580U && frame.id <= 0x67fU) return lock("SDO_CORRELATION");
            const char *e = aq_observe(o, &frame);
            if (e) return lock(e);
        }
    } while (now() < deadline);
    const char *e = drain(o, true);
    if (e) return e;
    if (!fresh(o)) return lock("HEARTBEAT_STALE");
    if (atomic_load(&stop_requested)) return lock("SDO_TIMEOUT");
    sdo_uncertain = false;
    return NULL;
}

/* Exact node/index/subindex/type correlation; only the route-learning read
 * may accept a reply from either of the two explicitly known addresses. */
static const char *exchange_sub_full(Observation *o, uint16_t index, uint8_t sub,
                            uint8_t width, bool write, uint32_t *value,
                            bool route_probe, bool initialization_write,
                            MotorAqRead *aq_read, bool optional_survey_read)
{
    const char *e = drain(o, true);
    if (e) return e;
    const bool terminal_disable = terminal_disable_scope &&
        o == &test.obs && test.armed &&
        !route_probe && !initialization_write && !aq_read &&
        sub == 0U && width == 2U &&
        ((index == 0x6040U && (!write || *value == 0U)) ||
         (index == 0x2613U && !write));

    if (terminal_disable_scope &&
        (!terminal_disable || o->node < 1U ||
         o->node > 126U || o->request_node != o->node ||
         o->response_node != o->node))
        return lock("TERMINAL_DISABLE_SCOPE");

    if (!terminal_disable && !fresh(o))
        return lock("HEARTBEAT_STALE");

    CanFrame request = {0};
    bool address_write = write && sub == 0 && width == 2 &&
        ((index == 0x2614 && *value == 1) ||
         (index == 0x2615 && *value >= 1 && *value <= 126));
    bool init_write = write && initialization_write &&
        ((sub == 0 && width == 2 &&
            ((index == 0x6040 && *value == 0) ||
             (index == 0x261c && *value == 0 && o->nmt == 127 && !test.armed) ||
             (index == 0x261d && (*value == 3503 || *value == 7003)) ||
             (index == 0x1017 && o->nmt == 127 && (*value == 100 || *value == 1000)))) ||
         (width == 4 &&
            ((sub == 1 && index == 0x1016 &&
                (*value == 0x007f03e8 || *value == 0x007f07d0)) ||
             (sub == 0 && index == 0x6081 && *value <= MOTOR_CANOPEN_MAX_RPM) ||
             (sub == 0 && index == 0x6083 && (*value == 100 || *value == 1000)))));
    bool gain_write = write && initialization_write && width == 2 &&
        !test.armed && (o->nmt == 5 || o->nmt == 127) &&
        ((index == 0x60f9 && sub == 1 && *value <= 10000) ||
         (index == 0x60f9 && sub == 2 && *value >= 2 && *value <= 2000) ||
         (index == 0x60fb && sub == 1 && *value >= 60 && *value <= 30000));
    /* Internal mode executor only; no generic host register downloads. */
    bool mode_write = write && o == &test.obs &&
        ((sub == 2 && index == 0x1403 && width == 1 &&
            (*value == 1 || *value == 255) && o->nmt == 127 &&
            test.status.state != MODE_RUNNING) ||
         (sub == 0 &&
        ((index == 0x6060 && width == 1 && (*value == 1 || *value == 3 || *value == 7) &&
            test.status.state != MODE_RUNNING && test.status.state != MODE_STOPPING) ||
         (index == 0x6040 && width == 2 &&
            (*value == 0 || *value == 15 || *value == 47 || *value == 79 ||
             *value == 95 || *value == 0x10f ||
             (test.status.mode == 7 && (*value == 6 || *value == 7)))) ||
         (index == 0x261c && width == 2 && *value == 0 && test.status.mode == 7 &&
             o->nmt == 127 && !test.armed && !test.m7.pending) ||
         (width == 4 && (index == 0x607a || index == 0x60ff)))));
    bool aq_write = write && aq_read && o == &aq.obs && aq.open && !aq.active &&
        aq.restore_pending && !test.heartbeat && !test.armed && !configuration.phase &&
        (index == 0x1800U || index == 0x1802U) && index == aq.status.timer_index &&
        sub == 5U && width == 2U &&
        (*value == aq.status.timer_requested || *value == aq.status.timer_before);
    bool aq_disable_write = write && aq_read && o == &aq.obs && aq.open &&
        aq.guarded_disable && !aq.active && !test.heartbeat && !test.armed &&
        !configuration.phase && !aq.restore_pending && o->nmt == 5U &&
        index == 0x6040U && sub == 0U && width == 2U && *value == 0U;
    if (aq_disable_write && atomic_load(&stop_requested)) return "AQ_STOP_REQUESTED";
    if (write && !(address_write || init_write || gain_write || mode_write || aq_write || aq_disable_write))
        return lock("WRITE_ALLOWLIST");
    /* UART task may signal a stop without taking CAN ownership. Finish any
     * in-flight transaction, but never start another motion download. */
    if (mode_write && test.status.state == MODE_RUNNING &&
        !(index == 0x6040 && *value == 0) &&
        (atomic_load(&stop_requested) || now() > test.lease))
        return "MODE_STOP_REQUESTED";
    if(sync_run.active && sync_run.arming && !sync_run.cleanup && mode_write &&
        !(index==0x6040 && *value==0) && (sync_run.peer_error || peer_check()))
        return "SYNC_PEER_FAULT";
    bool built = !write ? canopen_sdo_build_read(o->request_node, index, sub, &request) :
        width == 1 ? canopen_sdo_build_write_u8(o->request_node, index, sub,
                                              (uint8_t)*value, &request) :
        width == 2 ? canopen_sdo_build_write_u16(o->request_node, index, sub,
                                               (uint16_t)*value, &request) :
        width == 4 ? canopen_sdo_build_write_u32(o->request_node, index, sub,
                                               *value, &request) : false;
    if (!built) return lock("SDO_BUILD");
    sdo_uncertain=true; // retain on any ambiguous transaction outcome
    if (aq_read) aq_read->request_us = now();
    if (can_backend_send(&platform.can, &request) != CAN_BACKEND_OK)
        return lock("SDO_TX");
    const int64_t deadline = now() + 250000;
    while (now() < deadline) {
        e = mode_heartbeat();
        if (e) return e;
        CanFrame f = {0};
        int64_t received_us = 0;
        CanBackendResult rc = aq_read ? platform.receive_timed(&f, &received_us) :
            can_backend_receive(&platform.can, &f);
        if (rc == CAN_BACKEND_WOULD_BLOCK) { platform.wait(); continue; }
        if (rc != CAN_BACKEND_OK) return lock("SDO_RX");
        if (aq_read && aq_late_upload(o, &f)) continue;
        uint8_t reply_node = (uint8_t)(f.id & 0x7FU);
        if ((f.id & 0x780U) == 0x580U &&
            (reply_node == o->response_node ||
             (route_probe && reply_node == o->alternate_response))) {
            if (aq_read) {
                if (f.dlc != 8 || f.data[1] != (uint8_t)index ||
                    f.data[2] != (uint8_t)(index >> 8) || f.data[3] != sub)
                    return lock("SDO_CORRELATION");
                aq_read->frame = f;
                aq_read->timestamp_us = received_us;
                uint8_t cs = f.data[0];
                if (cs == 0x80U) aq_read->aborted = true;
                else if (write) {
                    if (cs != 0x60U) return lock("SDO_WIDTH_OR_TYPE");
                } else if ((cs & 0xf0U) == 0x40U && (cs & 2U)) {
                    aq_read->size_known = (cs & 1U) != 0U;
                    if (aq_read->size_known) aq_read->size = 4U - ((cs >> 2) & 3U);
                    else if (cs != 0x42U) return lock("SDO_WIDTH_OR_TYPE");
                } else if (cs == 0x40U || cs == 0x41U) {
                    /* Close the unconsumed segmented upload using a client
                     * abort. This frame does not download an object value. */
                    if (!aq_abort_upload(&request, 0x05040001U, aq_read))
                        return lock("AQ_SDO_CANCEL_TX");
                    aq_read->segmented = true;
                } else return lock("SDO_WIDTH_OR_TYPE");
                e = drain(o, true);
                if (e) return e;
                if (!fresh(o)) return lock("HEARTBEAT_STALE");
                sdo_uncertain = false;
                return NULL;
            }
            CanopenSdoResponse reply = {0};
            if (!canopen_sdo_parse_response(reply_node, &f, &reply) ||
                reply.index != index || reply.subindex != sub)
                return lock("SDO_CORRELATION");
            if (reply.type == CANOPEN_SDO_RESPONSE_ABORT)
                return lock("SDO_ABORT");
            if (write ? reply.type != CANOPEN_SDO_RESPONSE_WRITE_OK :
                (reply.type != CANOPEN_SDO_RESPONSE_READ || reply.data_size != width))
                return lock("SDO_WIDTH_OR_TYPE");
            if (!write) *value = reply.value;
            o->response_node = reply_node;
            e = drain(o, true);
            if (e) return e;
            if(!terminal_disable && !fresh(o))
                return lock("HEARTBEAT_STALE");
            sdo_uncertain=false;
            return NULL;
        }
        if (aq_read && f.id >= 0x580U && f.id <= 0x67fU) return lock("SDO_CORRELATION");
        e = aq_read ? aq_observe(o, &f) : observe(o, &f);
        if (e) return lock(e);
    }
    if (aq_read) {
        aq_read->timed_out = true;
        if (optional_survey_read)
            return aq_recover_upload_timeout(o, &request, index, sub, aq_read);
        if (!platform.transport_clean()) return lock("TRANSPORT");
        if (!fresh(o)) return lock("HEARTBEAT_STALE");
    }
    // A clean, read-only route probe may time out. No download is retried.
    if (route_probe && platform.transport_clean() && fresh(o)) {
        // Address commissioning owns this route-probe exception only.
        sdo_uncertain=false;
        return "ROUTE_NO_REPLY";
    }
    return lock("SDO_TIMEOUT");
}

static const char *exchange_sub(Observation *o, uint16_t index, uint8_t sub,
                                uint8_t width, bool write, uint32_t *value,
                                bool route_probe, bool initialization_write)
{
    return exchange_sub_full(o, index, sub, width, write, value,
                             route_probe, initialization_write, NULL, false);
}

static const char *exchange(Observation *o, uint16_t index, uint8_t width,
                            bool write, uint32_t *value, bool route_probe)
{
    return exchange_sub(o, index, 0, width, write, value, route_probe, false);
}

static const char *read_object(Observation *o, uint16_t index, uint8_t width,
                               uint32_t *value)
{
    return o->init_recovery_scope ? init_read(o,index,0,width,value) :
        exchange(o, index, width, false, value, false);
}

static const char *discover_route(Observation *o,bool diagnostic)
{
    if (!initialized) return "NOT_INITIALIZED";
    motor_service_idle();
    if(lock_reason && !(diagnostic && diagnostic_epoch && !sdo_uncertain &&
                        !test.heartbeat && !configuration.phase)) return locked_response;
    const char *e = platform.prepare_detection();
    if (e) return e;
    bus.fault = NULL;
    const int64_t deadline = now() + 3500000;
    while (now() < deadline) {
        e = drain(o, false);
        if (e) return e;
        platform.wait();
    }
    if (o->heartbeats < 3) return "HEARTBEAT_MISSING";
    if (!fresh(o)) return "HEARTBEAT_STALE";
    if ((e = peer_check())) return e;
    o->request_node = o->response_node = o->node;
    if(lock_reason && o->node!=test.obs.node) return "FAULT_NODE_CHANGED";
    return NULL;
}

static const char *discover(Observation *o)
{
    return discover_route(o,false);
}

static void aq_finish(const char *reason)
{
    /* A cancelled or failed transmission may still get a late SDO reply.
     * Do not send a timer restore or let another mode reuse that channel. */
    if (aq.hybrid_pending) {
        aq.hybrid_pending = false;
        sdo_uncertain = true;
        lock("AQ_HYBRID_SDO_UNCERTAIN");
        if (!strcmp(reason,"STOPPED")) reason = "AQ_HYBRID_STOP_PENDING";
    }
    aq.active = false;
    aq.status.ended_us = now();
    /* Half-open capture window: retain the last fault-triggering frame even
     * when a clock read has the same microsecond timestamp. */
    if (aq.hybrid_rate && aq.status.count &&
        aq.status.ended_us <= (aq.status.started_us + aq.frames[(aq.status.count-1U)%MOTOR_AQ_CAPACITY].relative_us))
        aq.status.ended_us = (aq.status.started_us + aq.frames[(aq.status.count-1U)%MOTOR_AQ_CAPACITY].relative_us) + 1;
    aq.status.reason = reason;
    if (aq.restore_pending && aq_restore_timer()) {
        /* Hybrid preserves the triggering error; timer_restore separately
         * records unverified restoration. Legacy terminal semantics remain. */
        if (!aq.hybrid_rate || !strcmp(reason,"COMPLETE") || !strcmp(reason,"STOPPED"))
            aq.status.reason = "AQ_RESTORE_FAILED";
    }
    if (aq.hybrid_rate && lock_reason) aq.open = false;
}

/* Absolute phase times avoid drift and distribute the three requests
 * across each sample period (e.g. 0, 3.333, 6.666 ms at 100 Hz). */
static int64_t aq_hybrid_release(unsigned slot)
{
    if (aq.aligned)
        return aq.aligned_anchor_us + (slot % AQ_HYBRID_SIGNALS) * AQ_ALIGNED_SPACING_US;
    return aq.status.started_us +
        (int64_t)slot * 1000000LL / (AQ_HYBRID_SIGNALS * aq.hybrid_rate);
}

static const char *aq_hybrid_reply(const CanFrame *f, int64_t received_us)
{
    if (!aq.hybrid_pending || f->id != 0x580U + aq.obs.response_node ||
        f->dlc != 8U || received_us < aq.hybrid_sent_us ||
        received_us >= aq.hybrid_reply_deadline)
        return "AQ_HYBRID_CORRELATION";
    unsigned index = hybrid_objects[(aq.hybrid_next - 1U) % AQ_HYBRID_SIGNALS];
    if (f->data[1] != (uint8_t)index || f->data[2] != (uint8_t)(index >> 8) ||
        f->data[3] != 0U)
        return "AQ_HYBRID_CORRELATION";
    if (f->data[0] == 0x80U) return "AQ_HYBRID_SDO_ABORT";
    if (f->data[0] != 0x4bU) return "AQ_HYBRID_SDO_WIDTH";
    aq.hybrid_pending = false;
    sdo_uncertain = false;
    return NULL;
}

static void aq_hybrid_tick(bool drained)
{
    int64_t t = now();
    if (aq.hybrid_pending) {
        if (t >= aq.hybrid_reply_deadline) {
            lock("AQ_HYBRID_SDO_TIMEOUT");
            aq_finish("AQ_HYBRID_SDO_TIMEOUT");
        }
        return;
    }
    if (aq.aligned && aq.hybrid_next == aq.aligned_anchors * AQ_HYBRID_SIGNALS) {
        /* Wait for the next actual PDO; never synthesize a missing anchor. */
        int64_t period = 1000000LL / aq.hybrid_rate;
        int64_t limit = aq.aligned_anchors ? aq.aligned_anchor_us + period + AQ_ALIGNED_PERIOD_MARGIN_US :
                                            aq.status.started_us + 2 * period;
        if (t >= limit) aq_finish("AQ_ALIGN_PDO_TIMEOUT");
        return;
    }
    int64_t release = aq_hybrid_release(aq.hybrid_next);
    if (release >= aq.deadline || t < release) return;
    int64_t end = aq.aligned ? release + AQ_ALIGNED_SPACING_US :
                              aq_hybrid_release(aq.hybrid_next + 1U);
    if (end > aq.deadline) end = aq.deadline;
    /* No catch-up burst, no new request while unprocessed RX is queued. */
    if (t >= end - AQ_HYBRID_MIN_REPLY_US) {
        aq_finish("AQ_HYBRID_RELEASE_MISSED");
        return;
    }
    if (!drained || atomic_load(&stop_requested)) return;
    CanFrame request = {0};
    if (!canopen_sdo_build_read(aq.obs.request_node,
            hybrid_objects[aq.hybrid_next % AQ_HYBRID_SIGNALS],0U,&request)) {
        lock("SDO_BUILD");
        aq_finish("SDO_BUILD");
        return;
    }
    aq.hybrid_pending = true;
    aq.hybrid_sent_us = now();
    aq.hybrid_reply_deadline = end;
    ++aq.hybrid_next;
    sdo_uncertain = true;
    int64_t tx_done = 0;
    /* Hardware-confirmed send with a deadline, never the default long timeout.
     * RX remains timestamped by the backend while sending. */
    int64_t tx_deadline = end - AQ_HYBRID_MIN_REPLY_US;
    /* Tiva timed sends have a 2 ms maximum horizon. Reserve margin. */
    if (tx_deadline > aq.hybrid_sent_us + 1800LL)
        tx_deadline = aq.hybrid_sent_us + 1800LL;
    if (platform.send_deadline(&request,tx_deadline,&tx_done)
            != CAN_BACKEND_OK) {
        lock("AQ_HYBRID_SDO_TX");
        aq_finish("AQ_HYBRID_SDO_TX");
    }
}

static void aq_window_complete(void)
{
    if (aq.aligned) {
        /* Normally the last correlated PWM reply finishes the run earlier. */
        aq_finish("AQ_ALIGN_WINDOW_TIMEOUT");
        return;
    }
    if (aq.hybrid_rate && (aq.hybrid_pending ||
        aq_hybrid_release(aq.hybrid_next) < aq.deadline)) {
        if (aq.hybrid_pending) lock("AQ_HYBRID_SDO_TIMEOUT");
        aq_finish(aq.hybrid_pending ? "AQ_HYBRID_SDO_TIMEOUT" : "AQ_HYBRID_RELEASE_MISSED");
    } else {
        aq_finish("COMPLETE");
        aq.status.ended_us = aq.deadline;
    }
}

static bool aq_store_frame(const CanFrame *f, int64_t timestamp)
{
    if (aq.status.count - aq.stream_read >= MOTOR_AQ_CAPACITY ||
        (aq.stream && aq.status.count >= MOTOR_AQ_STREAM_MAX_FRAMES)) {
        ++aq.status.dropped;
        return false;
    }
    if (timestamp < aq.status.started_us ||
        (uint64_t)timestamp - (uint64_t)aq.status.started_us > UINT32_MAX) {
        ++aq.status.dropped;
        return false;
    }
    unsigned i = aq.status.count++ % MOTOR_AQ_CAPACITY;
    if (aq.stream && aq.status.count-aq.stream_read > aq.stream_peak)
        aq.stream_peak=aq.status.count-aq.stream_read;
    aq.frames[i].relative_us = (uint32_t)((uint64_t)timestamp - (uint64_t)aq.status.started_us);
    aq.frames[i].frame = *f;
    return true;
}

static void aq_poll(void)
{
    if (aq.active && atomic_load(&stop_requested)) aq_finish("STOPPED");
    if (aq.active && aq.stream && now() >= aq.stream_lease)
        aq_finish("AQ_STREAM_HOST_TIMEOUT");
    if (!aq.open) return;
    bool drained = false;
    for (unsigned i = 0; i < 16U; ++i) {
        CanFrame f = {0};
        int64_t received_us;
        CanBackendResult rc = platform.receive_timed(&f, &received_us);
        if (rc == CAN_BACKEND_WOULD_BLOCK) {
            drained = true;
            if (aq.active && now() >= aq.deadline && fresh(&aq.obs) &&
                platform.transport_clean()) aq_window_complete();
            break;
        }
        const char *e = rc == CAN_BACKEND_OK ? aq_observe(&aq.obs, &f) : "AQ_RX_BACKEND";
        bool hybrid_pwm_nonzero = false;
        if (rc == CAN_BACKEND_OK && f.id >= 0x580U && f.id <= 0x67fU) {
            if (aq_late_upload(&aq.obs, &f)) continue;
            if (aq.active && aq.hybrid_rate && aq.hybrid_pending) {
                e = aq_hybrid_reply(&f,received_us);
                hybrid_pwm_nonzero = !e && f.data[1] == 0x13U && f.data[2] == 0x26U &&
                    (f.data[4] || f.data[5]);
            } else {
                sdo_uncertain = true;
                e = "UNSOLICITED_SDO";
            }
        }
        if (e) {
            if (aq.active && aq.hybrid_rate &&
                (!strcmp(e,"AQ_HYBRID_SDO_ABORT") || !strcmp(e,"AQ_HYBRID_SDO_WIDTH")) &&
                (aq.stream ? received_us >= aq.status.started_us && received_us < aq.deadline :
                             aq.status.count < MOTOR_AQ_CAPACITY))
                (void)aq_store_frame(&f,received_us);
            lock(e);
            if (aq.active) aq_finish(e);
            aq.open = false;
            return;
        }
        if (aq.active && received_us >= aq.deadline && fresh(&aq.obs) &&
            platform.transport_clean()) {
            aq_window_complete();
        }
        if (peer_frame(&f)) continue; /* supervised, not part of this recording */
        if (!aq.active || received_us < aq.status.started_us ||
            received_us >= aq.deadline) continue;
        if (!aq_store_frame(&f,received_us)) {
            aq_finish("BUFFER_FULL");
            return;
        }
        if (hybrid_pwm_nonzero) {
            lock("AQ_HYBRID_PWM_NONZERO");
            aq_finish("AQ_HYBRID_PWM_NONZERO");
            return;
        }
        if (aq.aligned && f.id == 0x380U + aq.obs.node) {
            int64_t period = 1000000LL / aq.hybrid_rate;
            int64_t delta = received_us - aq.aligned_anchor_us;
            /* No overlap, duplicates, unexpected widths or silent skipped PDOs. */
            if (f.dlc != 8U || aq.hybrid_pending ||
                aq.hybrid_next != aq.aligned_anchors * AQ_HYBRID_SIGNALS ||
                aq.aligned_anchors >= aq.aligned_target ||
                (!aq.aligned_anchors && received_us - aq.status.started_us >= 2*period) ||
                (aq.aligned_anchors && (delta < period-AQ_ALIGNED_PERIOD_MARGIN_US ||
                                       delta > period+AQ_ALIGNED_PERIOD_MARGIN_US))) {
                aq_finish("AQ_ALIGN_PDO_SEQUENCE");
                return;
            }
            aq.aligned_anchor_us = received_us;
            ++aq.aligned_anchors;
        }
        if (aq.aligned && !aq.hybrid_pending &&
            aq.aligned_anchors == aq.aligned_target &&
            aq.hybrid_next == aq.aligned_target * AQ_HYBRID_SIGNALS &&
            fresh(&aq.obs) && platform.transport_clean()) {
            aq_finish("COMPLETE");
            return;
        }
    }
    if (aq.active && peer_check()) {
        aq_finish(peer_check());
        return;
    }
    if (aq.active && (!fresh(&aq.obs) || !platform.transport_clean())) {
        const char *e = fresh(&aq.obs) ? "AQ_TRANSPORT" : "HEARTBEAT_STALE";
        lock(e);
        aq_finish(e);
        aq.open = false;
    }
    if (aq.active && aq.hybrid_rate) aq_hybrid_tick(drained);
}

bool motor_service_aq_enable(MotorAqStoredFrame *frames, unsigned capacity)
{
    if (!initialized || !platform.receive_timed || aq.frames || !frames ||
        capacity != MOTOR_AQ_CAPACITY) return false;
    aq.frames = frames;
    return true;
}

const char *motor_service_aq_open(uint8_t node)
{
    if (!aq.frames) return "AQ_UNSUPPORTED";
    if (lock_reason) return locked_response;
    if (!node || node > 126) return "AQ_NODE";
    if (test.heartbeat || test.armed || configuration.phase || test.m7_configured ||
        test.m7.pending || test.status.state != MODE_OFF || m7_passive.active || aq.active)
        return "AQ_IDLE_REQUIRED";
    aq.open = false;
    aq.obs = (Observation){0};
    aq.stream = false;
    aq.stream_read = aq.stream_peak = 0U;
    aq.status = (MotorAqStatus){.reason="IDLE"};
    const char *e = discover_route(&aq.obs, false);
    if (e) return e;
    if (aq.obs.node != node) return "AQ_NODE_MISMATCH";
    aq.open = true;
    atomic_store(&stop_requested, false);
    return NULL;
}

void motor_service_aq_close(void)
{
    if (aq.active) aq_finish("STOPPED");
    aq.open = false;
}

static const char *aq_read_object(uint16_t index, uint8_t sub, MotorAqRead *result,
                                  bool optional_survey_read)
{
    if (!result) return "AQ_OBJECT";
    *result = (MotorAqRead){0};
    if (lock_reason) return locked_response;
    if (!aq.open || aq.active) return "AQ_READ_STATE";
    /* Inputs are read-only and bounded to the qualification object list. */
    bool allowed = (sub == 0 && (index == 0x1000U || index == 0x1008U ||
        index == 0x1009U || index == 0x100aU || index == 0x1017U ||
        index == 0x260aU || index == 0x260bU || index == 0x260eU ||
        index == 0x2612U || index == 0x2613U || index == 0x6040U ||
        index == 0x6041U || index == 0x6064U || index == 0x606cU ||
        index == 0x6078U || index == 0x6079U || index == 0x6081U || index == 0x6083U)) ||
        (index == 0x1018U && sub <= 4U) || (index == 0x1016U && sub <= 8U) ||
        ((index == 0x60f9U || index == 0x60fbU) && sub <= 2U) ||
        (index >= 0x1800U && index <= 0x1803U && (sub <= 3U || sub == 5U)) ||
        (index >= 0x1a00U && index <= 0x1a03U && sub <= 64U);
    if (!allowed) return "AQ_OBJECT";
    if (aq_retired(aq.obs.response_node, index, sub)) {
        if (!optional_survey_read) return "AQ_SDO_RETIRED";
        result->retired = true;
        return NULL;
    }
    uint32_t value = 0;
    return exchange_sub_full(&aq.obs,index,sub,0,false,&value,false,false,result,optional_survey_read);
}

const char *motor_service_aq_read(uint16_t index, uint8_t sub, MotorAqRead *result)
{
    return aq_read_object(index,sub,result,aq_optional_survey_read(index,sub));
}

/* Standstill Capture is a measurement, not motor settling authorization.
 * Preserve its original near-zero measurement criterion. */
static bool aq_idle_velocity(uint32_t v) { return v==0 || v==1 || v==0xffff; }

static bool aq_verified(const MotorAqPreparation *step)
{
    uint32_t raw = step->actual;
    switch (step->rule) {
    case AQ_CHECK_EQUAL: return (raw & step->mask) == step->expected;
    case AQ_CHECK_DISABLED_STATUS: return motor_lifecycle_disabled_status(raw);
    case AQ_CHECK_IDLE_VELOCITY:
        /* Use the standstill acquisition tolerance without aliasing a four-byte
         * 0x0000ffff to the two-byte representation of -1. */
        if (step->response.size == 4U) {
            if (raw == UINT32_MAX) raw = UINT16_MAX;
            else if (raw == UINT16_MAX) return false;
        }
        return aq_idle_velocity(raw);
    case AQ_CHECK_MAXIMUM: return raw <= step->expected;
    default: return true;
    }
}

static const char *aq_check_read(MotorAqPreparation step, const char *width_error,
                                const char *value_error, uint32_t *value)
{
    aq_note_preparation(&step,false);
    uint32_t unused = 0;
    /* Only the shared lifecycle snapshot invokes this internal read path.
     * Discovery retains its original object allowlist. */
    const char *e = aq.guarded_disable ?
        exchange_sub_full(&aq.obs,step.index,step.sub,0,false,&unused,false,false,&step.response,false) :
        aq_read_object(step.index,step.sub,&step.response,false);
    const MotorAqRead *r = &step.response;
    if (r->size_known) {
        step.actual_valid = true;
        for (unsigned i=0; i < r->size; ++i)
            step.actual |= (uint32_t)r->frame.data[i+4U] << (8U*i);
    }
    if (value) *value = step.actual_valid ? step.actual : UINT32_MAX;
    bool width_ok = r->size_known && (step.rule == AQ_CHECK_IDLE_VELOCITY ?
        (r->size == 2U || r->size == 4U) : r->size == step.width);
    if (!e) {
        if (r->aborted) e = "SDO_ABORT";
        else if (!width_ok) e = width_error;
        else if (!aq_verified(&step)) e = value_error;
    }
    step.error = e;
    aq_note_preparation(&step,true);
    return e;
}

static const char *aq_timer_read(uint16_t index, uint8_t sub, uint8_t width,
                                MotorAqRule rule, uint32_t mask, uint32_t expected,
                                const char *check, const char *error, uint32_t *value)
{
    MotorAqPreparation step = {
        .index=index,.sub=sub,.width=width,.rule=rule,.mask=mask,.expected=expected,.check=check
    };
    return aq_check_read(step,"AQ_OBJECT_WIDTH",error,value);
}

static const char *aq_write_preparation(uint16_t index, uint8_t sub, uint16_t value,
                                        const char *check, const char *abort_error)
{
    MotorAqPreparation step = {
        .index=index,.sub=sub,.width=2U,.rule=AQ_CHECK_WRITE,.expected=value,.check=check,
    };
    aq_note_preparation(&step,false);
    uint32_t data = value;
    const char *e = exchange_sub_full(&aq.obs,index,sub,2U,true,&data,false,false,&step.response,false);
    step.error = e ? e : step.response.aborted ? abort_error : NULL;
    aq_note_preparation(&step,true);
    return step.error;
}

static const char *aq_write_timer(uint16_t index, uint16_t value, const char *check)
{
    return aq_write_preparation(index,5U,value,check,"AQ_TIMER_ABORT");
}

static const char *aq_disable_read(void *context, uint16_t index, uint8_t sub,
                                   uint8_t width, uint32_t *value)
{
    (void)context;
    if (atomic_load(&stop_requested)) return "AQ_STOP_REQUESTED";
    MotorAqPreparation step = {
        .index=index,.sub=sub,.width=width,.rule=AQ_CHECK_READ,.check="DISABLE_LIFECYCLE_READ",
    };
    return aq_check_read(step,"AQ_OBJECT_WIDTH",NULL,value);
}

static const char *aq_disable_command(void *context)
{
    (void)context;
    if (atomic_load(&stop_requested)) return "AQ_STOP_REQUESTED";
    return aq_write_preparation(0x6040U,0U,0U,"GUARDED_DISABLE_WRITE","AQ_DISABLE_ABORT");
}

const char *motor_service_aq_guarded_disable(bool torque_inhibited, bool disable_authorized)
{
    if (!torque_inhibited) return "AQ_INHIBITION_REQUIRED";
    if (!disable_authorized) return "AQ_DISABLE_AUTH_REQUIRED";
    if (!aq.open || aq.active || aq.restore_pending || test.heartbeat || test.armed ||
        configuration.phase || lock_reason || sdo_uncertain) return "AQ_DISABLE_STATE";
    if (aq.obs.nmt != 5U) return "AQ_OPERATIONAL_REQUIRED";

    MotorInitIo io = {
        .context=&aq.obs,.read=aq_disable_read,.disable=aq_disable_command,
        .pause=init_pause,.nmt=init_nmt,
    };
    MotorInitReport observed;
    aq.status = (MotorAqStatus){.reason="PREPARING_DISABLE",.timer_readback=UINT16_MAX};
    aq.guarded_disable = aq.preparing = true;
    const char *e = motor_initialization_guarded_disable(&io,aq.obs.node,&observed);
    aq.guarded_disable = aq.preparing = false;
    if (!e && atomic_load(&stop_requested)) e = "AQ_STOP_REQUESTED";
    if (e && !strcmp(e,"INIT_DISABLE_READBACK")) {
        if (observed.cw) e = "AQ_POST_DISABLE_CONTROLWORD";
        else if (!motor_lifecycle_disabled_status(observed.sw)) e = "AQ_POST_DISABLE_STATUSWORD";
        else if (observed.pwm) e = "AQ_POST_DISABLE_PWM";
        else if (observed.alarm) e = "AQ_POST_DISABLE_ALARM";
        else if (!aq_idle_velocity(observed.velocity)) e = "AQ_NOT_STATIONARY";
    }
    aq.status.reason = e ? e : "DISABLE_VERIFIED";
    return e && observed.disable_writes ? lock(e) : e;
}

static const char *aq_restore_timer(void)
{
    uint32_t actual = 0;
    const char *e = NULL;
    if (!aq.open || lock_reason || sdo_uncertain || !fresh(&aq.obs) ||
        !platform.transport_clean()) e = "AQ_RESTORE_TRANSPORT";
    /* Read first so a rejected configuration requires no redundant write. */
    if (!e) e = aq_timer_read(aq.status.timer_index,5U,2U,AQ_CHECK_READ,0,0,
                             "TIMER_RESTORE_READ",NULL,&actual);
    if (!e && actual != aq.status.timer_before) {
        e = aq_write_timer(aq.status.timer_index,aq.status.timer_before,"TIMER_RESTORE_WRITE");
        if (!e) e = aq_timer_read(aq.status.timer_index,5U,2U,AQ_CHECK_EQUAL,UINT16_MAX,
            aq.status.timer_before,"TIMER_RESTORE_READBACK","AQ_RESTORE_READBACK",NULL);
    }
    aq.restore_pending = false;
    aq.status.timer_restore = e ? e : "VERIFIED";
    if (e) {
        aq.open = false;
        return lock("AQ_RESTORE_FAILED");
    }
    return NULL;
}

static const char *aq_prepare_capture(unsigned rate, unsigned duration_ms, unsigned planned_fps,
                                     unsigned timer_slot, unsigned timer_ms)
{
    if (!aq.open || lock_reason) return "AQ_START_STATE";
    if (rate != 10U && rate != 50U && rate != 100U && rate != 200U && rate != 500U)
        return "AQ_RATE";
    if (duration_ms < 2000U / rate || duration_ms > (aq.stream ? MOTOR_AQ_STREAM_MAX_MS : 2000U)) return "AQ_DURATION";
    if (planned_fps < rate || planned_fps > 2200U ||
        (aq.stream ? planned_fps > MOTOR_AQ_STREAM_MAX_FPS :
          (planned_fps * duration_ms + 999U) / 1000U + 8U > MOTOR_AQ_CAPACITY))
        return "AQ_CAPACITY";
    if (aq.obs.nmt != 5U) return "AQ_OPERATIONAL_REQUIRED";
    if ((timer_slot && timer_slot != 1U && timer_slot != 3U) ||
        (timer_slot ? (timer_ms < 1U || timer_ms > 1000U) : timer_ms != 0U))
        return "AQ_TIMER_PROFILE";
    if (timer_slot && (1000U + timer_ms - 1U) / timer_ms > planned_fps)
        return "AQ_CAPACITY";

    /* Read-only checks. An INIT cold-entry signature does not satisfy them. */
    const MotorAqPreparation guards[] = {
        {.index=0x6040,.width=2,.mask=UINT16_MAX,.check="CONTROLWORD_ZERO"},
        {.index=0x6041,.width=2,.mask=UINT16_MAX,.expected=0x0414,.alternate=0x0434,
         .rule=AQ_CHECK_DISABLED_STATUS,.check="DISABLED_STATUSWORD"},
        {.index=0x2613,.width=2,.mask=UINT16_MAX,.check="PWM_ZERO"},
        {.index=0x260e,.width=2,.mask=UINT16_MAX,.check="ALARM_ZERO"},
    };
    const char *e;
    for (unsigned i = 0; i < sizeof guards / sizeof guards[0]; ++i) {
        if (atomic_load(&stop_requested)) return "AQ_STOP_REQUESTED";
        e = aq_check_read(guards[i],"AQ_DISABLE_WIDTH","AQ_DISABLE_READBACK",NULL);
        if (e) return e;
    }
    if (atomic_load(&stop_requested)) return "AQ_STOP_REQUESTED";
    MotorAqPreparation velocity = {
        .index=0x606cU,.rule=AQ_CHECK_IDLE_VELOCITY,.check="STATIONARY_VELOCITY",
    };
    e = aq_check_read(velocity,"AQ_VELOCITY_WIDTH","AQ_NOT_STATIONARY",NULL);
    if (e) return e;
    if (atomic_load(&stop_requested)) return "AQ_STOP_REQUESTED";
    if (timer_slot) {
        uint16_t index = (uint16_t)(0x1800U + timer_slot - 1U);
        uint32_t expected_cob = 0x180U + 0x100U*(timer_slot-1U) + aq.obs.node;
        uint32_t original, actual;
        if ((e=aq_timer_read(index,1U,4U,AQ_CHECK_EQUAL,~0x40000000U,expected_cob,
                            "TIMER_COB_ID","AQ_TIMER_UNVERIFIED",NULL)) ||
            (e=aq_timer_read(index,2U,1U,AQ_CHECK_EQUAL,UINT8_MAX,255U,
                            "TIMER_TRANSMISSION_TYPE","AQ_TIMER_UNVERIFIED",NULL)) ||
            (e=aq_timer_read(index,5U,2U,AQ_CHECK_MAXIMUM,0,1000U,
                            "TIMER_ORIGINAL_RANGE","AQ_TIMER_UNVERIFIED",&original))) return e;
        if (atomic_load(&stop_requested)) return "AQ_STOP_REQUESTED";
        aq.status.timer_index = index;
        aq.status.timer_before = (uint16_t)original;
        aq.status.timer_requested = (uint16_t)timer_ms;
        aq.restore_pending = true;
        e = aq_write_timer(index,(uint16_t)timer_ms,"TIMER_WRITE");
        if (!e) {
            e = aq_timer_read(index,5U,2U,AQ_CHECK_EQUAL,UINT16_MAX,timer_ms,
                              "TIMER_READBACK","AQ_TIMER_READBACK",&actual);
            if (actual <= UINT16_MAX) aq.status.timer_readback = (uint16_t)actual;
        }
        if (!e && atomic_load(&stop_requested)) e = "AQ_STOP_REQUESTED";
        if (e) return aq_restore_timer() ? "AQ_RESTORE_FAILED" : e;
    }
    return NULL;
}

static const char *aq_start(unsigned rate, unsigned duration_ms, unsigned planned_fps,
                            unsigned timer_slot, unsigned timer_ms, bool hybrid, bool stream, bool aligned)
{
    if (aq.active) return "AQ_START_STATE";
    if (aq.stream && aq.stream_read != aq.status.count) return "AQ_STREAM_UNDRAINED";
    aq.stream = stream;
    aq.aligned = aligned;
    aq.aligned_anchors = aq.aligned_target = 0U;
    aq.aligned_anchor_us = 0;
    aq.stream_read = aq.stream_peak = 0U;
    aq.hybrid_rate = aq.hybrid_next = 0U;
    aq.hybrid_pending = false;
    aq.status = (MotorAqStatus){.reason="PREPARING",.timer_readback=UINT16_MAX};
    if (hybrid) {
        const char *error = NULL;
        if (!platform.send_deadline) error = "AQ_HYBRID_UNSUPPORTED";
        else if (rate != 10U && rate != 50U && rate != 100U) error = "AQ_HYBRID_RATE";
        else if (duration_ms > (stream ? MOTOR_AQ_STREAM_MAX_MS : 2000U) || duration_ms % (1000U / rate))
            error = "AQ_HYBRID_DURATION";
        else if (aligned && (!stream || duration_ms > MOTOR_AQ_STREAM_MAX_MS - 2000U/rate))
            error = "AQ_ALIGN_DURATION";
        else if (planned_fps < 4U * rate) error = "AQ_CAPACITY";
        else if (stream && (timer_slot != 3U || timer_ms != 1000U/rate))
            error = "AQ_STREAM_TIMER";
        else if (sdo_uncertain || !aq.open || lock_reason) error = "AQ_START_STATE";
        for (unsigned i=0; !error && i<AQ_HYBRID_SIGNALS; ++i)
            if (aq_retired(aq.obs.response_node,hybrid_objects[i],0))
                error = "AQ_SDO_RETIRED";
        if (error) { aq.status.reason = error; return error; }
    }
    aq.preparing = true;
    const char *e = NULL;
    /* Re-read exact TPDO3 mapping before any timer mutation. No remapping. */
    if (aligned) {
        if (duration_ms < 2000U/rate) e = "AQ_DURATION";
        if (!e && atomic_load(&stop_requested)) e = "AQ_STOP_REQUESTED";
        if (!e) e = aq_timer_read(0x1a02U,0U,1U,AQ_CHECK_EQUAL,UINT8_MAX,2U,
                                  "ALIGN_MAP_COUNT","AQ_ALIGN_MAPPING",NULL);
        if (!e && atomic_load(&stop_requested)) e = "AQ_STOP_REQUESTED";
        if (!e) e = aq_timer_read(0x1a02U,1U,4U,AQ_CHECK_EQUAL,UINT32_MAX,0x60640020U,
                                  "ALIGN_MAP_POSITION","AQ_ALIGN_MAPPING",NULL);
        if (!e && atomic_load(&stop_requested)) e = "AQ_STOP_REQUESTED";
        if (!e) e = aq_timer_read(0x1a02U,2U,4U,AQ_CHECK_EQUAL,UINT32_MAX,0x606c0020U,
                                  "ALIGN_MAP_VELOCITY","AQ_ALIGN_MAPPING",NULL);
    }
    if (!e) e = aq_prepare_capture(rate,duration_ms,planned_fps,timer_slot,timer_ms);
    aq.preparing = false;
    if (e) {
        aq.status.reason = e;
        return e;
    }
    aq.status.started_us = now();
    aq.status.reason = "CAPTURING";
    aq.deadline = aq.status.started_us + 1000LL * duration_ms;
    if (aligned) {
        aq.aligned_target = duration_ms * rate / 1000U;
        /* Bound startup and the final group by two additional periods; wire cap unchanged. */
        aq.deadline += 2000000LL / rate;
    }
    aq.hybrid_rate = hybrid ? rate : 0U;
    aq.stream_lease = aq.status.started_us + 1000000LL;
    aq.active = true;
    return NULL;
}

const char *motor_service_aq_start(unsigned rate, unsigned duration_ms, unsigned planned_fps,
                                   unsigned timer_slot, unsigned timer_ms)
{
    return aq_start(rate,duration_ms,planned_fps,timer_slot,timer_ms,false,false,false);
}

const char *motor_service_aq_start_hybrid(unsigned rate, unsigned duration_ms, unsigned planned_fps,
                                         unsigned timer_slot, unsigned timer_ms)
{
    return aq_start(rate,duration_ms,planned_fps,timer_slot,timer_ms,true,false,false);
}

const char *motor_service_aq_start_stream(unsigned rate, unsigned duration_ms, unsigned planned_fps,
                                         unsigned timer_slot, unsigned timer_ms)
{
    return aq_start(rate,duration_ms,planned_fps,timer_slot,timer_ms,true,true,false);
}

const char *motor_service_aq_start_aligned(unsigned rate, unsigned duration_ms, unsigned planned_fps,
                                          unsigned timer_slot, unsigned timer_ms)
{
    return aq_start(rate,duration_ms,planned_fps,timer_slot,timer_ms,true,true,true);
}

bool motor_service_aq_stream_keepalive(void)
{
    if (!aq.stream) return false;
    if (aq.active && now() < aq.stream_lease) aq.stream_lease = now()+1000000LL;
    return true;
}

unsigned motor_service_aq_stream_cursor(void) { return aq.stream_read; }
unsigned motor_service_aq_stream_peak(void) { return aq.stream_peak; }

unsigned motor_service_aq_stream_peek(MotorAqFrame *out, unsigned limit)
{
    if (!aq.stream || !out || limit > MOTOR_AQ_STREAM_BATCH) return 0U;
    unsigned available = aq.status.count-aq.stream_read;
    if (aq.active && available < limit) return 0U; /* full batches on wire */
    if (available > limit) available = limit;
    for (unsigned i=0; i<available; ++i) {
        const MotorAqStoredFrame *stored =
            &aq.frames[(aq.stream_read+i)%MOTOR_AQ_CAPACITY];
        out[i].timestamp_us = aq.status.started_us + stored->relative_us;
        out[i].frame = stored->frame;
    }
    return available;
}

bool motor_service_aq_stream_consume(unsigned count)
{
    if (!aq.stream || !count || count > MOTOR_AQ_STREAM_BATCH ||
        count > aq.status.count-aq.stream_read) return false;
    aq.stream_read += count;
    return true;
}

bool motor_service_aq_active(void)
{
    return aq.active;
}

MotorAqStatus motor_service_aq_status(void)
{
    MotorAqStatus result = aq.status;
    if (!result.reason) result.reason = "IDLE";
    return result;
}

bool motor_service_aq_frame(unsigned seq, int64_t *timestamp_us, CanFrame *frame)
{
    if (aq.stream || aq.active || seq >= aq.status.count || !timestamp_us || !frame) return false;
    *timestamp_us = aq.status.started_us + aq.frames[seq].relative_us;
    *frame = aq.frames[seq].frame;
    return true;
}

static const char *snapshot(Observation *o, MotorDetection *result)
{
    uint32_t id = 0, cw = 0, sw = 0, mode = 0, flag = 0;
    const char *e;
    if ((e = read_object(o, 0x2615, 2, &id)) ||
        (e = read_object(o, 0x6040, 2, &cw)) ||
        (e = read_object(o, 0x6041, 2, &sw)) ||
        (e = read_object(o, 0x6060, 1, &mode)) ||
        (e = read_object(o, 0x2614, 2, &flag))) return e;
    if (id < 1 || id > 126 || flag > 2) return lock("CONFIG_READBACK");
    *result = (MotorDetection){.node=o->node, .nmt=o->nmt,
        .configured_node=(uint16_t)id, .controlword=(uint16_t)cw,
        .statusword=(uint16_t)sw, .mode=(uint8_t)mode,
        .save_flag=(uint8_t)flag, .phase=configuration.phase};
    return NULL;
}

static const char *pending_route(Observation *o)
{
    if (configuration.continuity_lost || o->node != configuration.active ||
        o->nmt != 5) return "APPLIED_ADDRESS_CONTINUITY_LOST";
    o->request_node = configuration.request_node;
    o->response_node = configuration.response_node;
    return NULL;
}

const char *motor_service_bus_scan(MotorBusNode *nodes, unsigned *count)
{
    if (!nodes || !count) return "INTERNAL";
    *count = 0;
    if (!initialized) return "NOT_INITIALIZED";
    if (test.heartbeat || test.armed || aq.active) return "BUS_SCAN_IDLE_REQUIRED";
    if (configuration.phase) return "CONFIGURATION_PENDING";
    motor_service_idle();
    memset(&bus, 0, sizeof bus);
    const char *e = platform.prepare_detection();
    if (e) return e;
    const int64_t deadline = now() + 3500000;
    while (now() < deadline) {
        CanFrame f = {0};
        CanBackendResult rc = can_backend_receive(&platform.can, &f);
        if (rc == CAN_BACKEND_WOULD_BLOCK) {
            if (!platform.transport_clean()) return "TRANSPORT";
            platform.wait();
            continue;
        }
        if (rc != CAN_BACKEND_OK) return lock("RX_BACKEND");
        if (f.id >= 0x580U && f.id <= 0x67FU) {
            sdo_uncertain = true;
            return lock("UNSOLICITED_SDO");
        }
        uint8_t node = (uint8_t)(f.id & 0x7FU);
        if (node < 1 || node > 126) return "UNEXPECTED_FRAME";
        unsigned i = 0;
        while (i < bus.count && bus.nodes[i].node != node) ++i;
        if (i == MOTOR_BUS_MAX_NODES) return "BUS_TOO_MANY_NODES";
        if (i == bus.count) { bus.nodes[i].node = node; ++bus.count; }
        if ((f.id & 0x780U) != 0x700U) continue;
        if (f.dlc != 1 || (f.data[0] != 4 && f.data[0] != 5 && f.data[0] != 127))
            return "HEARTBEAT_STATE";
        int64_t t = now(), gap = t - bus.nodes[i].last;
        if (bus.nodes[i].heartbeats++) {
            if (!bus.nodes[i].min_gap || gap < bus.nodes[i].min_gap) bus.nodes[i].min_gap = gap;
            if (gap > bus.nodes[i].max_gap) bus.nodes[i].max_gap = gap;
        }
        bus.nodes[i].last = t;
        bus.nodes[i].nmt = f.data[0];
    }
    if (!bus.count) return "HEARTBEAT_MISSING";
    for (unsigned i = 0; i < bus.count; ++i) {
        if (bus.nodes[i].heartbeats < 3) return "HEARTBEAT_MISSING";
        /* Two motors with one number send two interleaved heartbeats. Beats
         * exactly half a period apart cannot be told from a faster motor. */
        if (bus.nodes[i].max_gap * 2 > bus.nodes[i].min_gap * 3) return "NODE_CONFLICT";
    }
    for (unsigned i = 0; i < bus.count; ++i)
        nodes[i] = (MotorBusNode){bus.nodes[i].node, bus.nodes[i].nmt};
    *count = bus.count;
    return NULL;
}

const char *motor_service_select_node(uint8_t node)
{
    if (test.heartbeat || test.armed || aq.active) return "BUS_SCAN_IDLE_REQUIRED";
    unsigned i = 0;
    while (i < bus.count && bus.nodes[i].node != node) ++i;
    if (i == bus.count) return "BUS_SCAN_FIRST";
    /* A single motor keeps the original single-motor rules. */
    staged_profile.count=0;
    staged_profile.total_ms=0;
    staged_profile.node=0;
    staged_profile.max_rpm=0;
    bus.selected = bus.count > 1 ? node : 0;
    bus.fault = NULL;
    return NULL;
}

const char *motor_service_detect(MotorDetection *result)
{
    if (!result) return "INTERNAL";
    Observation o = {0};
    const char *e = discover_route(&o,true);
    if (e) return e;
    if (configuration.phase == 1 && (e = pending_route(&o))) return e;
    if (configuration.phase == 2) {
        if (!configuration.interruption_seen) return "REPOWER_REQUIRED";
        if (o.node != configuration.target) return "NEW_NODE_NOT_ACTIVE";
    }
    open_isolated_recovery(&o,10000000LL);
    e=snapshot(&o,result);
    close_isolated_recovery(&o,e);
    if(e) return e;
    if (configuration.phase == 1) {
        if (result->configured_node != configuration.target)
            return lock("ADDRESS_READBACK");
        configuration.last_heartbeat = o.last_heartbeat;
    } else if (result->configured_node != o.node) return "NODE_MISMATCH";
    if (configuration.phase == 2) {
        configuration.phase = 0;
        result->phase = 3;
    }
    return NULL;
}

/* Accept only the old/new identifiers during the single address download
 * transition. No retry of the download, even if its ACK is lost. */
static const char *change_address(Observation *o, uint8_t target)
{
    const char *e = drain(o, true);
    if (e) return e;
    if (!fresh(o)) return "HEARTBEAT_STALE";
    const uint8_t old = o->node;
    CanFrame request = {0};
    if (!canopen_sdo_build_write_u16(old, 0x2615, 0, target, &request))
        return lock("SDO_BUILD");
    if (can_backend_send(&platform.can, &request) != CAN_BACKEND_OK)
        return lock("ADDRESS_TX");
    Observation old_obs = {0}, new_obs = {0};
    bool ack = false;
    const int64_t deadline = now() + 2500000;
    while (now() < deadline) {
        if (!platform.transport_clean()) return lock("ADDRESS_TRANSPORT");
        CanFrame f = {0};
        CanBackendResult rc = can_backend_receive(&platform.can, &f);
        if (rc == CAN_BACKEND_WOULD_BLOCK) { platform.wait(); continue; }
        if (rc != CAN_BACKEND_OK) return lock("ADDRESS_RX");
        uint8_t n = (uint8_t)(f.id & 0x7FU);
        if (n != old && n != target) return lock("ADDRESS_UNEXPECTED_NODE");
        if ((f.id & 0x780U) == 0x580U) {
            CanopenSdoResponse reply = {0};
            if (ack || !canopen_sdo_parse_response(n, &f, &reply) ||
                reply.index != 0x2615 || reply.subindex != 0 ||
                reply.type != CANOPEN_SDO_RESPONSE_WRITE_OK)
                return lock("ADDRESS_REPLY");
            ack = true;
        } else {
            Observation *seen = n == old ? &old_obs : &new_obs;
            if ((e = observe(seen, &f))) return lock(e);
            if (seen->heartbeats && seen->nmt != 5) return lock("ADDRESS_NMT");
        }
    }
    // Require one currently fresh heartbeat stream, not merely the ACK.
    bool old_live = fresh(&old_obs), new_live = fresh(&new_obs);
    if (old_live == new_live) return lock("ADDRESS_TRANSITION");
    *o = new_live ? new_obs : old_obs;
    o->request_node = old;
    o->response_node = old;
    o->alternate_response = target;
    uint32_t value = 0;
    // Distinct probe indexes avoid treating a delayed old-route reply as the
    // new-route reply. Only the clean read-only timeout permits fallback.
    e = exchange(o, 0x6079, 2, false, &value, true);
    if (e) {
        if (lock_reason || o->node != target) return lock(e);
        o->request_node = target;
        o->response_node = target;
        o->alternate_response = old;
        if ((e = exchange(o, 0x2615, 2, false, &value, true))) return lock(e);
        if (value != target) return lock("ADDRESS_READBACK");
    } else {
        if ((e = read_object(o, 0x2615, 2, &value))) return e;
        if (value != target) return lock("ADDRESS_READBACK");
    }
    printf("NODE_TRANSITION,old=%u,live=%u,configured=%u,request=%u,response=%u,ack=%u\n",
           (unsigned)old, (unsigned)o->node, (unsigned)target,
           (unsigned)o->request_node, (unsigned)o->response_node, (unsigned)ack);
    return NULL;
}

static bool commissioning_entry(const MotorDetection *s)
{
    // No drive state writes. Only the previously observed cold/disabled
    // controlword signatures; operator must independently inhibit torque.
    return s->nmt == 5 && (s->controlword == 0 || s->controlword == 2) &&
           !(s->statusword & 8) && (s->save_flag == 0 || s->save_flag == 2);
}

const char *motor_service_apply_node(uint8_t expected, uint8_t target,
                                     MotorDetection *result)
{
    if (!result || expected < 1 || expected > 126 ||
        target < 1 || target > 126 || expected == target) return "INVALID_NODE";
    if (bus.selected) return "ISOLATE_MOTOR"; /* address changes need one motor */
    if (configuration.phase == 1 || configuration.phase == 2) return "CONFIGURATION_PENDING";
    Observation o = {0};
    const char *e = discover(&o);
    if (e) return e;
    if (o.node != expected) return "NODE_CHANGED";
    MotorDetection before = {0};
    if ((e = snapshot(&o, &before))) return e;
    if (before.configured_node != expected) return "NODE_MISMATCH";
    if (!commissioning_entry(&before)) return "CONFIGURATION_ENTRY";
    if ((e = change_address(&o, target))) return e;
    configuration.phase = 1;
    configuration.target = target;
    configuration.active = o.node;
    configuration.request_node = o.request_node;
    configuration.response_node = o.response_node;
    configuration.last_heartbeat = o.last_heartbeat;
    configuration.continuity_lost = false;
    if ((e = snapshot(&o, result))) return lock(e);
    if (result->configured_node != target) return lock("ADDRESS_READBACK");
    configuration.last_heartbeat = o.last_heartbeat;
    return NULL;
}

const char *motor_service_save_node(uint8_t expected, MotorDetection *result)
{
    if (!result || configuration.phase != 1 ||
        expected != configuration.target) return "NO_APPLIED_ADDRESS";
    Observation o = {0};
    const char *e = discover(&o);
    if (e) return e;
    if ((e = pending_route(&o))) return e;
    MotorDetection before = {0};
    if ((e = snapshot(&o, &before))) return e;
    if (before.configured_node != expected) return lock("ADDRESS_READBACK");
    if (!commissioning_entry(&before)) return "CONFIGURATION_ENTRY";
    uint32_t one = 1, flag = 0;
    if ((e = exchange(&o, 0x2614, 2, true, &one, false))) return e;
    const int64_t deadline = now() + 5000000;
    do {
        if ((e = read_object(&o, 0x2614, 2, &flag))) return e;
        if (flag == 2) {
            configuration.phase = 2;
            configuration.last_heartbeat = o.last_heartbeat;
            configuration.interruption_seen = false;
            if ((e = snapshot(&o, result))) return lock(e);
            if (result->configured_node != expected || result->save_flag != 2)
                return lock("SAVE_READBACK");
            configuration.last_heartbeat = o.last_heartbeat;
            configuration.interruption_seen = false;
            return NULL;
        }
        if (flag > 2) return lock("SAVE_FLAG");
        int64_t wake = now() + 100000;
        while (now() < wake) {
            if ((e = drain(&o, true))) return e;
            platform.wait();
        }
    } while (now() < deadline);
    return lock("SAVE_TIMEOUT");
}

/* Explicit offline Detect/Initialize only. Bound elapsed recovery time,
 * not an arbitrary total count of otherwise-qualified ACK faults. */
static bool open_isolated_recovery(Observation *o,int64_t window_us)
{
    o->init_recovery_scope = (!sync_run.active || !sync_run.heartbeat) && !test.heartbeat && !test.armed &&
        !test.m7_configured && !test.m7.pending && !configuration.phase &&
        !lock_reason && !sdo_uncertain &&
        test.status.state!=MODE_RUNNING && test.status.state!=MODE_STOPPING;
    o->init_ack_recoveries=0;
    o->init_ack_deadline=now()+window_us;
    return o->init_recovery_scope;
}
static void close_isolated_recovery(Observation *o,const char *e)
{
    if(o->init_ack_recoveries)
        printf("INIT_ACK_RECOVERY,END,node=%u,used=%u,result=%s\n",
               (unsigned)o->node,o->init_ack_recoveries,e?e:"COMPLETE");
    o->init_recovery_scope=false;o->init_ack_deadline=0;
}
static bool init_recovery_scope(const Observation *o)
{
    return o->init_recovery_scope && (!sync_run.active || !sync_run.heartbeat) &&
        platform.recover_isolated_sdo && !test.heartbeat && !test.armed &&
        !test.m7_configured && !test.m7.pending && !configuration.phase &&
        !o->preop_pending && !o->start_pending && !o->recovery_pending &&
        (o->nmt==5 || o->nmt==127 || o->nmt==4);
}
static const char *init_recover_ack(Observation *o,const CanFrame *request)
{
    if(!init_recovery_scope(o) || !lock_reason ||
       strcmp(lock_reason,"SDO_TX") || !sdo_uncertain)
        return "INIT_ACK_RECOVERY_NOT_ALLOWED";
    if(now()>=o->init_ack_deadline) {
        printf("INIT_ACK_RECOVERY,BLOCKED,node=%u,reason=RECOVERY_DEADLINE,used=%u\n",
               (unsigned)o->node,o->init_ack_recoveries);
        return "INIT_ACK_RECOVERY_DEADLINE";
    }
    ++o->init_ack_recoveries;
    const char *e=platform.recover_isolated_sdo(request);
    if(e) {
        printf("INIT_ACK_RECOVERY,BLOCKED,node=%u,reason=%s,used=%u\n",
               (unsigned)o->node,e,o->init_ack_recoveries);
        return e;
    }
    /* Only this exact SDO lock may be cleared. Motor-state qualification
     * and all original motion admission checks remain in force. */
    lock_reason=NULL;idle_transport_lock=false;sdo_uncertain=false;
    unsigned previous=o->heartbeats;
    int64_t deadline=now()+1500000;
    while(now()<deadline) {
        if((e=drain(o,true))) return e;
        if(o->heartbeats>previous && fresh(o)) {
            printf("INIT_ACK_RECOVERY,RESUME,node=%u,nmt=%u,used=%u\n",
                   (unsigned)o->node,(unsigned)o->nmt,o->init_ack_recoveries);
            return NULL;
        }
        platform.wait();
    }
    return lock("INIT_ACK_HEARTBEAT");
}
static const char *init_read(void *context, uint16_t index, uint8_t sub,
                             uint8_t width, uint32_t *value)
{
    Observation *o=context;
    for(unsigned attempt=0;;++attempt) {
        bool eligible=init_recovery_scope(o) && !lock_reason && !sdo_uncertain;
        const char *e=exchange_sub(o,index,sub,width,false,value,false,false);
        if(!e && capture_initialization && sub==0) {
            /* Use the actual completion time of existing initialization SDOs. */
            if(index==0x6064 && width==4) {
                mode_observation.position=signed32(*value);
                mode_observation.position_us=now();
            } else if(index==0x606c && width==2) {
                mode_observation.velocity=signed16(*value);
                mode_observation.velocity_us=now();
            } else if(index==0x6041 && width==2) {
                mode_observation.statusword=(uint16_t)*value;
                mode_observation.status_us=now();
            } else if(index==0x6079 && width==2) {
                mode_observation.voltage=(uint16_t)*value;
                mode_observation.voltage_us=now();
            }
        }
        if(!e || !eligible || strcmp(e,"SDO_TX"))
            return e;
        CanFrame request={0};
        if(!canopen_sdo_build_read(o->request_node,index,sub,&request))
            return "INIT_ACK_BUILD";
        if((e=init_recover_ack(o,&request))) return e;
        printf("INIT_ACK_RECOVERY,RETRY_READ,index=%04X,sub=%u,attempt=%u\n",
               (unsigned)index,(unsigned)sub,attempt+2U);
    }
}
/* No transport-layer replay. Verify desired value with a fresh upload;
 * report a distinct outcome for lifecycle-level state requalification. */
static const char *init_write_checked(Observation *o,uint16_t index,uint8_t sub,
                                       uint8_t width,uint32_t value)
{
    bool eligible=init_recovery_scope(o) && !lock_reason && !sdo_uncertain;
    o->initialization_changed=true;
    const char *e=exchange_sub(o,index,sub,width,true,&value,false,true);
    if(!e || !eligible || strcmp(e,"SDO_TX")) return e;
    CanFrame request={0};
    bool built=width==1 ? canopen_sdo_build_write_u8(o->request_node,index,sub,(uint8_t)value,&request) :
        width==2 ? canopen_sdo_build_write_u16(o->request_node,index,sub,(uint16_t)value,&request) :
        width==4 && canopen_sdo_build_write_u32(o->request_node,index,sub,value,&request);
    if(!built) return "INIT_ACK_BUILD";
    if((e=init_recover_ack(o,&request))) return e;
    uint32_t actual=0;
    if((e=init_read(o,index,sub,width,&actual))) return e;
    printf("INIT_ACK_RECOVERY,WRITE_READBACK,index=%04X,sub=%u,expected=%08lX,actual=%08lX,no_replay=1\n",
           (unsigned)index,(unsigned)sub,(unsigned long)value,(unsigned long)actual);
    /* Only this recovered exact ACK outcome is eligible for a new isolated
     * state-qualified command. The outer lifecycle owns that decision. */
    return actual==value ? NULL : MOTOR_INIT_WRITE_REQUALIFY;
}
static const char *init_disable(void *context)
{
    return init_write_checked(context,0x6040,0,2,0);
}
static const char *init_configure(void *context, uint16_t index, uint8_t sub,
                                  uint8_t width, uint32_t value)
{
    return init_write_checked(context,index,sub,width,value);
}

/* Only a targeted PRE-OP transition, after the initialization policy
 * has verified the disabled state. No start or reset. */
static const char *init_preoperational(void *context)
{
    Observation *o = context;
    const char *e = drain(o, true);
    if (e) return e;
    if (!fresh(o) || o->nmt != 5) return "INIT_PREOP_ENTRY";
    CanFrame frame = {0};
    if (!canopen_nmt_build(CANOPEN_NMT_PRE_OPERATIONAL, o->node, &frame))
        return "INIT_PREOP_BUILD";
    o->initialization_changed = true;
    o->preop_pending = true;
    if (can_backend_send(&platform.can, &frame) != CAN_BACKEND_OK)
        return lock("INIT_PREOP_TX");
    const int64_t end = now() + 2500000;
    while (now() < end) {
        if ((e = drain(o, true))) return e;
        if (!o->preop_pending && o->nmt == 127 && fresh(o)) return NULL;
        if (!fresh(o)) return lock("HEARTBEAT_STALE");
        platform.wait();
    }
    return lock("INIT_PREOP_TIMEOUT");
}

/* Explicit initialization only, with the already-qualified stopped
 * signature. Same single CAN owner, no target/enable or NMT reset. */
static const char *init_restore_heartbeat(void *context)
{
    Observation *o = context;
    const char *e = drain(o, true);
    if (e) return e;
    if (!fresh(o) || o->nmt != 4 || test.heartbeat)
        return "INIT_WATCHDOG_ENTRY";
    o->initialization_changed = true;
    o->recovery_pending = true;
    test.heartbeat = true;
    test.heartbeat_due = now();
    if ((e = mode_heartbeat())) return e;
    const int64_t end = now() + 2500000;
    while (now() < end) {
        if ((e = drain(o, true))) return e;
        if (!fresh(o)) return lock("HEARTBEAT_STALE");
        if (!o->recovery_pending && (o->nmt == 5 || o->nmt == 127)) {
            printf("INIT_WATCHDOG_HEARTBEAT,nmt=%u,enable=0\n", (unsigned)o->nmt);
            fflush(stdout);
            return NULL;
        }
        platform.wait();
    }
    return lock("INIT_WATCHDOG_TIMEOUT");
}

static const char *init_pause(void *context)
{
    Observation *o = context;
    int64_t end = now() + 20000;
    while (now() < end) {
        const char *e = drain(o, true);
        if (e) return e;
        if (!fresh(o)) return lock("HEARTBEAT_STALE");
        platform.wait();
    }
    return NULL;
}

static uint8_t init_nmt(void *context)
{
    return ((Observation *)context)->nmt;
}

const char *motor_service_fault_disable(uint8_t expected,MotorInitReport *result)
{
    if(!result || expected<1 || expected>126) return "INVALID_NODE";
    if(configuration.phase) return "CONFIGURATION_PENDING";
    if(test.heartbeat || test.armed || test.status.state==MODE_RUNNING ||
       test.status.state==MODE_STOPPING) return "FAULT_DISABLE_OFFLINE_REQUIRED";
    Observation o={0};
    const char *e=discover_route(&o,true);
    if(e) return e;
    if(o.node!=expected) return "NODE_CHANGED";
    MotorInitIo io={.context=&o,.read=init_read,.disable=init_disable,
                    .pause=init_pause,.nmt=init_nmt};
    e=motor_lifecycle_fault_disable(&io,expected,result);
    if(e) {
        if(o.initialization_changed) lock(e);
        printf("MOTOR_LIFECYCLE,FAULT_DISABLE_FAILED,node=%u,reason=%s,write_attempts=%u,rearm=0\n",
            (unsigned)expected,e,(unsigned)result->disable_writes);
        fflush(stdout);
        return e;
    }
    test.status=(MotorModeStatus){.state=MODE_FAULT,.mode=(uint8_t)result->mode,
        .position=result->position,.velocity=result->velocity,.statusword=result->sw,
        .reason="FAULT_DISABLED_CLEARANCE_REQUIRED"};
    test.finalizing=false;
    atomic_store(&stop_requested,false);
    printf("MOTOR_LIFECYCLE,FAULT_DISABLED,node=%u,nmt=%u,cw=%04x,sw=%04x,pwm=%04x,alarm=%04x,sync=%u,cache=%08x,disable_writes=%u,pending_clearance=UNVERIFIED,motor_lock=%s,rearm=0\n",
        (unsigned)result->node,(unsigned)result->nmt,(unsigned)result->cw,
        (unsigned)result->sw,(unsigned)result->pwm,(unsigned)result->alarm,
        (unsigned)result->sync,(unsigned)result->cache,(unsigned)result->disable_writes,
        lock_reason?lock_reason:"NONE");
    fflush(stdout);
    return NULL;
}

static void report_init_entry(const char *label,uint8_t expected,const MotorInitReport *result,const char *e)
{
    printf("%s,node=%u,nmt=%u,mode=%u,cw=%04x,sw=%04x,pwm=%04x,alarm=%04x,sync=%u,velocity=%04x,producer=%u,consumer=%08x,current_limit=%u,current=%u,voltage=%u,cache=%08x,velocity_target=%08x,position=%u,profile_velocity=%u,profile_acceleration=%u,reason=%s,expected=%u\n",
                label,(unsigned)result->node,(unsigned)result->nmt,(unsigned)result->mode,(unsigned)result->cw,
                (unsigned)result->sw,(unsigned)result->pwm,(unsigned)result->alarm,
                (unsigned)result->sync,(unsigned)result->velocity,(unsigned)result->producer,
                (unsigned)result->consumer,(unsigned)result->current_limit,(unsigned)result->current,
                (unsigned)result->voltage,(unsigned)result->cache,(unsigned)result->velocity_target,
                (unsigned)result->position,(unsigned)result->profile_velocity,
                (unsigned)result->profile_acceleration,e,(unsigned)expected);
    fflush(stdout);
}

const char *motor_service_initialize(uint8_t expected, const MotorInitSettings *settings,
                                     MotorInitReport *result)
{
    if (!result || expected < 1 || expected > 126) return "INVALID_NODE";
    if (configuration.phase) return "CONFIGURATION_PENDING";
    if (test.status.state == MODE_RUNNING || test.status.state == MODE_STOPPING)
        return "MODE_RUNNING";
    staged_profile.count=0;
    staged_profile.total_ms=0;
    staged_profile.node=0;
    staged_profile.max_rpm=0;
    if(test.m7_configured) {
        if(!test.heartbeat || lock_reason) return "MODE7_RECOVERY_REQUIRED";
        const char *restore=mode7_restore();
        if(restore) return lock(restore);
    }
    Observation local = {0};
    Observation *o = &local;
    const char *e;
    if (sync_run.active) {
        o = &test.obs;
        if ((e=drain(o,true))) return e;
    } else if (test.heartbeat) {
        o = &test.obs;
        if ((e = drain(o, true))) { test.heartbeat=false; test.status.state=MODE_FAULT; test.status.reason=e; return e; }
    } else if ((e = discover(o))) return e;
    if (o->node != expected) return "NODE_CHANGED";
    o->initialization_changed = false;
    open_isolated_recovery(o,45000000LL);
    MotorInitIo io = {.context=o, .read=init_read, .disable=init_disable,
                      .configure=init_configure, .preoperational=init_preoperational,
                      .restore_heartbeat=init_restore_heartbeat,
                      .pause=init_pause, .nmt=init_nmt};
    mode_observation=(MotorObservation){0};
    dynamic_count=0;
    capture_initialization=true;
    e = motor_initialization_run(&io, expected, settings, result);
    capture_initialization=false;
    if(e) mode_observation=(MotorObservation){0};
    if(o->init_ack_recoveries)
        printf("INIT_ACK_RECOVERY,END,node=%u,used=%u,result=%s\n",
               (unsigned)expected,o->init_ack_recoveries,e?e:"INITIALIZED");
    o->init_recovery_scope=false;o->init_ack_deadline=0;
    if (e) {
        if (result->node == expected) {
            report_init_entry("INIT_ENTRY",expected,result,e);
        }
        test.heartbeat = false;
        test.status.state = MODE_FAULT;
        test.status.reason = e;
        if (o->initialization_changed) return lock(e);
        return e;
    }
    test.obs = *o;
    fault_diagnostics_eligible=false;
    diagnostic_epoch=false;
    test.settings = *settings;
    test.status = (MotorModeStatus){.state=MODE_READY,.position=result->position,
        .velocity=result->velocity,.statusword=result->sw,.reason="NONE"};
    test.armed = false;
    test.finalizing = false;
    test.m7=(MotionStream){0};
    test.m7_disable_attempted=false;
    test.end_after_stop = false;
    test.heartbeat = true;
    test.heartbeat_due = now();
    test.lease = now() + 3000000;
    e = mode_heartbeat();
    if (e) { test.heartbeat=false; test.status.state=MODE_FAULT; test.status.reason=e; }
    return e;
}

/* Node 127 heartbeat, nominal 100 ms, throughout a healthy initialized
 * session. Never automatically restore it after a fault. */
static const char *mode_heartbeat(void)
{
    if (terminal_disable_scope) return NULL;
    if (sync_run.active) return sync_heartbeat();
    if (!test.heartbeat) return NULL;
    if (lock_reason || !platform.transport_clean()) return lock("MODE_TRANSPORT");
    if (now() < test.heartbeat_due) return NULL;
    CanFrame frame = {0};
    if (!canopen_heartbeat_build(127, CANOPEN_HEARTBEAT_OPERATIONAL, &frame))
        return lock("CONTROLLER_HEARTBEAT_BUILD");
    if(can_backend_send(&platform.can,&frame)!=CAN_BACKEND_OK) {
        /* Native diagnostic only, already initialized, no outstanding SDO,
         * no motion preparation or demand. Do not refresh observation age,
         * change the consumer watchdog, or clear an existing motor lock. */
        if(!platform.recover_idle_heartbeat || !platform.motion_transport_qualified ||
           platform.motion_transport_qualified() || sdo_uncertain ||
           test.status.state!=MODE_READY || test.armed || test.finalizing ||
           test.m7_configured || test.m7.pending || configuration.phase ||
           test.obs.preop_pending || test.obs.start_pending || test.obs.recovery_pending ||
           !fresh(&test.obs) || (test.obs.nmt!=5 && test.obs.nmt!=127))
            return lock("CONTROLLER_HEARTBEAT_TX");
        const char *e=platform.recover_idle_heartbeat();
        if(e) {
            printf("CONTROLLER_HEARTBEAT_RECOVERY,BLOCKED,reason=%s\n",e);
            return lock("CONTROLLER_HEARTBEAT_TX");
        }
        /* Schedule the next heartbeat immediately, not a replay of the old
         * confirmed heartbeat. The original motor heartbeat age is retained. */
        test.heartbeat_due=now();
        return NULL;
    }
    test.heartbeat_due = now() + 100000;
    return NULL;
}

static int32_t signed32(uint32_t v)
{
    return v <= INT32_MAX ? (int32_t)v : (int32_t)((int64_t)v - INT64_C(4294967296));
}
static int32_t signed16(uint32_t v) { return v < 32768 ? (int32_t)v : (int32_t)v - 65536; }
static int64_t distance(int32_t a, int32_t b)
{
    int64_t d = (int64_t)a - b;
    return d < 0 ? -d : d;
}
static bool speed_idle(void) { return motor_lifecycle_idle_velocity(test.status.velocity); }
static bool enabled(void) { return (test.status.statusword & 0x3fU) == 0x37U; }
static const char *mode_read(uint16_t idx, uint8_t sub, uint8_t width, uint32_t *value)
{
    return exchange_sub(&test.obs, idx, sub, width, false, value, false, false);
}
static const char *mode_eq(uint16_t idx,uint8_t sub,uint8_t width,uint32_t value)
{
    uint32_t actual = 0;
    const char *e = mode_read(idx,sub,width,&actual);
    return e ? e : actual == value ? NULL : "MODE_READBACK";
}
static const char *mode_state_eq(uint32_t expected)
{
    uint32_t actual=0;
    const char *e=mode_read(0x6041,0,2,&actual);
    return e?e:motor_lifecycle_status_matches(actual,expected)?NULL:"MODE_READBACK";
}
static const char *mode_wr(uint16_t idx,uint8_t width,uint32_t value)
{
    const char *e = exchange_sub(&test.obs,idx,0,width,true,&value,false,false);
    return e ? e : mode_eq(idx,0,width,value);
}
static int32_t m7_feedback_reference;
static int64_t m7_feedback_reference_us;

bool motor_service_observation_slot(void)
{
    /* One bounded formatting slice or enqueue, after mandatory dispatch.
     * The scheduler's release and late limits are independent of this budget. */
    return !motor_service_realtime() ||
        test.m7.release-now() >= MOTION_RELEASE_LEAD_US+55;
}

bool motor_service_observation(MotorObservation *out)
{
    /* Stationary monitoring is read-only. Publish only already acquired,
     * timestamped readbacks, with their original ages. No polling SDOs. */
    if (!test.obs.node || test.status.state==MODE_OFF) return false;
    if (!test.heartbeat && test.status.state!=MODE_FAULT && test.status.state!=MODE_STOPPED &&
        test.status.state!=MODE_COMPLETE) return false;
    *out=mode_observation;
    if (test.status.mode==7 && test.m7.cycles && !test.m7.pending &&
        test.m7.reply_us>out->position_us) {
        out->position=test.m7.actual;
        out->statusword=test.m7.statusword;
        out->position_us=test.m7.reply_us;
        out->status_us=test.m7.reply_us;
        if (motor_service_realtime()) {
            out->reference=m7_feedback_reference;
            out->reference_us=m7_feedback_reference_us;
            out->voltage_us=0; /* no active SDO voltage sampling in Mode 7 */
        }
    }
    if (!out->position_us && !out->velocity_us) return false;
    if (test.status.state!=MODE_RUNNING && test.status.state!=MODE_STOPPING)
        out->reference_us=0;
    out->node=test.obs.node;
    out->mode=test.status.mode;
    out->state=test.status.state;
    out->step=test.status.step;
    out->now_us=now();
    return true;
}

void motor_service_dynamic_auxiliary(bool enabled)
{
    dynamic_auxiliary=enabled;
}

bool motor_service_dynamic_observation(MotorObservation *out, uint32_t *count)
{
    if (test.status.mode!=1 && test.status.mode!=3) return false;
    if (test.status.state!=MODE_RUNNING && test.status.state!=MODE_STOPPING &&
        test.status.state!=MODE_COMPLETE && test.status.state!=MODE_STOPPED &&
        test.status.state!=MODE_FAULT) return false;
    if (!dynamic_count) return false;
    *out=dynamic_observation;
    *count=dynamic_count;
    return true;
}

static const char *mode_sample(void)
{
    uint32_t alarm=0, voltage=0;
    const char *e;
    if ((e=mode_read(0x6064,0,4,&test.status.position))) return e;
    int64_t position_us=now();
    if ((e=mode_read(0x606c,0,2,&test.status.velocity))) return e;
    int64_t velocity_us=now();
    if ((e=mode_read(0x6041,0,2,&test.status.statusword))) return e;
    int64_t status_us=now();
    if ((e=mode_read(0x260e,0,2,&alarm)) ||
        (e=mode_read(0x6079,0,2,&voltage))) return e;
    if (alarm || (test.status.statusword & 8U)) return "MOTOR_ALARM";
    if (!motor_supply_matches(test.settings.nominal_voltage,voltage))
        return "MOTOR_VOLTAGE";
    mode_observation.position=signed32(test.status.position);
    mode_observation.velocity=signed16(test.status.velocity);
    mode_observation.statusword=(uint16_t)test.status.statusword;
    mode_observation.voltage=(uint16_t)voltage;
    mode_observation.position_us=position_us;
    mode_observation.velocity_us=velocity_us;
    mode_observation.status_us=status_us;
    mode_observation.voltage_us=now();
    /* Publish as one complete group before mode_issue changes the reference
     * or the executor advances the step. Partial/failed reads never publish. */
    if ((test.status.mode==1 || test.status.mode==3) &&
        (test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING)) {
        /* Optional recording reads. Same SDO path and fault handling as the
         * reads above; never issued unless the host asked for them. */
        uint32_t current=0, pwm=0;
        int64_t current_us=0, pwm_us=0;
        if (dynamic_auxiliary) {
            if ((e=mode_read(0x6078,0,2,&current))) return e;
            current_us=now();
            if ((e=mode_read(0x2613,0,2,&pwm))) return e;
            pwm_us=now();
        }
        dynamic_observation=mode_observation;
        dynamic_observation.current=signed16(current);
        dynamic_observation.pwm=signed16(pwm);
        dynamic_observation.current_us=current_us;
        dynamic_observation.pwm_us=pwm_us;
        dynamic_observation.node=test.obs.node;
        dynamic_observation.mode=test.status.mode;
        dynamic_observation.state=test.status.state;
        dynamic_observation.step=test.status.step;
        dynamic_observation.now_us=mode_observation.voltage_us;
        if (test.finalizing || dynamic_observation.reference_us>position_us)
            dynamic_observation.reference_us=0;
        ++dynamic_count;
    }
    return NULL;
}
static const char *mode_disabled(void)
{
    const char *e;
    unsigned idle=0;
    int32_t anchor=0;
    for(unsigned i=0;i<MOTOR_PREP_SETTLE_SAMPLES;++i) {
        if((i && (e=init_pause(&test.obs))) ||
           (e=mode_eq(0x6040,0,2,0)) || (e=mode_eq(0x2613,0,2,0)) ||
           (e=mode_sample())) return e;
        int32_t pos=signed32(test.status.position);
        if(!i) anchor=pos;
        if(!motor_lifecycle_disabled_status(test.status.statusword) ||
           distance(pos,anchor)>32) return "MODE_NOT_DISABLED";
        /* Require consecutive samples in the common tolerance before
         * treating a disabled axis as settled. The position window remains. */
        MotorRest rest=motor_lifecycle_prepare_rest(&idle,test.status.velocity);
        if(rest==REST_PASS) return NULL;
        if(rest==REST_MOVING) {
            printf("MODE_DISABLED_DIAG,node=%u,velocity=%ld,sw=%04lX\n",
                (unsigned)test.obs.node,(long)signed16(test.status.velocity),
                (unsigned long)test.status.statusword);
            return "MODE_NOT_DISABLED";
        }
    }
    printf("MODE_DISABLED_DIAG,node=%u,velocity=%ld,settling=TIMEOUT\n",
        (unsigned)test.obs.node,(long)signed16(test.status.velocity));
    return "MODE_DISABLED_SETTLING_TIMEOUT";
}
/* Shared terminal disable for single-axis and group faults.
 * Caller must establish a clean and unambiguous SDO route.
 * Never clears armed state without verified register evidence. */
static const char *terminal_disable_verified(void)
{
    terminal_disable_scope=true;

    const char *error=mode_wr(0x6040,2,0);
    if(!error) error=mode_eq(0x2613,0,2,0);

    terminal_disable_scope=false;
    return error;
}

static void mode_fault(const char *reason)
{
    if (!strcmp(reason,"MODE_STOP_REQUESTED")) {
        if (now()>test.lease) test.end_after_stop=true;
        motor_service_mode_stop();
        return;
    }
    /* Common fault disposition. Only an explicitly qualified local timing
     * miss may use normal disabled cleanup; all other faults stay locked. */
    bool clean= !lock_reason && platform.transport_clean() &&
        fresh(&test.obs) && test.obs.nmt==5;
    const char *cleanup_error=NULL;
    if(test.stage==2 && test.m7_configured && !test.m7_disable_attempted &&
        motor_lifecycle_clean_timing_fault(reason,test.status.mode,clean,
            test.m7.pending,test.m7.cycles,test.m7.rpdo_count,test.m7.sync_count)) {
        cleanup_error=mode7_quiesce(true);
        if(!cleanup_error) {
            test.status.state=MODE_FAULT;
            test.status.reason="RECOVERABLE_TIMING_FAULT";
            test.finalizing=false;
            atomic_store(&stop_requested,false);
            if(test.end_after_stop || now()>test.lease) {
                test.heartbeat=false;
                test.status.reason="RECOVERABLE_TIMING_OFFLINE";
            }
            printf("MOTOR_LIFECYCLE,FAULT_QUIESCED,reason=%s,disable=verified,sync=0,configuration=restored,rearm=0\n",reason);
            fflush(stdout);
            return;
        }
        reason=cleanup_error;
    }
    /* Only a clean, unambiguous route permits a terminal disable attempt. */
    if (test.armed && !lock_reason && !sdo_uncertain && platform.transport_clean() &&
        (test.status.mode!=7 || !test.m7_disable_attempted)) {
        if(test.status.mode==7) test.m7_disable_attempted=true;
        const char *e = terminal_disable_verified();
        /* Clear armed state only after verified register disable. */
        if (!e) test.armed=false;
        printf("MODE_FAULT_DISABLE,%s\n",e ? e : "REGISTER_VERIFIED");
        fflush(stdout);
    }
    /* Stop watchdog production, but retain unverified armed state. */
    test.heartbeat=false;
    test.finalizing=false;
    test.status.state=MODE_FAULT;
    test.status.reason=lock(reason);
    fault_diagnostics_eligible=!sdo_uncertain && !configuration.phase && test.obs.node;
    // Report only after containment/stop path; first TX fault retained by backend.
    platform.report_transport();
    if(cleanup_error) {
        printf("MOTOR_LIFECYCLE,FAULT_CLEANUP_FAILED,%s\n",cleanup_error);
        fflush(stdout);
    }
}
static const char *mode_common(void)
{
    const char *e;
    if ((e=mode_eq(0x1017,0,2,test.settings.producer)) ||
        (e=mode_eq(0x1016,1,4,0x007f0000U|test.settings.consumer_timeout)) ||
        (e=mode_eq(0x261d,0,2,test.settings.current_limit)) ||
        (e=mode_eq(0x6081,0,4,test.settings.profile_velocity)) ||
        (e=mode_eq(0x6083,0,4,test.settings.profile_acceleration))) return e;
    return NULL;
}
static const char *mode_operational(void)
{
    if (test.obs.nmt==5) return NULL;
    if (test.obs.nmt!=127) return "MODE_NMT";
    CanFrame frame={0};
    if (!canopen_nmt_build(CANOPEN_NMT_START,test.obs.node,&frame)) return "MODE_NMT_BUILD";
    test.obs.start_pending=true;
    if (can_backend_send(&platform.can,&frame)!=CAN_BACKEND_OK) return lock("MODE_NMT_TX");
    int64_t end=now()+2500000;
    while (now()<end) {
        const char *e=drain(&test.obs,true);
        if (e) return e;
        if (!test.obs.start_pending && test.obs.nmt==5) return NULL;
        platform.wait();
    }
    return lock("MODE_NMT_TIMEOUT");
}

static const char *mode7_preflight(void);

const char *motor_service_mode_prepare(uint8_t mode, const MotorSettling *settling)
{
    if(platform.motion_transport_qualified && !platform.motion_transport_qualified())
        return "NATIVE_RETRY_MOTION_UNQUALIFIED";
    if(test.status.state==MODE_FAULT) return "INITIALIZE_FIRST";
    if(test.heartbeat && !motor_supply_profile(test.settings.nominal_voltage).regression_motion_qualified)
        return "MOTOR_PROFILE_MOTION_UNQUALIFIED";
    if (mode==7 && bus.selected) return "MODE7_SINGLE_MOTOR_ONLY"; /* 2 ms cycle unproven with peers */
    if (mode==7) return mode7_prepare();
    // Capture common settling settings once at Prepare.
    if ((mode==1 || mode==3) && !motor_settling_valid(settling))
        return "SETTLING_SETTINGS_RANGE";
    if (!test.heartbeat || lock_reason || now()>test.lease) return "INITIALIZE_FIRST";
    if (mode!=1 && mode!=3) return "MODE_UNSUPPORTED";
    if (test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING) return "MODE_RUNNING";
    if (mode==1 && !test.settings.profile_velocity) return "POSITION_SPEED_ZERO";
    dynamic_count=0;
    test.status.state=MODE_READY;
    const char *e;
    if(test.m7_configured && (e=mode7_restore())) { mode_fault(e); return e; }
    if ((e=mode_disabled()) || (e=mode_common()) || (e=mode_eq(0x261c,0,2,0))) {
        mode_fault(e); return e;
    }
    test.reference=signed32(test.status.position);
    if (test.reference < INT32_MIN+135168 || test.reference > INT32_MAX-135168)
        return "POSITION_RANGE";
    if ((e=mode_wr(0x60ff,4,0)) ||
        (e=mode_wr(0x607a,4,(uint32_t)test.reference)) ||
        (e=mode_wr(0x6060,1,mode)) || (e=mode_operational()) ||
        (e=mode_disabled()) || (e=mode_common())) {
        mode_fault(e); return e;
    }
    if (distance(signed32(test.status.position),test.reference)>32) {
        mode_fault("PREPARE_POSITION"); return "PREPARE_POSITION";
    }
    test.settling=*settling;
    test.custom=false;
    test.status.mode=mode;
    test.status.step=0;
    test.status.total=mode==1 ? 10 : 16;
    dynamic_count=0;
    test.status.state=MODE_PREPARED;
    test.status.reason="NONE";
    test.lease=now()+3000000;
    test.next_poll=now();
    return NULL;
}

static bool profile_busy(void)
{
    return test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING || test.finalizing;
}
const char *motor_service_profile_clear(void)
{
    if (profile_busy()) return "MODE_RUNNING";
    staged_profile.count=0;
    staged_profile.total_ms=0;
    staged_profile.node=0;
    staged_profile.max_rpm=0;
    return NULL;
}

const char *motor_service_profile_configure(uint8_t node, uint32_t max_rpm)
{
    if (profile_busy()) return "MODE_RUNNING";
    if (!node || node>126 || node!=test.obs.node)
        return "PROFILE_NODE_MISMATCH";
    if (!max_rpm || max_rpm>MOTOR_CANOPEN_MAX_RPM)
        return "PROFILE_SPEED_RANGE";

    const char *e=motor_service_profile_clear();
    if (e) return e;

    staged_profile.node=node;
    staged_profile.max_rpm=max_rpm;
    return NULL;
}

const char *motor_service_profile_step(unsigned index, int32_t rpm, uint32_t hold_ms)
{
    if (profile_busy()) return "MODE_RUNNING";
    if (index!=staged_profile.count || index>=MOTOR_PROFILE_MAX_STEPS) return "PROFILE_INDEX";
    if (!staged_profile.node || !staged_profile.max_rpm)
        return "PROFILE_CONFIG_REQUIRED";
    if (staged_profile.node!=test.obs.node)
        return "PROFILE_NODE_MISMATCH";
    uint32_t limit=staged_profile.max_rpm;
    if (rpm< -(int32_t)limit || rpm>(int32_t)limit)
        return "PROFILE_SPEED_RANGE";
    if (hold_ms<MOTOR_PROFILE_MIN_HOLD_MS ||
        hold_ms>MOTOR_PROFILE_MAX_TOTAL_MS-staged_profile.total_ms) return "PROFILE_TIME_RANGE";
    staged_profile.steps[index].rpm=(int16_t)rpm;
    staged_profile.steps[index].hold_ms=(uint16_t)hold_ms;
    staged_profile.total_ms+=hold_ms;
    ++staged_profile.count;
    return NULL;
}
void motor_service_profile_status(unsigned *count, uint32_t *total_ms)
{
    *count=staged_profile.count;
    *total_ms=staged_profile.total_ms;
}
/* Same preparation as the fixed Mode 3 regression, then the staged table
 * replaces the fixed one for this run only. */
const char *motor_service_mode_prepare_profile(const MotorSettling *settling, unsigned count)
{
    if (staged_profile.node && staged_profile.node!=test.obs.node)
        return "PROFILE_NODE_MISMATCH";
    if (!count || count!=staged_profile.count) return "PROFILE_COUNT";
    if (staged_profile.steps[count-1].rpm) return "PROFILE_END_NOT_ZERO";
    if (!staged_profile.node || !staged_profile.max_rpm)
        return "PROFILE_CONFIG_REQUIRED";
    for (unsigned i=0;i<count;++i)
        if (distance(staged_profile.steps[i].rpm,0)>staged_profile.max_rpm)
            return "PROFILE_SPEED_RANGE";
    const char *e=motor_service_mode_prepare(3,settling);
    if (e) return e;
    if (test.reference< -(INT32_MAX/2) || test.reference>INT32_MAX/2) {
        (void)motor_service_mode_stop();
        return "POSITION_RANGE";
    }
    memcpy(active_profile,staged_profile.steps,sizeof active_profile);
    test.custom=true;
    test.status.total=count;
    return NULL;
}

const char *motor_service_mode_start(void)
{
    if(platform.motion_transport_qualified && !platform.motion_transport_qualified())
        return "NATIVE_RETRY_MOTION_UNQUALIFIED";
    if (!test.heartbeat || test.status.state!=MODE_PREPARED || lock_reason ||
        now()>test.lease || atomic_load(&stop_requested))
        return "PREPARE_FIRST";
    const char *peer=peer_check();
    if (peer) return peer;
    mode_observation=(MotorObservation){0};
    dynamic_count=0;
    /* START response precedes enable. */
    test.status.state=MODE_RUNNING;
    test.finalizing=false;
    test.stage=0;
    test.samples=0;
    test.steady=0;
    test.settle_window=(MotorSettleWindow){0};
    test.target=test.reference;
    test.status.step=0;
    test.lease=now()+3000000;
    test.end_after_stop=false;
    test.next_poll=now();
    if(test.status.mode==7) {
        test.m7_disable_attempted=false;
        memset(&m7_terminal,0,sizeof m7_terminal);
        memset(&m7_transport,0,sizeof m7_transport);
    }
    return NULL;
}
void motor_service_signal_stop(void)
{
    atomic_store(&stop_requested,true);
}
const char *motor_service_mode_stop(void)
{
    atomic_store(&stop_requested,false);
    if (test.finalizing) {
        // Disable has already been issued. Continue the same settling window.
        test.final_stopped=true;
        test.status.state=MODE_STOPPING;
        return NULL;
    }
    if (test.status.state==MODE_RUNNING) {
        test.status.state=MODE_STOPPING;
        test.stage=0;
        test.steady=0;
        test.samples=0;
        test.next_poll=now();
        test.settle_window=(MotorSettleWindow){0};
    } else if (test.status.state==MODE_PREPARED) {
        test.status.state=MODE_STOPPED;
        if(test.status.mode==7 && test.m7_configured) {
            const char *e=mode7_restore();
            if(e) { mode_fault(e); return e; }
        }
    }
    return NULL;
}
const char *motor_service_mode_end(void)
{
    if(sync_run.active) { sync_signal_stop(); return "MODE_STOPPING"; }
    staged_profile.count=0;
    staged_profile.total_ms=0;
    staged_profile.node=0;
    staged_profile.max_rpm=0;
    if (test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING) {
        test.end_after_stop=true;
        motor_service_mode_stop();
        return "MODE_STOPPING";
    }
    if(test.m7_configured && test.heartbeat && !lock_reason) {
        const char *e=mode7_restore();
        if(e) { mode_fault(e); return e; }
    }
    test.heartbeat=false;
    atomic_store(&stop_requested,false);
    if (test.status.state!=MODE_FAULT) test.status.state=MODE_OFF;
    else if(test.status.reason && !strcmp(test.status.reason,"RECOVERABLE_TIMING_FAULT"))
        test.status.reason="RECOVERABLE_TIMING_OFFLINE";
    return NULL;
}
void motor_service_mode_status(MotorModeStatus *result)
{
    if (test.heartbeat && now()<=test.lease && !test.end_after_stop) test.lease=now()+3000000;
    *result=test.status;
    if (!result->reason) result->reason="NONE";
}

/* Fixed original regression profiles. Common acceleration and speed
 * settings remain owned by initialization. */
static const int32_t position_offsets[]={131072,0,-131072,0,131072,0,-131072,0};
static const int32_t velocity_demands[]={30,0,-30,0,30,0,-30,0,30,0,-30,0,30,50,30,0};

static const char *mode_issue(void)
{
    const char *e;
    unsigned k=test.status.step;
    int32_t actual=signed32(test.status.position);
    if (!enabled()) return "DRIVE_NOT_ENABLED";
    if (test.status.mode==1) {
        if (!speed_idle()) return "POSITION_NOT_SETTLED";
        if (k<8) {
            test.target=test.reference+position_offsets[k];
            if ((e=mode_wr(0x607a,4,(uint32_t)test.target))) return e;
        } else {
            int32_t delta=k==8 ? 131072 : -131072;
            int64_t target=(int64_t)actual+delta;
            if (target<INT32_MIN || target>INT32_MAX ||
                distance((int32_t)target,test.reference)>131104) return "RELATIVE_RANGE";
            test.target=(int32_t)target;
            if (k==8) {
                if ((e=mode_wr(0x6040,2,15)) || (e=mode_sample())) return e;
                if (!speed_idle() || distance(signed32(test.status.position),actual)>32)
                    return "RELATIVE_STAGE_MOVED";
            }
            if ((e=mode_wr(0x607a,4,(uint32_t)delta)) || (e=mode_sample())) return e;
            if (!speed_idle() || distance(signed32(test.status.position),actual)>32)
                return "RELATIVE_STAGE_MOVED";
            if (k==8 && ((e=mode_wr(0x6040,2,79)) || (e=mode_sample()))) return e;
            if (!speed_idle() || distance(signed32(test.status.position),actual)>32)
                return "RELATIVE_STAGE_MOVED";
            uint32_t cw=95; /* self-clearing bit 4; verify stable CW79 after settle */
            if ((e=exchange_sub(&test.obs,0x6040,0,2,true,&cw,false,false))) return e;
        }
        test.deadline=now()+20000000;
    } else {
        int32_t before=!k ? 0 : test.tracked ? (int32_t)distance(test.target,0) : test.speed_base;
        test.target=test.custom ? active_profile[k].rpm : velocity_demands[k];
        test.speed_base=(int32_t)distance(test.target,0);
        if (before>test.speed_base) test.speed_base=before;
        if (!test.custom && distance(actual,test.reference)>(test.target?98304:131072))
            return "VELOCITY_TRAVEL";
        if ((e=mode_wr(0x60ff,4,(uint32_t)test.target))) return e;
        test.step_start=now();
        test.tracked=false;
        test.deadline=now()+(test.target?2000000:4000000);
        mode_observation.reference=test.target;
        mode_observation.reference_us=test.deadline-(test.target?2000000:4000000);
    }
    if (test.status.mode==1) {
        mode_observation.reference=test.target;
        mode_observation.reference_us=now();
    }
    test.samples=0; test.steady=0;
    test.settle_window=(MotorSettleWindow){0};
    test.stage=3;
    test.next_poll=now()+MODE_POLL_INTERVAL_US;
    return NULL;
}
static void mode_finish_verified(bool stopped)
{
    test.armed=false;
    test.finalizing=false;
    test.status.state=stopped?MODE_STOPPED:MODE_COMPLETE;
    if (test.end_after_stop) { test.heartbeat=false; test.status.state=MODE_OFF; }
}

static const char *mode_finish(bool stopped)
{
    const char *e=mode_wr(0x6040,2,0);
    if (e) return e;
    // Both SDO regression modes verify disable and then settle.
    if ((e=mode_eq(0x2613,0,2,0))) return e;
    test.finalizing=true;
    test.final_stopped=stopped;
    test.next_poll=now();
    motor_settling_begin(&test.settle_window,&test.settling,now());
    return NULL;
}

/* Each settling sample retains CAN ownership, heartbeat and normal dispatch.
 * A transient velocity is not a stationary sample. No target is sent here. */
static const char *mode_finish_tick(void)
{
    if(now()>=test.settle_window.deadline) return "FINAL_SETTLE_TIMEOUT";
    if(now()<test.settle_window.next_sample || now()<test.next_poll) return NULL;
    const char *e;
    if ((e=mode_eq(0x6040,0,2,0)) || (e=mode_eq(0x2613,0,2,0)) ||
        (e=mode_sample())) return e;
    test.next_poll=now()+MODE_POLL_INTERVAL_US;
    if (!motor_lifecycle_disabled_status(test.status.statusword))
        return "MODE_NOT_DISABLED";
    int32_t actual=signed32(test.status.position);
    if(test.status.mode==1) {
        if(distance(actual,test.reference)>135168) return "POSITION_TRAVEL";
        if(!test.final_stopped && distance(actual,test.reference)>64)
            return "FINAL_POSITION";
    } else if((!test.custom && distance(actual,test.reference)>131072) ||
              distance(signed16(test.status.velocity),0)>600)
        return "VELOCITY_TRAVEL_OR_DIRECTION";
    MotorSettleResult r=motor_settling_observe(&test.settle_window,&test.settling,now(),speed_idle());
    if(r==SETTLE_TIMEOUT) return "FINAL_SETTLE_TIMEOUT";
    if(r==SETTLE_PASS) mode_finish_verified(test.final_stopped);
    else test.settle_window.next_sample=now()+(int64_t)test.settling.interval_ms*1000;
    return NULL;
}

/* One sample of a custom Mode 3 step. Steps end on time, not on travel.
 * Overspeed, reaching the speed and direction are still supervised, and the
 * last step (0 rpm) must come to rest before the normal verified disable. */
static const char *profile_tick(void)
{
    int32_t velocity=signed16(test.status.velocity);
    int32_t magnitude=test.target<0 ? -test.target : test.target;
    int32_t tolerance=test.target ? (magnitude>20 ? magnitude : 20) : 3;
    bool reached=distance(velocity,test.target*10)<=tolerance;
    int64_t elapsed=now()-test.step_start;
    int64_t hold=(int64_t)active_profile[test.status.step].hold_ms*1000;
    /* Up to 50 rpm the trip stays at 60 rpm. Above that it follows the commanded
     * speed with the same 10 rpm margin. While slowing down, the earlier speed
     * counts until the new one is reached. */
    int32_t allowed=test.tracked ? magnitude : test.speed_base;
    if (distance(velocity,0)>(allowed>MOTOR_PROFILE_COMMON_RPM ? allowed*10+100 : 600))
        return "PROFILE_OVERSPEED";
    if (reached) test.tracked=true;
    else if (!test.tracked && elapsed>(test.target?2000000:4000000)) return "TARGET_TIMEOUT";
    if (test.tracked && ((test.target>0 && velocity< -10) || (test.target<0 && velocity>10)))
        return "PROFILE_DIRECTION";
    if (elapsed<hold) return NULL;
    if (test.status.step+1<test.status.total) {
        ++test.status.step;
        return mode_issue();
    }
    if (reached && speed_idle()) {
        if (!test.samples) test.steady=now();
        ++test.samples;
    } else test.samples=0;
    if (test.samples>=3 && now()-test.steady>=400000) {
        ++test.status.step;
        return mode_finish(false);
    }
    return elapsed>hold+4000000 ? "TARGET_TIMEOUT" : NULL;
}

/* Cooperative steps, with UART dispatch between steps. */
static void mode_tick(void)
{
    if(test.status.mode==7 && (test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING)) {
        mode7_tick(); return;
    }
    bool idle_boundary=!lock_reason && !test.armed && !test.finalizing &&
        !configuration.phase && !test.m7_configured && !test.m7.pending &&
        (test.status.state==MODE_COMPLETE || test.status.state==MODE_STOPPED);
    const char *e=drain(&test.obs,true);
    if(!e) e=peer_check();
    if(idle_boundary && e && lock_reason &&
       (!strcmp(e,"CONTROLLER_HEARTBEAT_TX") || !strcmp(e,"MODE_TRANSPORT") ||
        !strcmp(e,"RX_BACKEND") || !strcmp(e,"TRANSPORT"))) idle_transport_lock=true;
    if (e || lock_reason || !fresh(&test.obs) ||
        (test.obs.nmt!=5 && test.obs.nmt!=127)) {
        mode_fault(e?e:"MODE_HEARTBEAT"); return;
    }
    if (atomic_load(&stop_requested) && test.status.state==MODE_RUNNING)
        motor_service_mode_stop();
    if (now()>test.lease && !test.end_after_stop) {
        if (test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING) {
            test.end_after_stop=true; motor_service_mode_stop();
        } else { (void)motor_service_mode_end(); return; }
    }
    if (test.finalizing) {
        if ((e=mode_finish_tick())) mode_fault(e);
        return;
    }
    if (test.status.state==MODE_STOPPING) {
        if (!test.armed) { test.status.state=MODE_STOPPED;
            if (test.end_after_stop) { test.heartbeat=false; test.status.state=MODE_OFF; }
            return;
        }
        if (!test.stage) {
            mode_observation.reference_us=0;
            e=test.status.mode==3 ? mode_wr(0x60ff,4,0) : mode_wr(0x6040,2,0x10f);
            if (e) { mode_fault(e); return; }
            test.stage=1; test.deadline=now()+4000000; test.samples=0;
            test.settle_window=(MotorSettleWindow){0};
            test.next_poll=now();
            return;
        }
        if(now()<test.next_poll) return;
        if ((e=mode_sample())) { mode_fault(e); return; }
        test.next_poll=now()+MODE_POLL_INTERVAL_US;
        if(test.status.mode==1) {
            if(distance(signed32(test.status.position),test.reference)>135168) {
                mode_fault("POSITION_TRAVEL"); return;
            }
            if(now()>=test.deadline) { mode_fault("STOP_TIMEOUT"); return; }
            if(!test.settle_window.active && speed_idle())
                motor_settling_begin(&test.settle_window,&test.settling,now());
            if(test.settle_window.active) {
                MotorSettleResult r=motor_settling_observe(&test.settle_window,&test.settling,now(),speed_idle());
                if(r==SETTLE_TIMEOUT) mode_fault("STOP_SETTLE_TIMEOUT");
                else if(r==SETTLE_PASS && (e=mode_finish(true))) mode_fault(e);
            }
        } else {
            if (speed_idle()) ++test.samples; else test.samples=0;
            if (test.samples>=3) { if ((e=mode_finish(true))) mode_fault(e); }
            else if (now()>test.deadline) mode_fault("STOP_TIMEOUT");
        }
        return;
    }
    if (test.status.state!=MODE_RUNNING) return;
    if (test.stage==0) {
        if ((e=mode_disabled()) || (e=mode_eq(0x6060,0,1,test.status.mode)) ||
            (e=mode_common()) || (e=mode_eq(0x607a,0,4,(uint32_t)test.reference)) ||
            (e=mode_eq(0x60ff,0,4,0)) ||
            distance(signed32(test.status.position),test.reference)>32) {
            mode_fault(e?e:"START_POSITION"); return;
        }
        if (atomic_load(&stop_requested) || now()>test.lease) {
            if (now()>test.lease) test.end_after_stop=true;
            motor_service_mode_stop(); return;
        }
        test.armed=true;
        if ((e=mode_wr(0x6040,2,15))) {
            if (!strcmp(e,"MODE_STOP_REQUESTED")) test.armed=false;
            mode_fault(e); return;
        }
        test.stage=1; test.deadline=now()+1500000; test.samples=0;
        test.next_poll=now();
        return;
    }
    if(now()<test.next_poll) return;
    if ((e=mode_sample())) { mode_fault(e); return; }
    test.next_poll=now()+MODE_POLL_INTERVAL_US;
    int32_t actual=signed32(test.status.position);
    if (test.stage==1) {
        if (enabled() && speed_idle() && distance(actual,test.reference)<=32) ++test.samples;
        else test.samples=0;
        if (test.samples>=3) {
            if (test.status.mode==1 && (e=mode_wr(0x6040,2,47))) { mode_fault(e); return; }
            test.stage=2;
            if(test.status.mode==1)
                motor_settling_begin(&test.settle_window,&test.settling,now());
        } else if (now()>test.deadline) mode_fault("ENABLE_TIMEOUT");
        return;
    }
    if (test.stage==2) {
        if(test.status.mode==1) {
            if(!enabled()) { mode_fault("DRIVE_NOT_ENABLED"); return; }
            if(distance(actual,test.reference)>135168) { mode_fault("POSITION_TRAVEL"); return; }
            bool qualified=speed_idle() && distance(actual,test.target)<=32 &&
                (test.status.step==0 || (test.status.statusword&0x400U));
            MotorSettleResult r=motor_settling_observe(&test.settle_window,&test.settling,now(),qualified);
            if(r==SETTLE_TIMEOUT) { mode_fault("POSITION_SETTLE_TIMEOUT"); return; }
            if(r!=SETTLE_PASS) return;
            // Issue only from the same newly qualified sample, not a stale
            // completion flag. A transient -3 is never accepted as idle.
        }
        if ((e=mode_issue())) mode_fault(e);
        return;
    }
    if (!enabled()) { mode_fault("DRIVE_NOT_ENABLED"); return; }
    bool reached=false;
    if (test.status.mode==1) {
        if (distance(actual,test.reference)>135168) { mode_fault("POSITION_TRAVEL"); return; }
        bool position_ok=(test.status.statusword&0x400U) &&
            distance(actual,test.target)<=32;
        if(now()>=test.deadline) { mode_fault("TARGET_TIMEOUT"); return; }
        if(!test.settle_window.active && position_ok)
            motor_settling_begin(&test.settle_window,&test.settling,now());
        if(!test.settle_window.active) return;
        MotorSettleResult r=motor_settling_observe(&test.settle_window,&test.settling,now(),position_ok && speed_idle());
        if(r==SETTLE_TIMEOUT) { mode_fault("POSITION_SETTLE_TIMEOUT"); return; }
        if(r!=SETTLE_PASS) return;
        if(test.status.step>=8 && (e=mode_eq(0x6040,0,2,79))) { mode_fault(e); return; }
        ++test.status.step;
        if(test.status.step==test.status.total) {
            if(distance(actual,test.reference)>64) { mode_fault("FINAL_POSITION"); return; }
            if((e=mode_finish(false))) mode_fault(e);
        } else {
            test.stage=2;
            motor_settling_begin(&test.settle_window,&test.settling,now());
        }
        return;
    } else if (test.custom) {
        if ((e=profile_tick())) mode_fault(e);
        return;
    } else {
        int32_t velocity=signed16(test.status.velocity);
        if (distance(velocity,0)>600 || distance(actual,test.reference)>(test.target?98304:131072) ||
            (test.target>0 && velocity< -10) || (test.target<0 && velocity>10)) {
            mode_fault("VELOCITY_TRAVEL_OR_DIRECTION"); return;
        }
        int32_t tolerance=test.target ? (test.target<0?-test.target:test.target) : 3;
        reached=distance(velocity,test.target*10)<=tolerance;
        if (test.status.step+1==test.status.total) reached=reached && speed_idle();
    }
    if (reached) {
        if (!test.samples) test.steady=now();
        ++test.samples;
    } else test.samples=0;
    if (test.samples>=3 && now()-test.steady>=400000) {
        ++test.status.step;
        if (test.status.step==test.status.total) {
            if ((e=mode_finish(false))) mode_fault(e);
        } else test.stage=2;
    } else if (now()>test.deadline) mode_fault("TARGET_TIMEOUT");
}

static const char *preflight_service(void *context)
{
    (void)context;
    if(atomic_load(&stop_requested)) return "MOTION_PREFLIGHT_CANCELLED";
    const char *e=drain(&test.obs,true);
    if(e) return e;
    return fresh(&test.obs) && (test.obs.nmt==5 || test.obs.nmt==127) ? NULL : "MODE_HEARTBEAT";
}

static const char *mode7_preflight(void)
{
    const MotionProfile *profile=&studio_mode7_profile;
    if(!motion_profile_valid(profile)) return "MOTION_PROFILE_RANGE";
    if(!test.heartbeat || lock_reason || now()>test.lease) return "INITIALIZE_FIRST";
    if(test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING) return "MODE_RUNNING";
    if(!platform.wait_until || !platform.send_deadline || !platform.receive_timed)
        return "MOTION_TIMING_UNAVAILABLE";
    const char *e=mode_disabled();
    if(e) { mode_fault(e); return e; }
    test.status.state=MODE_READY;
    test.status.mode=0; test.status.step=0; test.status.total=0;
    test.status.reason="NONE";
    MotionClock c={.now_us=platform.now_us,.wait_until=platform.wait_until,.service=preflight_service};
    MotionTiming r={0};
    e=motion_scheduler_preflight_period(&c,profile,&r,sync_run.active?sync_run.period_ms:MOTION_GROUP_FAST_PERIOD_MS);
    printf("MOTION_PREFLIGHT,%s,cycles=%u,release_max_us=%lld,slot_late_max_us=%lld,interval_error_max_us=%lld,release_over=%u,slot_over=%u,service_over=%u,min_offset=%ld,max_offset=%ld,RPDO=0,SYNC=0,enable=0\n",
           e?e:"PASS",(unsigned)r.cycles,(long long)r.max_release_us,(long long)r.max_slot_late_us,
           (long long)r.max_interval_error_us,(unsigned)r.release_over,(unsigned)r.slot_over,
           (unsigned)r.service_over,(long)r.min_offset,(long)r.max_offset);
    printf("MOTION_PREFLIGHT_RELEASE,lead_us=%d,entry_late_max_us=%lld,wake_late_max_us=%lld,missed_lead=%u\n",
        MOTION_RELEASE_LEAD_US,(long long)r.release_timing.max_entry_late_us,
        (long long)r.release_timing.max_wake_late_us,(unsigned)r.release_timing.missed_lead);
    fflush(stdout);
    if(lock_reason || !platform.transport_clean() || !fresh(&test.obs)) {
        mode_fault(e?e:"MODE_TRANSPORT"); return e?e:"MODE_TRANSPORT";
    }
    // The drive was never enabled. A timing failure is not a motor fault.
    atomic_store(&stop_requested,false);
    const char *verify=mode_disabled();
    if(verify) { mode_fault(verify); return verify; }
    test.lease=now()+3000000;
    if(e) return e;
    test.status.reason="MOTION_PREFLIGHT_PASS";
    return NULL;
}

/* Mode 7 configuration is temporary and uses the same common settings.
 * No autonomous recovery from uncertain pending targets. */
static const char *mode7_mapping(uint32_t type)
{
    const uint32_t n=test.obs.node;
    const struct {uint16_t idx;uint8_t sub,width;uint32_t v;} map[]={
        {0x1005,0,4,0x80},{0x1403,1,4,0x500+n},{0x1403,2,1,type},
        {0x1603,0,1,1},{0x1603,1,4,0x607a0020},
        {0x1803,1,4,0x480+n},{0x1803,2,1,255},{0x1803,3,2,0},{0x1803,5,2,0},
        {0x1a03,0,1,2},{0x1a03,1,4,0x60640020},{0x1a03,2,4,0x60410010},
        {0x1800,1,4,0x180+n},{0x1a00,1,4,0x60640020},{0x1a00,2,4,0x60410010},
        {0x1802,1,4,0x380+n},{0x1a02,1,4,0x60640020},{0x1a02,2,4,0x606c0020}
    };
    for(unsigned i=0;i<sizeof map/sizeof map[0];++i) {
        const char *e=mode_eq(map[i].idx,map[i].sub,map[i].width,map[i].v);
        if(e) return e;
    }
    return NULL;
}
static const char *mode7_type(uint32_t type)
{
    uint32_t v=type;
    const char *e=exchange_sub(&test.obs,0x1403,2,1,true,&v,false,false);
    return e?e:mode_eq(0x1403,2,1,type);
}
static void mode7_record_post(uint32_t current,bool current_valid)
{
    if(!m7_terminal.capture_post || m7_terminal.post_count>=M7_POST_TRACE_CAP) return;
    m7_terminal.post[m7_terminal.post_count++]=(Mode7PostSample){
        .time_us=now(),.position=signed32(test.status.position),
        .velocity=signed16(test.status.velocity),.statusword=test.status.statusword,
        .current=current,.current_valid=current_valid,.nmt=test.obs.nmt};
}

static const char *mode7_stationary(int32_t anchor,bool active,bool preparing)
{
    int64_t deadline=now()+M7_STATIONARY_TIMEOUT_US;
    unsigned good=0;
    for(unsigned i=0;i<(preparing?MOTOR_PREP_SETTLE_SAMPLES:9U) && now()<deadline;++i) {
        uint32_t current=0;
        const char *e=mode_sample();
        if(e) return e;
        if((e=mode_read(0x6078,0,2,&current))) return e;
        mode7_record_post(current,true);
        bool status=active?(test.status.statusword==0x0037 || test.status.statusword==0x0437):
            motor_lifecycle_disabled_status(test.status.statusword);
        if(!status || distance(signed32(test.status.position),anchor)>32 ||
            current>test.settings.current_limit) return "MODE7_STATIONARY_STATE";
        if(preparing) {
            MotorRest rest=motor_lifecycle_prepare_rest(&good,test.status.velocity);
            if(rest==REST_PASS && now()<deadline) return NULL;
            if(rest==REST_MOVING) {
                printf("MODE7_STATIONARY_DIAG,node=%u,velocity=%ld\n",
                    (unsigned)test.obs.node,(long)signed16(test.status.velocity));
                return "MODE7_STATIONARY_VELOCITY";
            }
        } else if(speed_idle()) {
            if(++good==MOTOR_PREP_IDLE_SAMPLES && now()<deadline) return NULL;
        } else return "MODE7_STATIONARY_VELOCITY";
        if((e=init_pause(&test.obs))) return e;
    }
    return "MODE7_STATIONARY_TIMEOUT";
}
/* Normal end of a run only: the drive is already verified disabled. Same
 * sampling, position, statusword and current limits as mode7_stationary();
 * the velocity rule is motor_lifecycle_post_disable_rest(). Start-up checks
 * use the shared preparation settling; operator Stop keeps strict checks. */
static const char *mode7_settle_disabled(int32_t anchor)
{
    int64_t deadline=now()+M7_STATIONARY_TIMEOUT_US;
    MotorRestWindow window={0};
    while(now()<deadline) {
        uint32_t current=0;
        int64_t since=m7_terminal.disable_verified_us ? now()-m7_terminal.disable_verified_us : -1;
        const char *e=mode_sample();
        if(e) return e;
        if((e=mode_read(0x6078,0,2,&current))) return e;
        mode7_record_post(current,true);
        if(!motor_lifecycle_disabled_status(test.status.statusword) ||
            distance(signed32(test.status.position),anchor)>32 ||
            current>test.settings.current_limit) return "MODE7_STATIONARY_STATE";
        MotorRest rest=motor_lifecycle_post_disable_rest(&window,test.status.velocity,since);
        if(rest==REST_PASS) return NULL;
        if(rest==REST_MOVING) return "MODE7_STATIONARY_VELOCITY";
        if((e=init_pause(&test.obs))) return e;
    }
    return "MODE7_STATIONARY_TIMEOUT";
}
static const char *mode7_prepare(void)
{
    if(!test.heartbeat || lock_reason || now()>test.lease) return "INITIALIZE_FIRST";
    if(test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING) return "MODE_RUNNING";
    if(test.settings.current_limit!=3503 || !test.settings.profile_velocity)
        return "MODE7_COMMON_PROFILE";
    const char *e;
    test.status.state=MODE_READY;
    if(test.m7_configured && (e=mode7_restore())) { mode_fault(e); return e; }
    if(!sync_run.active || !sync_run.preflight_done) {
        if((e=mode7_preflight())) return e;
        if(sync_run.active) sync_run.preflight_done=true;
    }
    test.status.mode=7;
    test.m7=(MotionStream){0};
    test.m7_disable_attempted=false;
    if((e=mode_disabled()) || (e=mode_common()) || (e=mode_eq(0x261c,0,2,0))) {
        mode_fault(e); return e;
    }
    test.reference=signed32(test.status.position);
    int64_t travel=sync_run.active ? motion_group_travel_limit(sync_run.offsets[sync_run.index]) :
        MOTION_TRAVEL_COUNTS;
    if((int64_t)test.reference-travel<INT32_MIN || (int64_t)test.reference+travel>INT32_MAX)
        return "POSITION_RANGE";
    uint32_t type=0;
    if((e=mode_read(0x1403,2,1,&type))) { mode_fault(e); return e; }
    if(type!=255 && type!=1) return "MODE7_RPDO_TYPE";
    if((e=mode7_mapping(type)) || (e=mode7_stationary(test.reference,false,true))) {
        mode_fault(e); return e;
    }
    if(test.obs.nmt==5 && (e=init_preoperational(&test.obs))) {
        mode_fault(e); return e;
    }
    if(test.obs.nmt!=127) { mode_fault("MODE7_PREOP"); return "MODE7_PREOP"; }
    test.m7_previous_type=type;
    test.m7_configured=true;
    if((e=mode_wr(0x60ff,4,0)) || (e=mode_wr(0x6060,1,7)) ||
        (type!=1 && (e=mode7_type(1))) || (e=mode7_mapping(1)) ||
        (e=mode_wr(0x607a,4,(uint32_t)test.reference)) ||
        (e=mode_eq(0x261c,0,2,0)) || (e=mode_operational()) ||
        (e=mode_disabled()) || (e=mode_common()) ||
        (e=mode7_stationary(test.reference,false,true))) {
        mode_fault(e); return e;
    }
    test.status.step=0; test.status.total=motion_profile_total_cycles(&studio_mode7_profile);
    test.status.state=MODE_PREPARED; test.status.reason="NONE";
    test.lease=now()+3000000;
    return NULL;
}
/* Restore temporary PDO type and turn synchronization off only after
 * verified disable and a fully correlated sequence (or no stream at all).
 * This is not evidence of hidden buffer clearance after an interrupted PDO. */
static const char *mode7_restore(void)
{
    if(!test.m7_configured) return NULL;
    if(test.armed || test.m7.pending || lock_reason) return "MODE7_PENDING_TARGET";
    const char *e;
    if((e=mode_disabled())) return e;
    if(test.obs.nmt==5 && (e=init_preoperational(&test.obs))) return e;
    if(test.obs.nmt!=127) return "MODE7_PREOP";
    uint32_t sync=0;
    if((e=mode_read(0x261c,0,2,&sync))) return e;
    if(sync>1) return "MODE7_SYNC_STATE";
    if(sync && (e=mode_wr(0x261c,2,0))) return e;
    uint32_t type=0;
    if((e=mode_read(0x1403,2,1,&type))) return e;
    if((type!=test.m7_previous_type && (e=mode7_type(test.m7_previous_type))) ||
        (e=mode7_mapping(test.m7_previous_type)) ||
        (e=mode_eq(0x261c,0,2,0)) || (e=mode_disabled()) ||
        (e=mode_operational()) || (e=mode_disabled())) return e;
    test.m7_configured=false;
    return NULL;
}
static const char *mode7_guard(void *ctx)
{
    (void)ctx;
    if(atomic_load(&stop_requested) || test.status.state!=MODE_RUNNING || now()>test.lease)
        return "MOTION_STOP";
    /* Same short-circuit order and safety predicates as before. */
    if(lock_reason) {
        m7_transport.guard_cause="MOTOR_LOCK";
        m7_transport.prior_lock=lock_reason;
    } else if(!platform.transport_clean()) {
        m7_transport.guard_cause="CAN_BACKEND";
    } else if(!fresh(&test.obs)) {
        m7_transport.guard_cause="HEARTBEAT_STALE";
    } else if(test.obs.nmt!=5) {
        m7_transport.guard_cause="NMT_NOT_OPERATIONAL";
    } else return NULL;
    return "MOTION_TRANSPORT";
}
/* Freeze evidence before cleanup can change heartbeat age or NMT. */
static void mode7_capture_transport(void)
{
    if(m7_transport.captured) return;
    m7_transport.captured=true;
    m7_transport.at_us=now();
    m7_transport.last_heartbeat_us=test.obs.last_heartbeat;
    m7_transport.age_us=test.obs.heartbeats ?
        m7_transport.at_us-test.obs.last_heartbeat : -1;
    m7_transport.nmt=test.obs.nmt;
    m7_transport.frames_at_end=test.obs.heartbeats;
}
static void mode7_observe_heartbeat(int64_t previous,int64_t t)
{
    if(!m7_transport.started) return;
    ++m7_transport.heartbeat_frames;
    if(t>previous && previous>0) {
        int64_t gap=t-previous;
        if(!m7_transport.min_gap_us || gap<m7_transport.min_gap_us)
            m7_transport.min_gap_us=gap;
        if(gap>m7_transport.max_gap_us) m7_transport.max_gap_us=gap;
    }
}
static uint32_t mode7_le32(const uint8_t *v)
{
    return (uint32_t)v[0]|((uint32_t)v[1]<<8)|((uint32_t)v[2]<<16)|((uint32_t)v[3]<<24);
}
/* Observe every genuine final-hold TPDO3, including intermediate outliers.
 * Repeated cached readings, old timestamps and gaps do not create a streak. */
static void mode7_hold_observe(Mode7HoldEvidence *h,int64_t t,int32_t position,
                               int32_t velocity,int32_t reference,uint32_t position_tol,uint32_t velocity_tol)
{
    if(t<=0 || (h->frames && t<=h->last_frame_us)) {
        h->good=0; h->last_count_us=0;
        return;
    }
    if(h->frames) {
        int64_t gap=t-h->last_frame_us;
        if(!h->min_gap_us || gap<h->min_gap_us) h->min_gap_us=gap;
        if(gap>h->max_gap_us) h->max_gap_us=gap;
        if(gap>M7_HOLD_MAX_GAP_US) {
            h->good=0; h->last_count_us=0;
        }
    }
    h->last_frame_us=t;
    h->position=position;
    h->velocity=velocity;
    ++h->frames;
    if(distance(position,reference)>position_tol || distance(velocity,0)>velocity_tol) {
        h->good=0; h->last_count_us=0;
        return;
    }
    if(!h->good || t-h->last_count_us>=M7_HOLD_SAMPLE_US) {
        if(h->good<M7_HOLD_GOOD_REQUIRED) ++h->good;
        h->last_count_us=t;
    }
}

static bool mode7_hold_ready(const Mode7HoldEvidence *h,int64_t t)
{
    return h->good>=M7_HOLD_GOOD_REQUIRED && t>=h->last_frame_us &&
        t-h->last_frame_us<=M7_HOLD_MAX_GAP_US &&
        t>=h->last_count_us && t-h->last_count_us<=M7_HOLD_MAX_GAP_US;
}

static const char *mode7_observe(void *ctx,const CanFrame *f,int64_t t)
{
    (void)ctx;
    int64_t previous=test.obs.last_heartbeat;
    const char *e=observe_at(&test.obs,f,t);
    if(e) {
        /* Capture invalid heartbeat evidence without altering observe's result. */
        if(f->id==0x700U+test.obs.node) m7_transport.guard_cause=e;
        return e;
    }
    if(f->id==0x700U+test.obs.node) {
        mode7_observe_heartbeat(previous,t);
        return test.obs.nmt==5?NULL:"MOTION_HEARTBEAT";
    }
    if(f->id==0x480U+test.obs.node) return NULL; // stream module correlates.
    if(f->id==0x180U+test.obs.node || f->id==0x280U+test.obs.node) {
        uint32_t sw=f->data[4]|((uint32_t)f->data[5]<<8);
        if(sw!=0x0037 && sw!=0x0437) return "MOTION_PDO_STATUS";
    } else if(f->id==0x380U+test.obs.node) {
        if(f->dlc!=8) return "MOTION_TPDO3_LENGTH";
        uint32_t raw=mode7_le32(f->data+4);
        int32_t speed=raw<=65535?signed16(raw):signed32(raw);
        if(distance(speed,0)>MOTION_MAX_RAW_VELOCITY) return "MOTION_SPEED_LIMIT";
        test.status.velocity=(uint16_t)speed;
        mode_observation.velocity=speed;
        mode_observation.velocity_us=t;
        const uint32_t hold_cycles=studio_mode7_profile.hold_ms/2U;
        if(test.status.total>=hold_cycles &&
           test.m7.cycles>=test.status.total-hold_cycles &&
           test.m7.cycles<test.status.total) {
            const int64_t hold_begin=test.m7.release-
                (int64_t)(test.m7.cycles-(test.status.total-hold_cycles))*MOTION_CYCLE_US;
            if(t>=hold_begin) mode7_hold_observe(&m7_terminal.hold,t,
                signed32(mode7_le32(f->data)),speed,test.reference,MOTION_HOLD_COUNTS,MOTOR_PREP_SETTLE_VELOCITY);
        }
    } else return "MOTION_UNEXPECTED_RX";
    return distance(signed32(mode7_le32(f->data)),test.reference)<=MOTION_TRAVEL_COUNTS?NULL:"MOTION_TRAVEL";
}
static const char *mode7_heartbeat(void *ctx,int64_t deadline)
{
    (void)ctx;
    if(now()<test.heartbeat_due) return NULL;
    if(now()-test.heartbeat_due>50000) return "MOTION_HEARTBEAT_GAP";
    CanFrame f={0}; int64_t done=0;
    if(!canopen_heartbeat_build(127,CANOPEN_HEARTBEAT_OPERATIONAL,&f) ||
        platform.send_deadline(&f,deadline,&done)!=CAN_BACKEND_OK) return "MOTION_HEARTBEAT_TX";
    test.heartbeat_due=done+100000;
    return NULL;
}
static void mode7_report(const char *reason)
{
    printf("MODE7_STREAM,%s,cycles=%u,rpdo=%u,sync=%u,pending=%u,peak_error=%lld,release_max_us=%lld,slot_late_max_us=%lld,sync_interval_error_us=%lld,tpdo_max_us=%lld\n",
        reason,(unsigned)test.m7.cycles,(unsigned)test.m7.rpdo_count,(unsigned)test.m7.sync_count,
        (unsigned)test.m7.pending,(long long)test.m7.peak_error,(long long)test.m7.max_release,
        (long long)test.m7.max_slot_late,(long long)test.m7.max_interval_error,(long long)test.m7.max_reply);
    printf("MODE7_RELEASE_DETAIL,lead_us=%d,entry_late_max_us=%lld,wake_late_max_us=%lld,missed_lead=%u,cycle_max_us=%lld,dispatch_max_us=%lld\n",
        MOTION_RELEASE_LEAD_US,(long long)test.m7.release_timing.max_entry_late_us,
        (long long)test.m7.release_timing.max_wake_late_us,(unsigned)test.m7.release_timing.missed_lead,
        (long long)test.m7.max_cycle_us,(long long)test.m7.max_dispatch_us);
    /* Reporting is outside the timed stream, after the terminal path. */
    printf("MODE7_TRANSPORT_DETAIL,cause=%s,prior_lock=%s,started=%u,nmt=%u,producer_ms=%u,heartbeat_frames=%u,observed_total=%u,last_hb_us=%lld,snapshot_us=%lld,age_us=%lld,min_gap_us=%lld,max_gap_us=%lld\n",
        m7_transport.guard_cause?m7_transport.guard_cause:"NONE",
        m7_transport.prior_lock?m7_transport.prior_lock:"NONE",
        (unsigned)m7_transport.started,(unsigned)m7_transport.nmt,
        (unsigned)test.settings.producer,m7_transport.heartbeat_frames,m7_transport.frames_at_end,
        (long long)m7_transport.last_heartbeat_us,(long long)m7_transport.at_us,
        (long long)m7_transport.age_us,(long long)m7_transport.min_gap_us,
        (long long)m7_transport.max_gap_us);
    printf("MODE7_HOLD_CADENCE,frames=%u,min_gap_us=%lld,max_gap_us=%lld\n",
        m7_terminal.hold.frames,(long long)m7_terminal.hold.min_gap_us,
        (long long)m7_terminal.hold.max_gap_us);
    printf("MODE7_FINAL_HOLD,required=%u,qualified=%u,good=%u,frames=%u,age_us=%lld,pos=%ld,vel=%ld,disable_verified=%u,disable_us=%lld\n",
        (unsigned)m7_terminal.hold_required,(unsigned)m7_terminal.hold_qualified,
        m7_terminal.hold.good,m7_terminal.hold.frames,
        (long long)m7_terminal.hold_age_us,(long)m7_terminal.hold.position,
        (long)m7_terminal.hold.velocity,(unsigned)(m7_terminal.disable_verified_us!=0),
        (long long)(m7_terminal.disable_verified_us ?
            m7_terminal.disable_verified_us-m7_terminal.disable_begin_us : 0));
    for(unsigned i=0;i<m7_terminal.post_count;++i) {
        const Mode7PostSample *s=&m7_terminal.post[i];
        printf("MODE7_FINAL_SAMPLE,i=%u,t_us=%lld,pos=%ld,vel=%ld,sw=%04lX,current_valid=%u,current=%lu,nmt=%u\n",
            i,(long long)(s->time_us-m7_terminal.disable_verified_us),
            (long)s->position,(long)s->velocity,(unsigned long)s->statusword,
            (unsigned)s->current_valid,(unsigned long)s->current,(unsigned)s->nmt);
    }
    fflush(stdout);
}
static const char *mode7_quiesce(bool stopped)
{
    const char *e;
    if(test.m7.pending) return "MODE7_PENDING_TARGET";
    test.status.state=MODE_STOPPING;
    if(test.armed) {
        m7_terminal.disable_begin_us=now();
        test.m7_disable_attempted=true;
        if((e=mode_wr(0x6040,2,0)) || (e=mode_eq(0x2613,0,2,0))) return e;
        test.armed=false;
        m7_terminal.disable_verified_us=now();
    }
    if((e=mode_sample())) return e;
    m7_terminal.capture_post=true;
    mode7_record_post(0,false); /* Next sample obtains current via existing SDO. */
    int32_t anchor=stopped?signed32(test.status.position):test.reference;
    if(distance(anchor,test.reference)>MOTION_TRAVEL_COUNTS) {
        m7_terminal.capture_post=false;
        return "MODE7_TRAVEL";
    }
    e=stopped ? mode7_stationary(anchor,false,false) : mode7_settle_disabled(anchor);
    m7_terminal.capture_post=false;
    if(e) return e;
    if(test.m7.sync_count) {
        if((e=mode_eq(0x607a,0,4,(uint32_t)test.m7.last_target)) ||
            (e=mode_eq(0x261c,0,2,1))) return e;
    }
    if((e=mode7_restore())) return e;
    if(distance(signed32(test.status.position),anchor)>32) return "MODE7_EXIT_POSITION";
    return NULL;
}

static const char *mode7_finish(bool stopped)
{
    mode7_capture_transport();
    const int64_t t=now();
    m7_terminal.hold_required=!stopped;
    m7_terminal.hold_age_us=m7_terminal.hold.frames?t-m7_terminal.hold.last_frame_us:-1;
    m7_terminal.hold_qualified=!stopped && mode7_hold_ready(&m7_terminal.hold,t);
    /* Always disable at the fixed profile end boundary, even when evidence is
     * missing. Do not extend active holding, repeat commands or delay Stop. */
    const char *e=mode7_quiesce(stopped);
    if(e) return e;
    // A Stop received during final readback changes the terminal outcome.
    stopped=stopped || atomic_load(&stop_requested);
    atomic_store(&stop_requested,false);
    if(!stopped && !m7_terminal.hold_qualified)
        return "MODE7_PRE_DISABLE_STATIONARY";
    // No automatic restart; another Prepare/Start is a separate test.
    mode_finish_verified(stopped);
    mode7_report(stopped?"STOPPED":"COMPLETE");
    return NULL;
}

/* Evidence-only follow-up: pair observed TPDO3 velocity with a distinct
 * TPDO1 disabled status. This is not a safety-rated stop or fault clearance.
 * Never turn a recorded velocity fault into COMPLETE. */
static void mode7_passive_summary(const char *reason)
{
    unsigned good=0, pairs=0, heartbeats=0;
    bool consistent=true;
    int64_t last=0, vel_time=0;
    int32_t vel_pos=0;
    bool vel_pending=false;
    for(unsigned i=0;i<m7_passive.count;++i) {
        const CanFrame *f=&m7_passive.samples[i].frame;
        int64_t t=m7_passive.samples[i].observed_us;
        if(f->id==0x700U+m7_passive.node) {
            ++heartbeats;
            if(f->data[0]!=5) consistent=false;
        } else if(f->id==0x380U+m7_passive.node) {
            uint32_t raw=mode7_le32(f->data+4);
            int32_t v=raw<=65535?signed16(raw):signed32(raw);
            vel_pos=signed32(mode7_le32(f->data));
            if(distance(v,0)>1 || distance(vel_pos,test.reference)>32) {
                consistent=false; good=0; vel_pending=false;
            } else {
                vel_time=t; vel_pending=true;
            }
        } else if(f->id==0x180U+m7_passive.node) {
            uint32_t sw=f->data[4]|((uint32_t)f->data[5]<<8);
            int32_t pos=signed32(mode7_le32(f->data));
            if(!motor_lifecycle_disabled_status(sw) || distance(pos,test.reference)>32) {
                consistent=false; good=0; vel_pending=false;
            } else if(vel_pending && t>=vel_time &&
                      t-vel_time<=M7_HOLD_SAMPLE_US && distance(pos,vel_pos)<=32) {
                ++pairs;
                if(last && vel_time-last>M7_HOLD_MAX_GAP_US) good=0;
                if(!last || vel_time-last>=M7_HOLD_SAMPLE_US) {
                    ++good; last=vel_time;
                }
                vel_pending=false;
            }
        }
    }
    bool observed=!strcmp(reason,"WINDOW_COMPLETE") && !m7_passive.dropped &&
        consistent && heartbeats && good>=M7_HOLD_GOOD_REQUIRED;
    printf("MODE7_SHUTDOWN_OBSERVATION,result=%s,disable_verified=1,pairs=%u,good=%u,heartbeats=%u,regression=FAULT,rearm=0\n",
        observed?"STATIONARY_OBSERVED":"INSUFFICIENT_OR_INCONSISTENT",
        pairs,good,heartbeats);
}
static void mode7_passive_finish(const char *reason)
{
    if(!m7_passive.active) return;
    m7_passive.active=false; /* one report only */
    printf("MODE7_PASSIVE_END,reason=%s,frames=%u,dropped=%u,window_us=%lld,rearm=0\n",
        reason,m7_passive.count,m7_passive.dropped,
        (long long)(now()-m7_passive.start_us));
    for(unsigned i=0;i<m7_passive.count;++i) {
        const CanFrame *f=&m7_passive.samples[i].frame;
        int64_t t=m7_passive.samples[i].observed_us-m7_passive.disable_us;
        if(f->id==0x380U+m7_passive.node) {
            uint32_t raw=mode7_le32(f->data+4);
            int32_t vel=raw<=65535?signed16(raw):signed32(raw);
            printf("MODE7_PASSIVE_VEL,t_observed_us=%lld,pos=%ld,vel=%ld,raw=%08lX\n",
                (long long)t,(long)signed32(mode7_le32(f->data)),(long)vel,(unsigned long)raw);
        } else if(f->id==0x180U+m7_passive.node) {
            printf("MODE7_PASSIVE_STATUS,t_observed_us=%lld,pos=%ld,sw=%04X\n",
                (long long)t,(long)signed32(mode7_le32(f->data)),
                (unsigned)(f->data[4]|((uint32_t)f->data[5]<<8)));
        } else {
            printf("MODE7_PASSIVE_HEARTBEAT,t_observed_us=%lld,nmt=%u\n",
                (long long)t,(unsigned)f->data[0]);
        }
    }
    mode7_passive_summary(reason);
    fflush(stdout);
}
static void mode7_passive_observe(const CanFrame *f)
{
    if(!m7_passive.active) return;
    if(test.heartbeat || test.armed || test.status.state!=MODE_FAULT ||
       !lock_reason || strcmp(lock_reason,"MODE7_STATIONARY_VELOCITY")) {
        mode7_passive_finish("STATE_CHANGED"); return;
    }
    int64_t t=now();
    if(t>=m7_passive.end_us) {mode7_passive_finish("WINDOW_COMPLETE");return;}
    if(!((f->id==0x380U+m7_passive.node && f->dlc==8) ||
         (f->id==0x180U+m7_passive.node && f->dlc==6) ||
         (f->id==0x700U+m7_passive.node && f->dlc==1))) return;
    if(m7_passive.count>=M7_PASSIVE_TRACE_CAP) {++m7_passive.dropped; return;}
    unsigned i=m7_passive.count++;
    m7_passive.samples[i].observed_us=t;
    m7_passive.samples[i].frame=*f;
}
static void mode7_passive_start(const char *reason)
{
    if(strcmp(reason,"MODE7_STATIONARY_VELOCITY") || !lock_reason ||
       strcmp(lock_reason,reason) || test.status.state!=MODE_FAULT ||
       test.status.mode!=7 || test.armed || test.heartbeat || test.m7.pending ||
       !m7_terminal.disable_verified_us || !test.obs.node) return;
    memset(&m7_passive,0,sizeof m7_passive);
    m7_passive.active=true;
    m7_passive.node=test.obs.node;
    m7_passive.start_us=now();
    m7_passive.end_us=m7_passive.start_us+M7_PASSIVE_TRACE_US;
    m7_passive.disable_us=m7_terminal.disable_verified_us;
}
static void mode7_abort(const char *reason)
{
    mode7_capture_transport();
    mode_fault(reason);
    mode7_passive_start(reason);
    mode7_report(reason);
}
bool motor_service_realtime(void)
{
    return (sync_run.active && sync_run.state==MODE_RUNNING && !sync_run.arming) ||
        (test.status.mode==7 && test.status.state==MODE_RUNNING && test.stage==2);
}
void motor_service_note_dispatch(int64_t elapsed_us)
{
    if(test.status.mode==7 && elapsed_us>test.m7.max_dispatch_us)
        test.m7.max_dispatch_us=elapsed_us;
}
/* Shared axis arming sequence for single-axis and group Mode 7. */
static const char *mode7_arm_axis(void)
{
    const char *e;
    if((e=mode_disabled()) || (e=mode_common()) || (e=mode7_mapping(1)) ||
        (e=mode_eq(0x6060,0,1,7)) || (e=mode_eq(0x261c,0,2,0)) ||
        (e=mode_eq(0x607a,0,4,(uint32_t)test.reference)) ||
        (e=mode_eq(0x60ff,0,4,0)) || (e=mode7_stationary(test.reference,false,true)))
        return e;
    if(atomic_load(&stop_requested) || now()>test.lease) return "MODE_STOP_REQUESTED";
    test.armed=true;
    if((e=mode_wr(0x6040,2,6)) || (e=mode_state_eq(0x0434)) ||
        (e=mode7_stationary(test.reference,false,true)) ||
        (e=mode_wr(0x6040,2,7)) || (e=mode7_stationary(test.reference,true,true)) ||
        (e=mode_wr(0x6040,2,15)) || (e=mode7_stationary(test.reference,true,true)) ||
        (e=mode_eq(0x607a,0,4,(uint32_t)test.reference)) ||
        (e=mode_eq(0x261c,0,2,0)) || (e=drain(&test.obs,true))) return e;
    return NULL;
}
static void mode7_tick(void)
{
    const char *e;
    if(now()>test.lease) test.end_after_stop=true;
    if(test.status.state==MODE_STOPPING || atomic_load(&stop_requested) || test.end_after_stop) {
        atomic_store(&stop_requested,false);
        test.status.state=MODE_STOPPING;
        if((e=mode7_finish(true))) mode7_abort(e);
        return;
    }
    if(test.stage==0) {
        if((e=mode7_arm_axis())) {
            if(!strcmp(e,"MODE_STOP_REQUESTED")) {
                if(now()>test.lease) test.end_after_stop=true;
                motor_service_mode_stop();
            } else mode7_abort(e);
            return;
        }
        motion_stream_begin(&test.m7,test.reference,now());
        m7_transport.started=true;
        test.stage=2;
        return;
    }
    if(test.stage!=2) { mode7_abort("MODE7_STAGE"); return; }
    MotionStreamIo io={.node=test.obs.node,.now_us=platform.now_us,.wait_until=platform.wait_until,
        .send=platform.send_deadline,.receive=platform.receive_timed,.guard=mode7_guard,
        .observe=mode7_observe,.heartbeat=mode7_heartbeat};
    /* TPDO4 is correlated before this cycle's SYNC. Its applied command
     * is the preceding successfully synchronized target. */
    m7_feedback_reference=test.m7.last_target;
    m7_feedback_reference_us=test.m7.last_sync;
    e=motion_stream_cycle(&test.m7,&io,&studio_mode7_profile);
    test.status.step=test.m7.cycles;
    test.status.position=(uint32_t)test.m7.actual;
    if(test.m7.statusword) test.status.statusword=test.m7.statusword;
    if(e) {
        if(!strcmp(e,"MOTION_STOP") && !test.m7.pending) {
            if(now()>test.lease) test.end_after_stop=true;
            motor_service_mode_stop();
            if((e=mode7_finish(true))) mode7_abort(e);
        } else mode7_abort(!strcmp(e,"MOTION_STOP")?"MODE7_PENDING_STOP":e);
        return;
    }
    if(test.m7.cycles==test.status.total) {
        if((e=mode7_finish(false))) mode7_abort(e);
    }
}

/* Group orchestration shares the private lifecycle and single CAN owner. */
#include "motor_sync_executor.inc"
