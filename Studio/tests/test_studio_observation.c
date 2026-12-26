/* Host-only optional transport tests. These mocks never touch CAN. */
#include "studio_protocol.h"
#include "motor_service.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static MotorModeStatus mode={.state=3,.mode=7,.step=100,.total=4800,.reason="NONE"};
static bool realtime=true, optional_ready=true, time_available=true;
static bool required_ready=true, sample_ready=true;
static unsigned stops, replies, offered;
static int64_t clock_us=UINT64_C(4294967396);
static char optional_line[160];
static uint32_t dynamic_count;
static MotorObservation dynamic_sample;
bool motor_service_dynamic_observation(MotorObservation *out,uint32_t *count)
{
    if (!dynamic_count) return false;
    *out=dynamic_sample;
    *count=dynamic_count;
    return true;
}

static bool required(const char *line)
{
    ++replies;
    assert(strncmp(line,"STUDIO,3,",9)==0);
    return required_ready;
}
static bool optional(const char *line)
{
    ++offered;
    assert(strlen(line)<sizeof(optional_line));
    strcpy(optional_line,line);
    return optional_ready;
}

static unsigned auxiliary_requests;
static bool auxiliary_enabled;
void motor_service_dynamic_auxiliary(bool enabled)
{
    auxiliary_enabled=enabled;
    auxiliary_requests+=enabled;
}

bool motor_service_realtime(void) { return realtime; }
bool motor_service_observation(MotorObservation *out)
{
    if(!sample_ready) return false;
    *out=(MotorObservation){.node=5,.mode=mode.mode,.state=mode.state,.step=mode.step,
        .now_us=clock_us,.position_us=clock_us-20,.reference_us=clock_us-1000,
        .position=-2,.reference=-4,.statusword=0x437,.status_us=clock_us-20};
    return true;
}
bool motor_service_observation_slot(void) { return time_available; }
void motor_service_mode_status(MotorModeStatus *out) { *out=mode; }
void motor_service_signal_stop(void) { ++stops; }
void motor_service_report_transport(void) {}
const char *motor_service_mode_prepare(uint8_t a,const MotorSettling *b) { (void)a; (void)b; return NULL; }
static unsigned profile_count, profile_prepared;
static int32_t profile_last_rpm;
static uint32_t profile_total;
const char *motor_service_profile_clear(void) { profile_count=0; profile_total=0; return NULL; }
const char *motor_service_profile_configure(uint8_t node,uint32_t max_rpm)
{
    if (!node || node>126) return "PROFILE_NODE_MISMATCH";
    if (!max_rpm || max_rpm>MOTOR_CANOPEN_MAX_RPM)
        return "PROFILE_SPEED_RANGE";
    return motor_service_profile_clear();
}

const char *motor_service_profile_step(unsigned index,int32_t rpm,uint32_t hold_ms)
{
    if (index!=profile_count) return "PROFILE_INDEX";
    if (rpm< -166 || rpm>166) return "PROFILE_SPEED_RANGE";
    profile_last_rpm=rpm; profile_total+=hold_ms; ++profile_count;
    return NULL;
}
void motor_service_profile_status(unsigned *count,uint32_t *total) { *count=profile_count; *total=profile_total; }
const char *motor_service_mode_prepare_profile(const MotorSettling *b,unsigned count)
{ (void)b; profile_prepared=count; return count==profile_count ? NULL : "PROFILE_COUNT"; }
const char *motor_service_mode_start(void) { return NULL; }
const char *motor_service_mode_stop(void) { ++stops; return NULL; }
const char *motor_service_mode_end(void) { return NULL; }
const char *motor_service_recover_transport(void) { return NULL; }
const char *motor_service_fault_disable(uint8_t node,MotorInitReport *out) { (void)node; (void)out; return NULL; }
const char *motor_service_initialize(uint8_t node,const MotorInitSettings *settings,MotorInitReport *out)
{ (void)node; (void)settings; (void)out; return NULL; }
const char *motor_service_detect(MotorDetection *out) { (void)out; return NULL; }
static uint8_t selected_node;
const char *motor_service_bus_scan(MotorBusNode *nodes,unsigned *count)
{ nodes[0]=(MotorBusNode){4,5}; nodes[1]=(MotorBusNode){6,127}; *count=2; return NULL; }
const char *motor_service_select_node(uint8_t node) { selected_node=node; return node==4 ? NULL : "BUS_SCAN_FIRST"; }
const char *motor_service_apply_node(uint8_t old,uint8_t next,MotorDetection *out)
{ (void)old; (void)next; (void)out; return NULL; }
const char *motor_service_save_node(uint8_t node,MotorDetection *out) { (void)node; (void)out; return NULL; }

static unsigned aq_commands;

static bool qualification(const char *verb, unsigned length, uint32_t id, const char *fields)
{
    assert(length == 7 && !memcmp(verb,"AQ_OPEN",length));
    assert(id == 12 && !strcmp(fields,",5"));
    ++aq_commands;
    return true;
}

static void service_optional(void)
{
    for (unsigned i=0; i<12; ++i) studio_observation_poll();
}

int main(void)
{
    studio_set_realtime_output(required);
    studio_dispatch("MODE_STATUS,1");
    service_optional();
    assert(replies==1 && !offered && !stops);
    studio_set_observation_output(optional);

    /* Mandatory replies are immediate. A missed slot defers the same
     * snapshot rather than erasing it or encoding in the command path. */
    studio_dispatch("MODE_STATUS,2,13");
    assert(replies==2 && !offered && !stops);
    time_available=false;
    service_optional();
    clock_us+=1000;
    assert(!offered);
    time_available=true;
    studio_observation_poll();
    assert(!offered);
    service_optional();
    assert(offered==1 && strlen(optional_line)==127);
    assert(!strncmp(optional_line,"STUDIO_TEL,1,0000000d00000000",29));
    assert(!strncmp(optional_line+39,"0000000100000064",16));
    studio_dispatch("MODE_STATUS,3,13");
    service_optional();
    assert(replies==3 && offered==1); /* rate limit */

    clock_us+=250000;
    optional_ready=false;
    studio_dispatch("MODE_STATUS,4,13");
    service_optional();
    assert(replies==4 && offered==2 && !stops);
    clock_us+=250000;
    optional_ready=true;
    time_available=false;
    studio_dispatch("MODE_STATUS,5,13");
    service_optional();
    assert(replies==5 && offered==2 && !stops);
    clock_us+=250000;
    time_available=true;
    studio_dispatch("MODE_STATUS,6,13");
    service_optional();
    assert(replies==6 && offered==3 && !stops);
    assert(!strncmp(optional_line,"STUDIO_TEL,1,0000000d00000003",29));
    assert(!strcmp(optional_line + strlen(optional_line) - 4,"0002"));

    studio_dispatch("MODE_STATUS,7,13bad");
    assert(replies==7 && offered==3);
    studio_dispatch("MODE_STOP,8");
    assert(replies==8 && stops==1);
    required_ready=false;
    studio_dispatch("MODE_STATUS,9,13");
    assert(replies==9 && stops==2 && offered==3);
    realtime=false;
    mode.state=6;
    /* One terminal snapshot precedes the same-token summary. */
    studio_dispatch("MODE_STATUS,10,13");
    service_optional();
    assert(offered==5);
    assert(!strcmp(optional_line,"STUDIO_TEL_END,token=13,attempted=5,dropped=2,slot_wait=24,superseded=1,uart_rejected=1"));
    service_optional();
    assert(offered==5);
    studio_dispatch("HELLO,11");
    studio_set_acquisition_handler(qualification);
    realtime=true;
    required_ready=true;
    unsigned before = replies;
    studio_dispatch("AQ_OPEN,12,5");
    assert(!aq_commands && replies==before+1);
    realtime=false;
    studio_dispatch("AQ_OPEN,12,5");
    assert(aq_commands==1 && replies==before+1);
    studio_set_acquisition_handler(NULL);
    /* Dynamic recording uses the already acquired group, not host status
     * timing. Repeated polling does not duplicate a cached sample. */
    mode.mode=1; mode.state=3; mode.step=1;
    studio_dispatch("MODE_STATUS,13,99,20");
    unsigned first=offered;
    service_optional();
    assert(offered==first);
    dynamic_count=1;
    dynamic_sample=(MotorObservation){.node=5,.mode=1,.state=3,.step=1,
        .now_us=clock_us,.position_us=clock_us-20,.velocity_us=clock_us-10,
        .voltage_us=clock_us,.position=-4,.velocity=2};
    service_optional();
    assert(offered==first+1);
    assert(!strncmp(optional_line,"STUDIO_TEL,1,0000006300000000",29));
    service_optional();
    assert(offered==first+1);
    dynamic_count=3;
    dynamic_sample.now_us+=100000;
    service_optional();
    assert(offered==first+2);
    assert(!strncmp(optional_line,"STUDIO_TEL,1,0000006300000002",29));
    assert(!strcmp(optional_line+strlen(optional_line)-4,"0001"));
    dynamic_count=4;
    dynamic_sample.now_us+=50000;
    optional_ready=false;
    service_optional();
    assert(offered==first+3 && stops==2);
    optional_ready=true;
    mode.state=5;
    studio_dispatch("MODE_STATUS,14,99,20");
    service_optional();
    assert(offered==first+4);
    assert(!strcmp(optional_line,"STUDIO_TEL_END,token=99,attempted=4,dropped=2,slot_wait=0,superseded=1,uart_rejected=1"));
    service_optional();
    assert(offered==first+4);
    /* Current and PWM: one extra line after the frame, only on request and
     * only when the firmware actually read them. */
    assert(!auxiliary_requests && !auxiliary_enabled);
    mode.state=3;
    dynamic_count=0;
    studio_dispatch("MODE_STATUS,15,77,20,1");
    assert(auxiliary_enabled && auxiliary_requests==1);
    unsigned extra=offered;
    dynamic_count=1;
    dynamic_sample=(MotorObservation){.node=5,.mode=1,.state=3,.step=1,
        .now_us=clock_us,.position_us=clock_us-20,.velocity_us=clock_us-10,
        .voltage_us=clock_us,.current_us=clock_us-6,.pwm_us=clock_us-3,
        .position=-4,.velocity=2,.current=-2,.pwm=300};
    service_optional();
    assert(offered==extra+2 && strlen(optional_line)==73);
    assert(!strncmp(optional_line,"STUDIO_AUX,1,0000004d000000000501",33));
    assert(!strcmp(optional_line+strlen(optional_line)-24,"0000000600000003fffe012c"));
    /* Real order: both are read after the group stamp (the voltage read). */
    dynamic_count=2;
    dynamic_sample.now_us+=50000;
    dynamic_sample.voltage_us=dynamic_sample.now_us;
    dynamic_sample.current_us=dynamic_sample.now_us+1200;
    dynamic_sample.pwm_us=dynamic_sample.now_us+2400;
    service_optional();
    assert(offered==extra+4);
    assert(!strcmp(optional_line+strlen(optional_line)-24,"000004b000000000fffe012c"));
    studio_dispatch("MODE_STATUS,16,77,20");
    assert(!auxiliary_enabled);
    studio_dispatch("MODE_STATUS,17,77,20,2");
    assert(!auxiliary_enabled && auxiliary_requests==1);
    /* Custom Mode 3 table: loaded step by step, selected by a step count on
     * Prepare, refused while a 2 ms stream owns the bus. */
    studio_dispatch("PROFILE_CLEAR,18");
    studio_dispatch("PROFILE_STEP,19,0,-30,1500");
    assert(profile_count==1 && profile_last_rpm==-30 && profile_total==1500);
    studio_dispatch("PROFILE_STEP,20,1,0,1000");
    assert(profile_count==2 && profile_last_rpm==0 && profile_total==2500);
    studio_dispatch("PROFILE_STEP,21,1,10,1000");   /* wrong index */
    studio_dispatch("PROFILE_STEP,22,2,167,1000");   /* too fast */
    studio_dispatch("PROFILE_STEP,23,2,10");        /* malformed: no reply */
    assert(profile_count==2);
    studio_dispatch("MODE_PREPARE,24,3,1200,3,20");
    assert(!profile_prepared);
    studio_dispatch("MODE_PREPARE,25,3,1200,3,20,2");
    assert(profile_prepared==2);
    realtime=true;
    before=replies;
    studio_dispatch("PROFILE_STEP,26,2,10,1000");
    assert(profile_count==2 && replies==before+1);
    realtime=false;
    puts("Studio observation framing, deferral, backpressure, Stop and terminal accounting passed");
    studio_dispatch("BUS_SCAN,31");
    studio_dispatch("SELECT_NODE,32,4");
    studio_dispatch("SELECT_NODE,33,5");
    studio_dispatch("SELECT_NODE,34");          /* malformed: no reply, no call */
    assert(selected_node==5);
    studio_dispatch("SYNC_CLEAR,35,4000,4");
    studio_dispatch("SYNC_ADD,36,4,-1000,24,1000,2000,3503,100,1000,1,1500,2048");
    studio_dispatch("SYNC_STATUS,37,0");
    return 0;
}

/* Group protocol is exercised separately by the motor bus simulator. */
bool motor_service_sync_active(void) { return false; }
const char *motor_service_sync_clear(uint32_t d,uint32_t period) { assert(d==4000 && period==4); return NULL; }
const char *motor_service_sync_axis(uint8_t n,int32_t o,const MotorInitSettings *s,uint32_t max_rpm,uint32_t tracking_limit) {
    (void)max_rpm; (void)tracking_limit;
    assert(n==4 && o==-1000 && s->nominal_voltage==24 && s->producer==1000 &&
        s->consumer_timeout==2000 && s->current_limit==3503 && s->profile_velocity==100 &&
        s->profile_acceleration==1000 && s->pending_clearance_confirmed==1);
    return NULL;
}
const char *motor_service_sync_prepare(void) { return NULL; }
const char *motor_service_sync_start(void) { return NULL; }
const char *motor_service_sync_stop(void) { return NULL; }
void motor_service_sync_status(unsigned i,MotorSyncStatus *out) { (void)i; *out=(MotorSyncStatus){.reason="NONE"}; }

/* Default mock: no synchronization finalization in progress. */
bool motor_service_sync_finalizing(void)
{
    return false;
}
