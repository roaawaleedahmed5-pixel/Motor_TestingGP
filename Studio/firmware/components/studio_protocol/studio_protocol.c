#include "studio_protocol.h"
#include "motor_service.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>

static bool (*acquisition_handler)(const char *, unsigned, uint32_t, const char *);

void studio_set_acquisition_handler(bool (*handler)(const char *, unsigned, uint32_t, const char *))
{
    acquisition_handler = handler;
}

static bool (*realtime_output)(const char *);
void studio_set_realtime_output(bool (*enqueue)(const char *))
{
    realtime_output=enqueue;
}

static bool (*observation_output)(const char *);
static uint32_t observation_token, observation_sequence, finished_token;
static uint16_t observation_drops, slot_waits, superseded, uart_rejected;
static int64_t next_observation_us;
static bool summary_pending;
static bool dynamic_enabled, dynamic_terminal;
/* Optional second line with current and PWM for the frame just sent. */
static bool auxiliary_pending;
static char auxiliary_line[80];
static const uint8_t observation_widths[]={8,8,2,2,2,4,8,8,8,8,8,8,8,8,4,4,4,8,4};
static struct {
    MotorObservation sample;
    uint32_t sequence, fields[sizeof observation_widths];
    unsigned offset, field;
    bool active;
    char line[128];
} pending_observation;

void studio_set_observation_output(bool (*enqueue_optional)(const char *))
{
    observation_output=enqueue_optional;
}

/* Fixed-width hexadecimal avoids stdio in the timed dispatch path. */
static void hex_field(char **out, uint32_t value, unsigned digits)
{
    static const char hex[]="0123456789abcdef";
    while (digits) {
        --digits;
        *(*out)++=hex[(value>>(4U*digits))&15U];
    }
}

static uint32_t age_us(int64_t now, int64_t acquired)
{
    if (acquired<=0 || acquired>now || now-acquired>=UINT32_MAX) return UINT32_MAX;
    return (uint32_t)(now-acquired);
}

static void increment(uint16_t *counter)
{
    if (*counter!=UINT16_MAX) ++*counter;
}

static void drop_observation(uint16_t *cause)
{
    increment(cause);
    increment(&observation_drops);
    pending_observation.active=false;
}

static void queue_observation(const MotorObservation *s, uint32_t sequence)
{
    pending_observation.sample=*s;
    pending_observation.sequence=sequence;
    pending_observation.active=true;
    pending_observation.field=0;
    pending_observation.offset=0;
}

static void add_drops(uint16_t *counter, uint32_t count)
{
    *counter=count>(uint32_t)(UINT16_MAX-*counter) ? UINT16_MAX :
        (uint16_t)(*counter+count);
}

/* Single latest-sample mailbox, not a backlog. Sequence counts actual
 * complete acquisitions, so skipped groups and UART rejection remain visible. */
static void poll_dynamic_observation(void)
{
    if (!dynamic_enabled || pending_observation.active || summary_pending) return;
    MotorObservation s;
    uint32_t count;
    if (motor_service_dynamic_observation(&s,&count) && count>observation_sequence &&
        (dynamic_terminal || s.now_us>=next_observation_us)) {
        uint32_t skipped=count-observation_sequence-1U;
        add_drops(&observation_drops,skipped);
        add_drops(&superseded,skipped);
        observation_sequence=count;
        next_observation_us=s.now_us+50000;
        queue_observation(&s,count-1U);
    } else if (dynamic_terminal) {
        dynamic_enabled=false;
        summary_pending=true;
    }
}

static void send_observation(uint32_t token, bool terminal, bool dynamic)
{
    if (!observation_output) return;
    if (!token) {
        if (dynamic_enabled) pending_observation.active=false;
        dynamic_enabled=dynamic_terminal=false;
        return;
    }
    if (token==finished_token) return;
    if (observation_token!=token) {
        observation_sequence=0;
        observation_drops=slot_waits=superseded=uart_rejected=0;
        next_observation_us=0;
        pending_observation.active=false;
        auxiliary_pending=false;
        summary_pending=false;
        dynamic_enabled=dynamic_terminal=false;
        observation_token=token;
    }
    if (summary_pending) return;
    if (dynamic) {
        dynamic_enabled=true;
        dynamic_terminal=terminal;
        return; /* formatting and sample lookup only in optional poll */
    }
    dynamic_enabled=dynamic_terminal=false;
    MotorObservation s;
    if (motor_service_observation(&s) && (terminal || s.now_us>=next_observation_us)) {
        if (pending_observation.active) drop_observation(&superseded);
        next_observation_us=s.now_us+200000;
        queue_observation(&s,observation_sequence++);
    }
    summary_pending=terminal;
}

static void start_observation_frame(void)
{
    const MotorObservation *s=&pending_observation.sample;
    const uint32_t fields[]={
        observation_token,pending_observation.sequence,s->node,s->mode,s->state,s->step,
        (uint32_t)((uint64_t)s->now_us>>32),(uint32_t)s->now_us,
        age_us(s->now_us,s->position_us),age_us(s->now_us,s->velocity_us),
        age_us(s->now_us,s->status_us),age_us(s->now_us,s->voltage_us),
        age_us(s->now_us,s->reference_us),(uint32_t)s->position,(uint16_t)s->velocity,
        s->statusword,s->voltage,(uint32_t)s->reference,observation_drops
    };
    memcpy(pending_observation.fields,fields,sizeof fields);
    memcpy(pending_observation.line,"STUDIO_TEL,1,",sizeof("STUDIO_TEL,1,")-1U);
    pending_observation.offset=sizeof("STUDIO_TEL,1,")-1U;
}

static void queue_auxiliary(void)
{
    const MotorObservation *s=&pending_observation.sample;
    if (s->current_us<=0 || s->pwm_us<=0) return;
    /* These are read after the group is stamped (now_us is its voltage read),
     * so this line carries its own later stamp. Ages must never be negative. */
    int64_t stamp=s->now_us;
    if (s->current_us>stamp) stamp=s->current_us;
    if (s->pwm_us>stamp) stamp=s->pwm_us;
    char *out=auxiliary_line;
    memcpy(out,"STUDIO_AUX,1,",sizeof("STUDIO_AUX,1,")-1U);
    out+=sizeof("STUDIO_AUX,1,")-1U;
    hex_field(&out,observation_token,8);
    hex_field(&out,pending_observation.sequence,8);
    hex_field(&out,s->node,2);
    hex_field(&out,s->mode,2);
    hex_field(&out,(uint32_t)((uint64_t)stamp>>32),8);
    hex_field(&out,(uint32_t)stamp,8);
    hex_field(&out,age_us(stamp,s->current_us),8);
    hex_field(&out,age_us(stamp,s->pwm_us),8);
    hex_field(&out,(uint16_t)s->current,4);
    hex_field(&out,(uint16_t)s->pwm,4);
    *out=0;
    auxiliary_pending=true;
}

void studio_observation_poll(void)
{
    if (auxiliary_pending) {
        /* One attempt only; a rejected optional line is never retried. */
        auxiliary_pending=false;
        (void)observation_output(auxiliary_line);
        return;
    }
    poll_dynamic_observation();
    if (pending_observation.active) {
        if (!motor_service_observation_slot()) {
            increment(&slot_waits);
            return;
        }
        if (!pending_observation.offset) {
            start_observation_frame();
            return;
        }
        unsigned i=pending_observation.field;
        if (i==sizeof observation_widths) {
            if (observation_output(pending_observation.line)) {
                pending_observation.active=false;
                queue_auxiliary();
            }
            else drop_observation(&uart_rejected);
            return;
        }
        /* At most four fields per scheduler opportunity. UART enqueue is a
         * separate opportunity and all formatting uses the stored acquisition. */
        char *out=pending_observation.line+pending_observation.offset;
        for (unsigned n=0; n<4 && i<sizeof observation_widths; ++n,++i)
            hex_field(&out,pending_observation.fields[i],observation_widths[i]);
        *out=0;
        pending_observation.field=i;
        pending_observation.offset=(unsigned)(out-pending_observation.line);
    } else if (summary_pending && !motor_service_realtime()) {
        char *line=pending_observation.line;
        (void)snprintf(line,sizeof pending_observation.line,"STUDIO_TEL_END,token=%" PRIu32 ",attempted=%" PRIu32
                       ",dropped=%u,slot_wait=%u,superseded=%u,uart_rejected=%u",
                       observation_token,observation_sequence,(unsigned)observation_drops,
                       (unsigned)slot_waits,(unsigned)superseded,(unsigned)uart_rejected);
        if (observation_output(line)) {
            finished_token=observation_token;
            summary_pending=false;
        }
    }
}

static bool decimal(const char **p, uint32_t *value)
{
    uint32_t n = 0;
    if (**p < '0' || **p > '9') return false;
    while (**p >= '0' && **p <= '9') {
        uint32_t digit = (uint32_t)(**p - '0');
        if (n > (UINT32_MAX - digit) / 10U) return false;
        n = n * 10U + digit;
        ++*p;
    }
    *value = n;
    return true;
}

/* One bounded reply per request, including during the group stream. */
static bool sync_dispatch(const char *line,size_t len,uint32_t id,const char *p)
{
    bool clear=len==10 && !memcmp(line,"SYNC_CLEAR",len);
    bool add=len==8 && !memcmp(line,"SYNC_ADD",len);
    bool prepare=len==12 && !memcmp(line,"SYNC_PREPARE",len);
    bool start=len==10 && !memcmp(line,"SYNC_START",len);
    bool stop=len==9 && !memcmp(line,"SYNC_STOP",len);
    bool status=len==11 && !memcmp(line,"SYNC_STATUS",len);
    if(!(clear || add || prepare || start || stop || status)) {
        if(!motor_service_sync_active()) return false;
        char reply[96];
        snprintf(reply,sizeof reply,"STUDIO,3,%" PRIu32 ",ERR,MODE_RUNNING",id);
        if(motor_service_realtime()) {
            if(!realtime_output || !realtime_output(reply)) motor_service_signal_stop();
        } else { puts(reply); fflush(stdout); }
        return true;
    }
    const char *e=NULL;
    uint32_t a=0,period_ms=MOTION_GROUP_FAST_PERIOD_MS;
    if(clear || add || status) {
        if(*p++!=',' || !decimal(&p,&a)) e="SYNC_ARGUMENT";
    }
    if(!e && clear && *p==',') {
        ++p; if(!decimal(&p,&period_ms)) e="SYNC_ARGUMENT";
    }
    if(!e && add) {
        uint32_t magnitude=0, max_rpm=0, tracking_limit=0;
        bool negative=false;
        MotorInitSettings settings={0};
        if(*p++!=',') e="SYNC_ARGUMENT";
        else {
            if(*p=='-') { negative=true; ++p; }
            if(!decimal(&p,&magnitude) || magnitude>INT32_MAX || a<1 || a>126)
                e="SYNC_ARGUMENT";
        }
        uint32_t *fields[]={&settings.nominal_voltage,&settings.producer,&settings.consumer_timeout,
            &settings.current_limit,&settings.profile_velocity,&settings.profile_acceleration,
            &settings.pending_clearance_confirmed,&max_rpm,&tracking_limit};
        for(unsigned i=0;!e && i<sizeof fields/sizeof fields[0];++i)
            if(*p++!=',' || !decimal(&p,fields[i])) e="SYNC_ARGUMENT";
        if(!e && strcmp(p,",READ_GAINS")==0) {
            settings.configure_gains=2;
            p += strlen(p);
        } else if(!e && *p==',') {
            uint32_t *gains[]={
                &settings.velocity_kp,
                &settings.velocity_ti_ms,
                &settings.position_kp
            };
            settings.configure_gains=1;
            for(unsigned i=0;!e && i<3;++i)
                if(*p++!=',' || !decimal(&p,gains[i]))
                    e="SYNC_GAIN_ARGUMENT";
            if(!e && (settings.velocity_kp>10000 ||
                settings.velocity_ti_ms<2 ||
                settings.velocity_ti_ms>2000 ||
                settings.position_kp<60 ||
                settings.position_kp>30000))
                e="SYNC_GAIN_RANGE";
        }
        if(!e && (*p || settings.pending_clearance_confirmed>1)) e="SYNC_ARGUMENT";
        if(!e) e=motor_service_sync_axis((uint8_t)a,negative?-(int32_t)magnitude:(int32_t)magnitude,&settings,max_rpm,tracking_limit);
    } else if(!e) {
        if(*p) e="SYNC_ARGUMENT";
        else if(clear) e=motor_service_sync_clear(a,period_ms);
        else if(prepare) e=motor_service_sync_prepare();
        else if(start) e=motor_service_sync_start();
        else if(stop) e=motor_service_sync_stop();
        else if(status && a>=MOTOR_BUS_MAX_NODES) e="SYNC_ARGUMENT";
    }
    char reply[160];
    if(e) snprintf(reply,sizeof reply,"STUDIO,3,%" PRIu32 ",ERR,%s",id,e);
    else {
        MotorSyncStatus r={0};
        motor_service_sync_status(status?a:0,&r);
        snprintf(reply,sizeof reply,"STUDIO,3,%" PRIu32 ",SYNC_STATE,%u,%u,%u,%" PRIu32 ",%" PRIu32 ",%u,%" PRId32 ",%" PRId32 ",%u,%u,%u,%s,%" PRId32,
            id,(unsigned)r.state,r.count,r.prepared,r.cycles,r.total,(unsigned)r.node,
            r.target,r.actual,(unsigned)r.statusword,(unsigned)r.feedback_valid,
            (unsigned)r.disable_verified,r.reason,r.reference);
    }
    if(motor_service_realtime() || motor_service_sync_finalizing()) {
        if(!realtime_output || !realtime_output(reply)) motor_service_signal_stop();
    } else { puts(reply); fflush(stdout); }
    return true;
}

bool studio_dispatch_finalization_status(const char *line)
{
    if (!motor_service_sync_finalizing()) return false;
    if (strncmp(line,"SYNC_STATUS,",12)) return false;

    const char *p=line+12;
    uint32_t id=0;
    if (!decimal(&p,&id) || !id) return false;

    return sync_dispatch(line,11,id,p);
}

void studio_dispatch(const char *line)
{
    const char *comma = strchr(line, ',');
    if (!comma) return;
    size_t len = (size_t)(comma - line);
    const char *p = comma + 1;
    uint32_t id = 0, a = 0, b = 0;
    if (!decimal(&p, &id) || !id) return;
    if(sync_dispatch(line,len,id,p)) return;
    bool hello = len == 5 && !memcmp(line, "HELLO", len);
    bool detect = len == 6 && !memcmp(line, "DETECT", len);
    bool recover = len == 11 && !memcmp(line, "CAN_RECOVER", len);
    bool fault_disable = len == 13 && !memcmp(line, "FAULT_DISABLE", len);
    bool apply = len == 10 && !memcmp(line, "APPLY_NODE", len);
    bool save = len == 9 && !memcmp(line, "SAVE_NODE", len);
    bool init = len == 10 && !memcmp(line, "MOTOR_INIT", len);
    bool prepare = len == 12 && !memcmp(line,"MODE_PREPARE",len);
    bool start = len == 10 && !memcmp(line,"MODE_START",len);
    bool stop = len == 9 && !memcmp(line,"MODE_STOP",len);
    bool status = len == 11 && !memcmp(line,"MODE_STATUS",len);
    bool end = len == 8 && !memcmp(line,"MODE_END",len);
    bool profile_clear = len == 13 && !memcmp(line,"PROFILE_CLEAR",len);
    bool profile_step = len == 12 && !memcmp(line,"PROFILE_STEP",len);
    bool scan = len == 8 && !memcmp(line,"BUS_SCAN",len);
    bool select = len == 11 && !memcmp(line,"SELECT_NODE",len);
    uint32_t token=0;
    bool dynamic=false, auxiliary=false;
    if (status && observation_output && *p==',') {
        ++p;
        if (!decimal(&p,&token) || !token) return;
        if (*p==',') {
            uint32_t rate=0;
            ++p;
            if (!decimal(&p,&rate) || rate!=20) return;
            if (*p==',') {
                uint32_t extra=0;
                ++p;
                if (!decimal(&p,&extra) || extra!=1) return;
                auxiliary=true;
            }
            if (*p) return;
            dynamic=true;
        }
    }
    if (motor_service_realtime()) {
        char reply[160];
        const char *e=NULL;
        if(*p || !(status || stop || end)) e="MODE_RUNNING";
        else if(stop) e=motor_service_mode_stop();
        else if(end) e=motor_service_mode_end();
        if(e) snprintf(reply,sizeof reply,"STUDIO,3,%" PRIu32 ",ERR,%s",id,e);
        else {
            MotorModeStatus s={0};
            motor_service_mode_status(&s);
            snprintf(reply,sizeof reply,"STUDIO,3,%" PRIu32 ",MODE_STATE,%u,%u,%u,%u,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%s",
                id,(unsigned)s.state,(unsigned)s.mode,s.step,s.total,
                s.position,s.velocity,s.statusword,s.reason);
        }
        if(!realtime_output || !realtime_output(reply)) motor_service_signal_stop();
        else if(!e && status) send_observation(token,false,false);
        return;
    }
    if (acquisition_handler && acquisition_handler(line, (unsigned)len, id, p)) return;
    if (profile_clear || profile_step) {
        /* Loads the custom Mode 3 table; does not end the motor session. */
        uint32_t index=0, speed=0, hold=0;
        uint32_t node=0, max_rpm=0;
        bool configured=false;

        if (profile_clear && *p==',') {
            ++p;
            if (!decimal(&p,&node) || !node || node>126 ||
                *p++ != ',' || !decimal(&p,&max_rpm)) return;
            configured=true;
        }
        bool reverse=false;
        if (profile_step) {
            if (*p++ != ',' || !decimal(&p,&index) || *p++ != ',') return;
            if (*p=='-') { reverse=true; ++p; }
            if (!decimal(&p,&speed) || speed>MOTOR_CANOPEN_MAX_RPM || *p++ != ',' || !decimal(&p,&hold)) return;
        }
        if (*p) return;
        const char *e=profile_clear ?
            (configured ?
                motor_service_profile_configure((uint8_t)node,max_rpm) :
                motor_service_profile_clear()) :
            motor_service_profile_step((unsigned)index,reverse ? -(int32_t)speed : (int32_t)speed,hold);
        unsigned count=0;
        uint32_t total=0;
        motor_service_profile_status(&count,&total);
        if (e) printf("STUDIO,3,%" PRIu32 ",ERR,%s\n",id,e);
        else printf("STUDIO,3,%" PRIu32 ",PROFILE,%u,%" PRIu32 "\n",id,count,total);
        fflush(stdout);
        return;
    }
    if (apply || save || init || prepare || fault_disable || select) {
        if (*p++ != ',' || !decimal(&p, &a) || a < 1 || a > 126) return;
        if (apply && (*p++ != ',' || !decimal(&p, &b) || b < 1 || b > 126)) return;
    }
    MotorSettling settling = {0};
    if (prepare && (a==1 || a==3)) {
        if (*p++ != ',' || !decimal(&p,&settling.timeout_ms) ||
            *p++ != ',' || !decimal(&p,&settling.samples) ||
            *p++ != ',' || !decimal(&p,&settling.interval_ms)) {
            printf("STUDIO,3,%" PRIu32 ",ERR,SETTLING_SETTINGS_REQUIRED\n",id);
            fflush(stdout);
            return;
        }
    }
    /* Optional step count selects the staged custom Mode 3 table. */
    uint32_t profile_count=0;
    if (prepare && a==3 && *p==',') {
        ++p;
        if (!decimal(&p,&profile_count) || !profile_count) return;
    }
    MotorInitSettings settings = {0};
    if (init) {
        uint32_t *fields[] = {&settings.producer, &settings.consumer_timeout,
            &settings.current_limit, &settings.profile_velocity, &settings.profile_acceleration};
        for (size_t i = 0; i < sizeof fields / sizeof fields[0]; ++i)
            if (*p++ != ',' || !decimal(&p, fields[i])) return;
        if(*p==',') {
            ++p;
            if(!decimal(&p,&settings.pending_clearance_confirmed) ||
                settings.pending_clearance_confirmed>1) return;
            if(*p==',') {
                ++p;
                if(!decimal(&p,&settings.nominal_voltage) ||
                   (settings.nominal_voltage!=24 && settings.nominal_voltage!=36)) return;
            }
        }
    }
    if (*p || !(hello || detect || recover || fault_disable || apply || save || init || prepare || start || stop || status || end || scan || select)) return;
    if(fault_disable) {
        MotorInitReport r={0};
        const char *e=motor_service_fault_disable((uint8_t)a,&r);
        if(e) {
            motor_service_report_transport();
            printf("STUDIO,3,%" PRIu32 ",ERR,%s\n",id,e);
        } else printf("STUDIO,3,%" PRIu32 ",FAULT_DISABLED\n",id);
        fflush(stdout);
        return;
    }
    if (prepare || end) {
        if (dynamic_enabled) pending_observation.active=false;
        dynamic_enabled=dynamic_terminal=false;
        auxiliary_pending=false;
        motor_service_dynamic_auxiliary(false);
    }
    /* Follows the host's latest status request; off when it is not recording. */
    if (status) motor_service_dynamic_auxiliary(auxiliary);
    if (prepare || start || stop || status || end) {
        const char *e=prepare?(profile_count?
                motor_service_mode_prepare_profile(&settling,(unsigned)profile_count):
                motor_service_mode_prepare((uint8_t)a,(a==1 || a==3)?&settling:NULL)):
            start?motor_service_mode_start():stop?motor_service_mode_stop():
            end?motor_service_mode_end():NULL;
        MotorModeStatus s={0};
        if (e) printf("STUDIO,3,%" PRIu32 ",ERR,%s\n",id,e);
        else {
            motor_service_mode_status(&s);
            printf("STUDIO,3,%" PRIu32 ",MODE_STATE,%u,%u,%u,%u,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%s\n",
                id,(unsigned)s.state,(unsigned)s.mode,s.step,s.total,
                s.position,s.velocity,s.statusword,s.reason);
        }
        fflush(stdout);
        if (!e && status) send_observation(token,s.state==5 || s.state==6 || s.state==7,
            dynamic && (s.mode==1 || s.mode==3));
        return;
    }
    if (!init) {
        const char *e=motor_service_mode_end();
        if (e) { printf("STUDIO,3,%" PRIu32 ",ERR,%s\n",id,e); fflush(stdout); return; }
    }
    if (scan || select) {
        MotorBusNode nodes[MOTOR_BUS_MAX_NODES];
        unsigned count=0;
        const char *e=scan ? motor_service_bus_scan(nodes,&count) : motor_service_select_node((uint8_t)a);
        if (e) printf("STUDIO,3,%" PRIu32 ",ERR,%s\n",id,e);
        else if (select) printf("STUDIO,3,%" PRIu32 ",SELECTED,%u\n",id,(unsigned)a);
        else {
            printf("STUDIO,3,%" PRIu32 ",NODES,%u",id,count);
            for (unsigned i=0;i<count;++i) printf(",%u,%u",(unsigned)nodes[i].node,(unsigned)nodes[i].nmt);
            puts("");
        }
        fflush(stdout);
        return;
    }
    if (hello) {
        if (acquisition_handler)
            printf("STUDIO_CAP,3,%" PRIu32 ",AQ1\n",id);
        if(observation_output) {
            printf("STUDIO_CAP,3,%" PRIu32 ",MODE_OBSERVE1\n",id);
            printf("STUDIO_CAP,3,%" PRIu32 ",MODE_OBSERVE20\n",id);
            printf("STUDIO_CAP,3,%" PRIu32 ",MODE_OBSERVE_AUX1\n",id);
        }
        printf("STUDIO_CAP,3,%" PRIu32 ",MODE3_PROFILE1\n",id);
        printf("STUDIO_CAP,3,%" PRIu32 ",MODE3_CONFIG_LIMIT1\n",id);
        printf("STUDIO_CAP,3,%" PRIu32 ",BUS_SCAN1\n",id);
        printf("STUDIO_CAP,3,%" PRIu32 ",SYNC_GROUP5\n",id);
        printf("STUDIO_CAP,3,%" PRIu32 ",SYNC_GAINS1\n",id);
        printf("STUDIO,3,%" PRIu32 ",READY\n", id);
        fflush(stdout);
        return;
    }
    if (recover) {
        const char *e = motor_service_recover_transport();
        if (e) printf("STUDIO,3,%" PRIu32 ",ERR,%s\n", id, e);
        else printf("STUDIO,3,%" PRIu32 ",RECOVERED\n", id);
        fflush(stdout);
        return;
    }
    if (init) {
        MotorInitReport r = {0};
        const char *e = motor_service_initialize((uint8_t)a, &settings, &r);
        if (e) {
            motor_service_report_transport();
            printf("STUDIO,3,%" PRIu32 ",ERR,%s\n", id, e);
        } else {
            const uint32_t values[] = {r.node, r.nmt, r.mode, r.cw, r.sw, r.pwm, r.alarm,
                r.sync, r.cache, r.velocity_target, r.position, r.velocity, r.current,
                r.producer, r.consumer, r.current_limit, r.voltage,
                r.profile_velocity, r.profile_acceleration, r.disable_writes};
            printf("STUDIO,3,%" PRIu32 ",INITIALIZED", id);
            for (size_t i = 0; i < sizeof values / sizeof values[0]; ++i)
                printf(",%" PRIu32, values[i]);
            puts("");
        }
        fflush(stdout);
        return;
    }
    MotorDetection r = {0};
    const char *e = apply ? motor_service_apply_node((uint8_t)a, (uint8_t)b, &r) :
        save ? motor_service_save_node((uint8_t)a, &r) :
        motor_service_detect(&r);
    if (e) {
        motor_service_report_transport();
        printf("STUDIO,3,%" PRIu32 ",ERR,%s\n", id, e);
    } else {
        printf("STUDIO,3,%" PRIu32 ",OK,%u,%u,%u,%u,%u,%u,%u,%u\n",
            id, (unsigned)r.node, (unsigned)r.nmt, (unsigned)r.configured_node,
            (unsigned)r.controlword, (unsigned)r.statusword, (unsigned)r.mode,
            (unsigned)r.save_flag, (unsigned)r.phase);
    }
    fflush(stdout);
}
