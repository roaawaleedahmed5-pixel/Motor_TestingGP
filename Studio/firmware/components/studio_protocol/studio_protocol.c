#include "studio_protocol.h"
#include "motor_service.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>

static bool (*realtime_output)(const char *);
void studio_set_realtime_output(bool (*enqueue)(const char *))
{
    realtime_output=enqueue;
}

static bool (*observation_output)(const char *);
static uint32_t observation_token, observation_sequence;
static uint16_t observation_drops;
static int64_t next_observation_us;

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

static void send_observation(uint32_t token)
{
    MotorObservation s;
    if (!observation_output || !token || !motor_service_observation(&s)) return;
    if (s.now_us<next_observation_us) return;
    next_observation_us=s.now_us+200000;
    if (observation_token!=token) {
        observation_sequence=0;
        observation_drops=0;
        observation_token=token;
    }
    if (!motor_service_observation_slot(s.now_us)) {
        ++observation_sequence;
        if (observation_drops!=UINT16_MAX) ++observation_drops;
        return;
    }
    char line[136]="STUDIO_TEL,1,";
    char *p=line+sizeof("STUDIO_TEL,1,")-1U;
    hex_field(&p,token,8); hex_field(&p,observation_sequence++,8);
    hex_field(&p,s.node,2); hex_field(&p,s.mode,2); hex_field(&p,s.state,2);
    hex_field(&p,s.step,4);
    hex_field(&p,(uint32_t)((uint64_t)s.now_us>>32),8);
    hex_field(&p,(uint32_t)s.now_us,8);
    hex_field(&p,age_us(s.now_us,s.position_us),8);
    hex_field(&p,age_us(s.now_us,s.velocity_us),8);
    hex_field(&p,age_us(s.now_us,s.status_us),8);
    hex_field(&p,age_us(s.now_us,s.voltage_us),8);
    hex_field(&p,age_us(s.now_us,s.reference_us),8);
    hex_field(&p,(uint32_t)s.position,8); hex_field(&p,(uint16_t)s.velocity,4);
    hex_field(&p,s.statusword,4); hex_field(&p,s.voltage,4);
    hex_field(&p,(uint32_t)s.reference,8);
    hex_field(&p,observation_drops,4);
    *p=0;
    if (!observation_output(line) && observation_drops!=UINT16_MAX) ++observation_drops;
}

static void finish_observation(uint32_t token)
{
    if (!observation_output || !token || token!=observation_token) return;
    char line[100];
    (void)snprintf(line,sizeof line,"STUDIO_TEL_END,token=%" PRIu32 ",attempted=%" PRIu32 ",dropped=%u",
                   token,observation_sequence,(unsigned)observation_drops);
    if (observation_output(line)) observation_token=0;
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

void studio_dispatch(const char *line)
{
    const char *comma = strchr(line, ',');
    if (!comma) return;
    size_t len = (size_t)(comma - line);
    const char *p = comma + 1;
    uint32_t id = 0, a = 0, b = 0;
    if (!decimal(&p, &id) || !id) return;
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
    uint32_t token=0;
    if (status && observation_output && *p==',') {
        ++p;
        if (!decimal(&p,&token) || !token) return;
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
        else if(!e && status) send_observation(token);
        return;
    }
    if (apply || save || init || prepare || fault_disable) {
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
    if (*p || !(hello || detect || recover || fault_disable || apply || save || init || prepare || start || stop || status || end)) return;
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
    if (prepare || start || stop || status || end) {
        const char *e=prepare?motor_service_mode_prepare((uint8_t)a,(a==1 || a==3)?&settling:NULL):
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
        if (!e && status && token) {
            if(s.state==5 || s.state==6 || s.state==7) finish_observation(token);
            else send_observation(token);
        }
        return;
    }
    if (!init) {
        const char *e=motor_service_mode_end();
        if (e) { printf("STUDIO,3,%" PRIu32 ",ERR,%s\n",id,e); fflush(stdout); return; }
    }
    if (hello) {
        if(observation_output)
            printf("STUDIO_CAP,3,%" PRIu32 ",MODE_OBSERVE1\n",id);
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
