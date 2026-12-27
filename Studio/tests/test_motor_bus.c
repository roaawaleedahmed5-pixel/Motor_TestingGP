/* Runs the real motor_service.c against simulated motors on one bus, with a
 * virtual clock. No CAN hardware. This checks logic, not a real motor. */
#include "motor_service.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    uint8_t node, nmt;
    bool silent, enabled_report, emergency, restart;
    int64_t next_heartbeat, next_status, extra_heartbeat;
    uint32_t cw, mode, target_velocity, target_position, producer, consumer, acceleration;
    double velocity, position;     /* raw rpm*10, counts */
    double overshoot;              /* extra rpm*10 the drive adds on its own */
    unsigned writes, velocity_reads;
    int velocity_noise_case, final_noise_case;
    uint32_t pdo_type, sync, pending_target, voltage, alarm;
    bool pending, drop_reply, target_not_reached;
    bool suppress_heartbeat, reject_disable;
    int64_t next_tpdo3;
} Motor;
static Motor motors[7];
static unsigned motor_count;
static int64_t clock_us=1000000;
static CanFrame queue[256];
static unsigned head, tail;
static double peak;
static bool group_sim;
static unsigned sync_count, rpdo_count, expected_group, controller_heartbeats;
static unsigned group_period_ms=2;
static MotorCanEvidence can_evidence;
static bool inject_ack_error;
static int64_t watchdog_expiry_us;
static unsigned watchdog_expirations;
static bool final_noise(const Motor *m)
{
    return m->final_noise_case && sync_count*group_period_ms>=5400 &&
        (m->final_noise_case>=2 || sync_count*group_period_ms<5700);
}

static void push(uint16_t id,uint8_t dlc,const uint8_t *data)
{
    CanFrame f={0};
    f.id=id; f.dlc=dlc; memcpy(f.data,data,dlc);
    queue[tail++%256]=f;
    assert(tail-head<256);
}
static uint32_t status_of(const Motor *m) {
    uint32_t sw=m->enabled_report || m->cw==15 || (group_sim && m->cw==7) ? 0x0437 :
        group_sim && (m->cw==6 || m->target_not_reached) ? 0x0434 : 0x0414;
    return m->target_not_reached ? (sw & ~0x0400U) : sw;
}
static void advance(int64_t us)
{
    clock_us+=us;

    if(watchdog_expiry_us && clock_us>=watchdog_expiry_us) {
        watchdog_expiry_us=0;

        for(unsigned i=0;i<expected_group;++i) {
            assert(motors[i].cw==0);
            motors[i].nmt=4;
            motors[i].alarm=0x20;
            ++watchdog_expirations;
        }
    }
    for (unsigned i=0;i<motor_count;++i) {
        Motor *m=&motors[i];
        double goal=m->cw==15 && m->mode==3 ? (double)(int32_t)m->target_velocity*10 : 0;
        if (goal && m->overshoot) goal+=goal>0 ? m->overshoot : -m->overshoot;
        double step=us*0.01;       /* 1000 rpm per second */
        m->velocity=m->velocity<goal-step ? m->velocity+step : m->velocity>goal+step ? m->velocity-step : goal;
        m->position+=m->velocity/600.0*32768*us/1e6;
        double speed=m->velocity<0 ? -m->velocity : m->velocity;
        if (speed>peak) peak=speed;
        if (m->silent) continue;
        uint8_t hb[1]; hb[0]=m->restart ? 0 : m->nmt;
        if (!m->suppress_heartbeat && clock_us>=m->next_heartbeat) { push(0x700+m->node,1,hb); m->next_heartbeat+=1000000; }
        if (m->extra_heartbeat && clock_us>=m->extra_heartbeat) { push(0x700+m->node,1,hb); m->extra_heartbeat+=1000000; }
        if (m->emergency) { uint8_t zero[8]={0}; push(0x80+m->node,8,zero); m->emergency=false; }
        if(group_sim && m->cw==15 && clock_us>=m->next_tpdo3) {
            uint32_t p=(uint32_t)(int32_t)m->position;
            uint8_t d[8]={0};
            if(final_noise(m)) { p+=m->final_noise_case==3?64:256; d[4]=m->final_noise_case==3?5:35; }
            for(unsigned k=0;k<4;++k) d[k]=(uint8_t)(p>>(8*k));
            push(0x380+m->node,8,d);
            m->next_tpdo3=clock_us+20000;
        }
        if (clock_us>=m->next_status) {
            uint32_t p=(uint32_t)(int32_t)m->position, sw=status_of(m);
            uint8_t d[6]; for (unsigned k=0;k<4;++k) d[k]=(uint8_t)(p>>(8*k));
            d[4]=(uint8_t)sw; d[5]=(uint8_t)(sw>>8);
            push(0x180+m->node,6,d); m->next_status+=100000;
        }
    }
}
static int64_t now_us(void) { if(group_sim) advance(1); return clock_us; }
static bool wait_until(int64_t t) { if(t>clock_us) advance(t-clock_us); return true; }
static void wait_step(void) { advance(500); }
static bool clean(void) { return true; }
static void report(void) {}
static void capture_can(MotorCanEvidence *out) { *out=can_evidence; }
static const char *ok(void) { head=tail; return NULL; }
static CanBackendResult receive_timed(CanFrame *f,int64_t *t)
{
    *t=clock_us;
    if (head==tail) return CAN_BACKEND_WOULD_BLOCK;
    *f=queue[head++%256];
    ++can_evidence.rx_frames; can_evidence.last_rx_id=f->id; can_evidence.last_rx_us=*t;
    return CAN_BACKEND_OK;
}
static CanBackendResult receive(void *c,CanFrame *f) { int64_t t; (void)c; return receive_timed(f,&t); }
static CanBackendResult send(void *c,const CanFrame *f)
{
    (void)c;
    ++can_evidence.tx_attempts; ++can_evidence.tx_ok;
    advance(150);
    if(group_sim && f->id==0x80) {
        assert(rpdo_count==expected_group);
        ++sync_count; rpdo_count=0;
        for(unsigned i=0;i<motor_count;++i) if(motors[i].pending) {
            Motor *m=&motors[i];
            assert(m->cw==15);
            m->target_position=m->pending_target;
            m->position=(int32_t)m->target_position;
            m->sync=1; m->pending=false;
        }
        return CAN_BACKEND_OK;
    }
    if(group_sim && f->id>0x500 && f->id<=0x57e) {
        for(unsigned i=0;i<motor_count;++i) if(f->id==0x500+motors[i].node) {
            Motor *m=&motors[i]; assert(m->cw==15 && !m->pending);
            m->pending=true; m->pending_target=0;
            for(unsigned k=0;k<4;++k) m->pending_target|=(uint32_t)f->data[k]<<(8*k);
            ++rpdo_count;
            if(m->drop_reply && inject_ack_error) ++can_evidence.ack;
            if(!m->drop_reply) {
                uint8_t d[6]={0};uint32_t pos=(uint32_t)(int32_t)m->position,sw=status_of(m);
                if(final_noise(m)) pos+=m->final_noise_case==3?64:256;
                for(unsigned k=0;k<4;++k) d[k]=(uint8_t)(pos>>(8*k));
                d[4]=(uint8_t)sw;d[5]=(uint8_t)(sw>>8);
                push(0x480+m->node,6,d);
            }
            return CAN_BACKEND_OK;
        }
        assert(!"unknown RPDO");
    }
    if (f->id==0x77f || f->id==0) {
        if(f->id==0x77f) {
            ++controller_heartbeats;
            if(group_sim) for(unsigned i=0;i<expected_group;++i)
                if(motors[i].nmt==4) assert(motors[i].cw==0);
        }
        for (unsigned i=0;i<motor_count;++i) {
            if (!f->id && f->data[1]==motors[i].node) motors[i].nmt=f->data[0]==1 ? 5 : 127;
            if(group_sim && f->id==0x77f && motors[i].nmt==4 && motors[i].alarm==0x20) {
                motors[i].nmt=5; motors[i].alarm=0;
            }
        }
        return CAN_BACKEND_OK;
    }
    Motor *m=NULL;
    for (unsigned i=0;i<motor_count;++i) if (f->id==0x600U+motors[i].node) m=&motors[i];
    assert(m);
    uint16_t index=(uint16_t)(f->data[1] | f->data[2]<<8);
    uint8_t d[8]={0}; memcpy(d+1,f->data+1,3);
    uint32_t v=0;
    if (f->data[0]!=0x40) {
        for (unsigned k=0;k<4;++k) v|=(uint32_t)f->data[4+k]<<(8*k);
        ++m->writes;
        switch (index) {
        case 0x6040:
            if(m->reject_disable && v==0) {
                d[0]=0x80;
                d[4]=0x00; d[5]=0x00;
                d[6]=0x00; d[7]=0x08;
                push(0x580+m->node,8,d);
                return CAN_BACKEND_OK;
            }
            m->cw=v;
            break;
        case 0x6060: m->mode=v; break;
        case 0x60ff: m->target_velocity=v; break;
        case 0x607a: m->target_position=v; break;
        case 0x1017: m->producer=v; break;
        case 0x1016: m->consumer=v; break;
        case 0x6083: m->acceleration=v; break;
        case 0x1403: m->pdo_type=v; break;
        case 0x261c: m->sync=v; break;
        case 0x6081: case 0x261d: break;
        default: assert(!"unexpected write");
        }
        d[0]=0x60;
    } else {
        unsigned width=2;
        switch (index) {
        case 0x2615: v=m->node; break;
        case 0x6060: v=m->mode; width=1; break;
        case 0x6040: v=m->cw; break;
        case 0x6041: v=status_of(m); break;
        case 0x607a: v=m->target_position; width=4; break;
        case 0x60ff: v=m->target_velocity; width=4; break;
        case 0x6064: v=(uint32_t)(int32_t)m->position; width=4; break;
        case 0x606c:
            v=(uint16_t)(int16_t)m->velocity;
            ++m->velocity_reads;
            /* Axis two has four initial reads before Mode 7 preparation.
             * Inject a boundary transient in mode_disabled, then another
             * in the stationary mapping check. No shaft motion is simulated. */
            if(m->velocity_noise_case==1 && (m->velocity_reads==5 || m->velocity_reads==9))
                v=m->velocity_reads==5 ? 0xffe2 : 30;
            if(m->velocity_noise_case==2 && m->velocity_reads==5) v=31;
            if(m->velocity_noise_case==3 && m->velocity_reads>=5) v=30;
            break;
        case 0x1017: v=m->producer; break;
        case 0x1016: v=m->consumer; width=4; break;
        case 0x261d: v=3503; break;
        case 0x6078: v=8; break;
        case 0x6079: v=m->voltage; break;
        case 0x6081: v=100; width=4; break;
        case 0x6083: v=m->acceleration; width=4; break;
        case 0x261c: v=m->sync; break;
        case 0x260e: v=m->alarm;break;
        case 0x2613: case 0x2614: break;
        case 0x1005: width=4;v=0x80;break;
        case 0x1403: if(f->data[3]==1){width=4;v=0x500+m->node;}else{width=1;v=m->pdo_type;}break;
        case 0x1603: if(f->data[3]==0){width=1;v=1;}else{width=4;v=0x607a0020;}break;
        case 0x1803: if(f->data[3]==1){width=4;v=0x480+m->node;}else if(f->data[3]==2){width=1;v=255;}break;
        case 0x1a03: case 0x1a00: case 0x1a02:
            if(f->data[3]==0){width=1;v=2;}
            else {width=4;v=f->data[3]==1?0x60640020:index==0x1a02?0x606c0020:0x60410010;}break;
        case 0x1800: width=4;v=0x180+m->node;break;
        case 0x1802: width=4;v=0x380+m->node;break;
        default: assert(!"unexpected read");
        }
        d[0]=(uint8_t)(0x43 | (4-width)<<2);
        for (unsigned k=0;k<width;++k) d[4+k]=(uint8_t)(v>>(8*k));
    }
    push(0x580+m->node,8,d);
    return CAN_BACKEND_OK;
}

static CanBackendResult send_deadline(const CanFrame *f,int64_t deadline,int64_t *done)
{
    if(clock_us+150>=deadline) return CAN_BACKEND_ERROR;
    CanBackendResult rc=send(NULL,f);
    *done=clock_us;
    advance(1);
    return rc;
}

static void same(const char *actual,const char *expected)
{
    if ((!actual)!=(!expected) || (actual && strcmp(actual,expected))) {
        fprintf(stderr,"got %s, expected %s\n",actual?actual:"OK",expected?expected:"OK");
        abort();
    }
}
static void add(uint8_t node)
{
    Motor m={0};
    m.node=node; m.nmt=5; m.mode=1; m.producer=1000; m.consumer=0x007f07d0; m.acceleration=1000;
    m.position=1000.0*node; m.pdo_type=255; m.voltage=7972;
    m.next_heartbeat=clock_us+37000*(motor_count+1); m.next_status=clock_us+11000*(motor_count+1);
    motors[motor_count++]=m;
}
static void initialize(uint8_t node)
{
    MotorInitSettings settings={0}; MotorInitReport result={0};
    settings.producer=1000; settings.consumer_timeout=2000; settings.current_limit=3503;
    settings.profile_velocity=100; settings.profile_acceleration=1000; settings.nominal_voltage=24;
    same(motor_service_initialize(node,&settings,&result),NULL);
}
static const MotorSettling settling={1200,3,20};
static void load(uint8_t node,const int32_t (*steps)[2],unsigned n)
{
    same(motor_service_profile_configure(node,166),NULL);
    for (unsigned i=0;i<n;++i) same(motor_service_profile_step(i,steps[i][0],(uint32_t)steps[i][1]),NULL);
}
/* Runs until the state is final. at_ms triggers one event once in motion. */
static MotorModeStatus run(int64_t at_ms,void (*event)(void))
{
    MotorModeStatus s={0};
    int64_t begun=clock_us;
    same(motor_service_mode_start(),NULL);
    do {
        motor_service_idle();
        advance(300);
        if (event && clock_us-begun>at_ms*1000) { event(); event=NULL; }
        motor_service_mode_status(&s);
        assert(clock_us-begun<90000000);
    } while (s.state==3 || s.state==4);
    return s;
}
static void peer_silent(void) { motors[1].silent=true; }
static void peer_enabled(void) { motors[1].enabled_report=true; }
static void peer_emergency(void) { motors[1].emergency=true; }
static void peer_restart(void) { motors[1].restart=true; }
static void peer_stopped(void) { motors[1].nmt=4; }
static void runaway(void) { motors[0].overshoot=200; }
static void stop(void) { same(motor_service_mode_stop(),NULL); }

int main(int argc,char **argv)
{
    const char *scenario=argc>1 ? argv[1] : "";
    MotorServicePlatform p={0};
    p.can.send=send; p.can.receive=receive;
    p.prepare_detection=ok; p.transport_clean=clean; p.report_transport=report; p.recover_transport=ok;
    p.capture_can_evidence=capture_can;
    inject_ack_error=strstr(scenario,"_ack_")!=NULL;
    group_sim=!strncmp(scenario,"sync_",5);
    p.now_us=now_us; p.wait=wait_step; p.receive_timed=receive_timed;
    if(group_sim) { p.wait_until=wait_until;p.send_deadline=send_deadline; }
    assert(motor_service_init(&p));
    MotorBusNode nodes[MOTOR_BUS_MAX_NODES]; unsigned count=0;
    MotorDetection d={0};
    static const int32_t fast[][2]={{60,2000},{166,2000},{-166,2000},{20,1000},{0,1000}};
    static const int32_t slow[][2]={{20,3000},{0,1000}};

    if(group_sim) {
        bool six=!strcmp(scenario,"sync_six");
        bool heartbeat_loss=!strcmp(scenario,"sync_heartbeat_loss");
        bool disable_failure=!strcmp(scenario,"sync_heartbeat_disable_failure");
        bool large=!strncmp(scenario,"sync_large",10);
        bool watchdog_retained=!strcmp(scenario,"sync_watchdog_retained");
        bool watchdog_variant=!strcmp(scenario,"sync_watchdog_variant");
        bool unknown_alarm=!strcmp(scenario,"sync_unknown_alarm");
        expected_group=six?6:2;
        if(six) {
            for(uint8_t n=1;n<=6;++n) { add(n); if(n<=3) motors[n-1].voltage=11772; }
        } else if(large || watchdog_variant) {
            add(2);add(3);add(6);motors[0].voltage=motors[1].voltage=11772;
        } else { add(4);add(5);add(6); }
        if(!strcmp(scenario,"sync_watchdog") || watchdog_retained || unknown_alarm || watchdog_variant)
            for(unsigned i=0;i<expected_group;++i) {
                motors[i].nmt=4;motors[i].alarm=0x20;
                if(watchdog_retained || unknown_alarm) {
                    motors[i].cw=15;motors[i].mode=7;
                }
            }
        if(watchdog_variant) {
            for(unsigned i=0;i<expected_group;++i) { motors[i].mode=7; motors[i].sync=1; }
            motors[1].target_not_reached=true;
        }
        if(unknown_alarm) motors[1].alarm=0x40;
        same(motor_service_bus_scan(nodes,&count),NULL);assert(count==(six?6:3));
        /* J2/J3 360-degree nominal displacement; automatic 333.3 s round trip.
         * This simulator tests arithmetic and lifecycle, not motor dynamics. */
        const uint32_t period=strstr(scenario,"_4ms")?4:2;
        group_period_ms=period;
        const uint32_t duration=large?(period==4?333304:333300):4000;
        same(motor_service_sync_clear(duration,period),NULL);
        MotorInitSettings settings={.producer=1000,.consumer_timeout=2000,.current_limit=3503,
            .profile_velocity=100,.profile_acceleration=1000,.nominal_voltage=24,.pending_clearance_confirmed=1};
        for(unsigned i=0;i<expected_group;++i) {
            settings.nominal_voltage=motors[i].node<=3?36:24;
            same(motor_service_sync_axis(motors[i].node,large?3309568:(i%2?-2000:1000),&settings,1500,2048),NULL);
        }
        if(!strcmp(scenario,"sync_settle")) motors[1].velocity_noise_case=1;
        if(!strcmp(scenario,"sync_moving")) motors[1].velocity_noise_case=2;
        if(!strcmp(scenario,"sync_settle_jitter")) motors[1].velocity_noise_case=3;
        if(!strncmp(scenario,"sync_final_settle",17)) motors[1].final_noise_case=1;
        if(!strncmp(scenario,"sync_final_timeout",18)) motors[1].final_noise_case=2;
        if(!strcmp(scenario,"sync_final_jitter")) motors[1].final_noise_case=3;
        same(motor_service_sync_prepare(),NULL);
        MotorSyncStatus status;
        for(unsigned i=0;i<10;++i) {
            motor_service_idle();motor_service_sync_status(0,&status);
            if(status.state!=1)break;
        }
        if(unknown_alarm) {
            assert(status.state==6 && status.prepared==0 && status.cycles==0);
            same(status.reason,"INIT_MOTOR_ALARM");
            assert(!controller_heartbeats && !motors[0].writes && !motors[1].writes);
            printf("MOTOR_BUS PASS %s\n",scenario);
            return 0;
        }
        if(motors[1].velocity_noise_case==2) {
            assert(status.state==6 && status.prepared==1 && status.cycles==0);
            same(status.reason,"MODE_NOT_DISABLED");
            assert(!sync_count && !rpdo_count && !motors[0].cw && !motors[1].cw);
            printf("MOTOR_BUS PASS %s\n",scenario);
            return 0;
        }
        if(status.state!=2) fprintf(stderr,"prepare status %u %s\n",status.state,status.reason);
        assert(status.state==2 && status.prepared==expected_group);
        assert(status.total==(duration+1600)/period);
        for(unsigned i=0;i<expected_group;++i) assert(!motors[i].cw);
        if(!six) assert(motors[2].writes==0);
        same(motor_service_sync_start(),NULL);
        bool injected=false,peak_seen=false,settling_seen=false;
        for(unsigned i=0;i<(duration+5600)/period+2000;++i) {
            motor_service_idle();motor_service_sync_status(0,&status);
            if(status.state!=3 && status.state!=4) break;
            if(large && status.target-status.reference==3309568) peak_seen=true;
            if(!strcmp(status.reason,"SETTLING")) settling_seen=true;
            if(status.cycles>100 && !injected) {
                if(!strcmp(scenario,"sync_stop")) same(motor_service_sync_stop(),NULL);
                if(!strncmp(scenario,"sync_missing",12)) motors[1].drop_reply=true;
                if(!strcmp(scenario,"sync_peer")) motors[2].enabled_report=true;
                if(heartbeat_loss || disable_failure) {
                    motors[1].suppress_heartbeat=true;
                    motors[1].reject_disable=disable_failure;
                }
                injected=true;
            }
        }
        fprintf(stderr,"group terminal %u %s cycles=%u sync=%u\n",status.state,status.reason,status.cycles,sync_count);
        if(!six) assert(motors[2].writes==0);

        if(heartbeat_loss || disable_failure) {
            assert(status.state==6);
            assert(status.cycles<status.total);
            assert(sync_count==status.cycles);

            motor_service_sync_status(0,&status);
            assert(status.disable_verified && !motors[0].cw);

            motor_service_sync_status(1,&status);
            if(disable_failure) {
                assert(!status.disable_verified);
                assert(motors[1].cw!=0);
            } else {
                assert(status.disable_verified);
                assert(!motors[1].cw);
            }

            /* Faulted communication must not restore PDO mappings. */
            assert(motors[0].pdo_type==1);
            assert(motors[1].pdo_type==1);

            unsigned hb_before=controller_heartbeats;
            unsigned sync_before=sync_count;

            for(unsigned i=0;i<100;++i) {
                advance(10000);
                motor_service_idle();
            }

            assert(controller_heartbeats==hb_before);
            assert(sync_count==sync_before);
            assert(motor_service_sync_clear(4000,2)!=NULL);

            printf("MOTOR_BUS PASS %s\n",scenario);
            return 0;
        }

        for(unsigned i=0;i<expected_group;++i) {
            assert(!motors[i].cw);
            motor_service_sync_status(i,&status);assert(status.disable_verified);
        }
        if(!strncmp(scenario,"sync_missing",12)) {
            assert(status.state==6 && !strcmp(status.reason,"SYNC_TPDO_TIMEOUT"));
            assert(rpdo_count==2 && sync_count==status.cycles);
        } else if(!strcmp(scenario,"sync_stop")) assert(status.state==7 && !rpdo_count);
        else if(!strcmp(scenario,"sync_peer")) assert(status.state==6);
        else if(!strncmp(scenario,"sync_final_timeout",18)) {
            assert(settling_seen && status.state==6);
            same(status.reason,"MODE7_PRE_DISABLE_STATIONARY");
            assert(status.cycles==8600/period);
        } else {
            assert(status.state==5 && sync_count==status.total);
            if(large) assert(peak_seen);
            if(!strncmp(scenario,"sync_final_settle",17)) assert(settling_seen && status.cycles>5600/period);
            for(unsigned i=0;i<expected_group;++i) assert(motors[i].position==1000*motors[i].node);
        }
        if(!strncmp(scenario,"sync_missing",12)) assert(motors[0].pdo_type==1 && motors[1].pdo_type==1);
        else if(!strcmp(scenario,"sync_peer")) { /* pending state depends on arrival phase */ }
        else for(unsigned i=0;i<expected_group;++i) assert(motors[i].pdo_type==255 && !motors[i].sync);
        if(!strcmp(scenario,"sync_repeat")) {
            /* Reproduce delayed watchdog expiry during the next
             * passive heartbeat acquisition, without rescanning. */
            for(unsigned i=0;i<expected_group;++i) {
                assert(motors[i].cw==0);
                assert(motors[i].nmt==5);
                motors[i].next_heartbeat=clock_us+100000;
            }

            watchdog_expiry_us=clock_us+2000000;
            sync_count=rpdo_count=0;
            same(motor_service_sync_clear(4000,2),NULL);
            for(unsigned i=0;i<expected_group;++i)
                same(motor_service_sync_axis(motors[i].node,2000,&settings,1500,2048),NULL);
            same(motor_service_sync_prepare(),NULL);
            for(unsigned i=0;i<10;++i) {
                motor_service_idle();motor_service_sync_status(0,&status);
                if(status.state!=1) break;
            }
            assert(watchdog_expirations==expected_group);
            assert(status.state==2 && status.prepared==expected_group);
        assert(status.total==(duration+1600)/period);
            same(motor_service_sync_start(),NULL);
            for(unsigned i=0;i<4000;++i) {
                motor_service_idle();motor_service_sync_status(0,&status);
                if(status.state!=3 && status.state!=4) break;
            }
            assert(status.state==5 && status.cycles==2800);
            for(unsigned i=0;i<expected_group;++i) {
                motor_service_sync_status(i,&status);
                assert(status.disable_verified && !motors[i].cw && !motors[i].sync);
            }
        }
    } else if (!strcmp(scenario,"speed")) {
        add(4);
        same(motor_service_detect(&d),NULL);     /* works without a scan, as before */
        initialize(4);
        same(motor_service_profile_clear(),NULL);
        same(motor_service_profile_step(0,20,1000),"PROFILE_CONFIG_REQUIRED");
        same(motor_service_profile_configure(3,166),"PROFILE_NODE_MISMATCH");
        same(motor_service_profile_configure(4,166),NULL);
        same(motor_service_profile_step(0,167,1000),"PROFILE_SPEED_RANGE");
        same(motor_service_profile_step(0,-167,1000),"PROFILE_SPEED_RANGE");
        load(4,fast,5);
        same(motor_service_mode_prepare_profile(&settling,5),NULL);
        MotorModeStatus s=run(0,NULL);
        same(s.reason,"NONE");
        assert(s.state==5 && s.step==5 && motors[0].cw==0 && peak==1660);
    } else if (!strcmp(scenario,"short_steps")) {
        static const int32_t steps[][2]={{166,1000},{0,200},{20,200},{0,1000}};
        add(5); initialize(5); motors[0].acceleration=1000; load(5,steps,4);
        same(motor_service_mode_prepare_profile(&settling,4),NULL);
        assert(run(0,NULL).state==5);
    } else if (!strcmp(scenario,"overspeed_slow") || !strcmp(scenario,"overspeed_fast")) {
        /* 45+20 rpm passes 60; 166+20 passes 176. */
        static const int32_t a[][2]={{45,3000},{0,1000}}, b[][2]={{166,3000},{0,1000}};
        add(6); initialize(6); load(6,scenario[10]=='s' ? a : b,2);
        same(motor_service_mode_prepare_profile(&settling,2),NULL);
        MotorModeStatus s=run(1500,runaway);
        same(s.reason,"PROFILE_OVERSPEED");
        assert(s.state==6 && motors[0].cw==0);
    } else if (!strcmp(scenario,"stop_fast")) {
        static const int32_t b[][2]={{166,5000},{0,1000}};
        add(4); initialize(4); load(4,b,2);
        same(motor_service_mode_prepare_profile(&settling,2),NULL);
        assert(run(2000,stop).state==7 && motors[0].cw==0 && motors[0].velocity==0);
    } else if (!strcmp(scenario,"other_joint")) {
        add(2); initialize(2);
        load(2,fast,5);
        same(motor_service_mode_prepare_profile(&settling,5),NULL);
    } else if (!strcmp(scenario,"scan")) {
        for (uint8_t n=1;n<=6;++n) add(n);
        same(motor_service_detect(&d),"MULTIPLE_NODES");
        same(motor_service_select_node(3),"BUS_SCAN_FIRST");
        same(motor_service_bus_scan(nodes,&count),NULL);
        assert(count==6);
        for (unsigned i=0;i<6;++i) assert(nodes[i].node>=1 && nodes[i].node<=6 && nodes[i].nmt==5);
        same(motor_service_select_node(9),"BUS_SCAN_FIRST");
        for (uint8_t n=1;n<=6;++n) {
            same(motor_service_select_node(n),NULL);
            same(motor_service_detect(&d),NULL);
            assert(d.node==n && d.configured_node==n);
        }
        same(motor_service_apply_node(6,9,&d),"ISOLATE_MOTOR");
        for (unsigned i=0;i<6;++i) assert(!motors[i].writes);      /* scan and detect never write */
    } else if (!strcmp(scenario,"scan_seven")) {
        for (uint8_t n=1;n<=7;++n) add(n);
        same(motor_service_bus_scan(nodes,&count),"BUS_TOO_MANY_NODES");
    } else if (!strcmp(scenario,"scan_conflict")) {
        add(4); add(5); motors[1].extra_heartbeat=clock_us+300000;
        same(motor_service_bus_scan(nodes,&count),"NODE_CONFLICT");
    } else if (!strcmp(scenario,"scan_single")) {
        add(5);
        same(motor_service_bus_scan(nodes,&count),NULL);
        assert(count==1);
        same(motor_service_select_node(5),NULL);
        same(motor_service_detect(&d),NULL);
        add(6);                                   /* single-motor rule still applies */
        same(motor_service_detect(&d),"MULTIPLE_NODES");
    } else if (!strcmp(scenario,"new_motor")) {
        add(4); add(5);
        same(motor_service_bus_scan(nodes,&count),NULL);
        same(motor_service_select_node(4),NULL);
        add(6);
        same(motor_service_detect(&d),"PEER_UNKNOWN_NODE");
    } else {
        /* Six motors, node 4 runs, the others stay still and are never written. */
        static const struct { const char *name, *reason; void (*event)(void); } cases[]={
            {"six_run",NULL,NULL}, {"peer_silent","PEER_HEARTBEAT_LOST",peer_silent},
            {"peer_enabled","PEER_ENABLED",peer_enabled}, {"peer_emergency","PEER_EMERGENCY",peer_emergency},
            {"peer_restart","PEER_RESTARTED",peer_restart}, {"peer_stopped","PEER_STATE_CHANGED",peer_stopped}};
        unsigned i=0;
        while (i<6 && strcmp(cases[i].name,scenario)) ++i;
        assert(i<6);
        add(4); add(1); add(2); add(3); add(5); add(6);
        same(motor_service_bus_scan(nodes,&count),NULL);
        same(motor_service_select_node(4),NULL);
        same(motor_service_detect(&d),NULL);
        initialize(4); load(4,slow,2);
        same(motor_service_mode_prepare(7,NULL),"MODE7_SINGLE_MOTOR_ONLY");
        same(motor_service_mode_prepare_profile(&settling,2),NULL);
        MotorModeStatus s=run(1500,cases[i].event);
        if (cases[i].reason) { same(s.reason,cases[i].reason); assert(s.state==6); }
        else assert(s.state==5);
        assert(motors[0].cw==0);                  /* tested motor ends disabled */
        for (unsigned k=1;k<6;++k) assert(!motors[k].writes && motors[k].velocity==0);
    }
    printf("MOTOR_BUS PASS %s\n",scenario);
    return 0;
}
