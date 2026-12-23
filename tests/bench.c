#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "config/motors.h"
#include "components/feedback.h"
typedef struct { Feedback f; float d[3]; unsigned writes; int stopped; } Mock;
static void read_io(void *p,Feedback *f){ *f=((Mock*)p)->f; }
static void stop(void *p){ ((Mock*)p)->stopped=1; }
static void write_io(void *p,const float d[3]){
    Mock *s=p; int j;
    for(j=0;j<3;j++) { assert(d[j]>=0.f && d[j]<=1.f); s->d[j]=d[j]; }
    s->writes++; s->stopped=0;
}
static MotorConfig cfg=MOTOR_2804;
static MotorPort port(Mock *s){
    MotorPort p={s,read_io,write_io,stop,0};
    s->f.angle_ok=s->f.current_ok=1;
    return p;
}
static void plant(void){
    Mock s={0}; Motor m;
    float theta=0,w=0,id=0,iq=0,dt=1.f/cfg.rate;
    unsigned k;
    assert(motor_init(&m,&cfg,port(&s)));
    assert(motor_calibrate(&m,1,0));
    assert(motor_request(&m,POSITION,0.5f));
    for(k=0;k<40000;k++){
        float a=7*theta, sn=sinf(a),cs=cosf(a),u,v,vd,vq,di;
        if(k%10==0) {s.f.angle=theta; s.f.encoder_us=k*50;}
        s.f.ia=id*cs-iq*sn;
        s.f.ib=-0.5f*s.f.ia+0.8660254f*(iq*cs+id*sn);
        motor_step(&m,k*50);
        assert(!s.stopped && !m.faults);
        u=cfg.bus*(2*s.d[0]-s.d[1]-s.d[2])/3;
        v=cfg.bus*(s.d[1]-s.d[2])*0.57735027f;
        vd=u*cs+v*sn; vq=v*cs-u*sn;
        di=(vd-cfg.rs*id+7*w*cfg.ls*iq)/cfg.ls;
        iq+=dt*(vq-cfg.rs*iq-7*w*(cfg.ls*id+cfg.flux))/cfg.ls;
        id+=dt*di;
        w+=dt*(1.5f*7*cfg.flux*iq-0.00001f*w)/cfg.inertia;
        theta+=dt*w;
    }
    printf("2s plant: theta %.6f rad, speed %.6f rad/s\n",theta,w);
    assert(fabsf(theta-0.5f)<0.002f && fabsf(w)<0.02f);
}
int main(void){
    Mock s[3]={0}; Motor m[3];
    Offset o={0}; unsigned i; float a;
    uint8_t frame[]={0,0x81,128,0,144,0};
    MotorConfig bad=cfg; bad.rate=0;
    assert(!motor_init(m,&bad,port(s)));
    for(i=0;i<3;i++){
        assert(motor_init(m+i,&cfg,port(s+i)));
        assert(!motor_request(m+i,TORQUE,1));
        assert(motor_calibrate(m+i,1,0));
        assert(motor_request(m+i,TORQUE,0.1f*i));
        motor_step(m+i,0);
        assert(s[i].writes==1 && m[i].target_i<=cfg.amps);
    }
    s[0].f.fault=1; motor_step(m,50);
    assert(m[0].faults==F_DRIVER && !motor_reset(m) && s[0].stopped);
    s[0].f.fault=0; assert(motor_reset(m) && m->mode==OFF);
    s[1].f.ia=NAN; motor_step(m+1,50); assert(m[1].faults==F_CURRENT);
    motor_step(m+2,50); assert(!m[2].faults && s[2].writes==2);
    motor_step(m+2,6000); assert(m[2].faults==(F_ENCODER|F_TIMING));
    assert(motor_request(m,VELOCITY,3));
    s->f.angle=3.14f; s->f.encoder_us=0xfffffff0u; motor_step(m,0xfffffff0u);
    s->f.angle=-3.14f; s->f.encoder_us=34; motor_step(m,34);
    assert(m->angle>3.14f && m->angle<3.15f && !m->faults);
    assert(kth_xy(frame,&a)&&fabsf(a-1.570796f)<0.001f);
    frame[1]=0x90; assert(!kth_xy(frame,&a));
    for(i=0;i<2048;i++) mp6540_zero(&o,2048,2049);
    assert(o.valid==1 && o.zero[1]==2049.f);
    memset(&o,0,sizeof(o));
    for(i=0;i<2048;i++) mp6540_zero(&o,1500,2048);
    assert(o.valid==-1);
    assert(!motor_request(m,TORQUE,NAN) && m->faults==F_MATH && s->stopped);
    assert(motor_reset(m));
    assert(motor_request(m,TORQUE,-10.f));
    s->f.ia=0.24f; motor_step(m,84);
    assert(m->faults==F_CURRENT && s->stopped);
    plant();
    puts("PASS: DI, three axes, saturation, fault latching/reset, rollover, XY, offsets, closed loop");
    return 0;
}

