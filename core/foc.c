#include "core/foc.h"
#include <math.h>
#include <string.h>
#define TAU 6.28318530718f
#define PI_F (TAU*0.5f)
static float limit(float x,float m) { return x>m?m:(x< -m?-m:x); }
static int sane(float x) { return x>=-1.e8f && x<=1.e8f; }
static int positive(float x) { return sane(x) && x>0.f; }
static float wrap(float x) {
    if(x>PI_F) x-=TAU;
    if(x< -PI_F) x+=TAU;
    return x;
}
static float ramp(float old,float goal,float delta) {
    return old+limit(goal-old,delta);
}
static float pi_step(PI *p,float error,float dt,float cap) {
    float v=p->kp*error+p->sum;
    if((v<cap || error<0.f) && (v> -cap || error>0.f))
        p->sum=limit(p->sum+p->ki*dt*error,cap);
    return limit(v,cap);
}
void foc_svpwm(float a,float b,float bus,float duty[3]) {
    float u=a,v=-0.5f*a+0.866025404f*b,w=-0.5f*a-0.866025404f*b;
    float hi=u>v?u:v, lo=u<v?u:v;
    float mid=((hi>w?hi:w)+(lo<w?lo:w))*0.5f;
    duty[0]=0.5f+(u-mid)/bus;
    duty[1]=0.5f+(v-mid)/bus;
    duty[2]=0.5f+(w-mid)/bus;
}
void motor_stop(Motor *m) {
    m->io.stop(m->io.ctx);
    m->d.sum=m->q.sum=m->velocity.sum=0.f;
    m->speed_ref=m->command=m->target_w=m->target_i=0.f;
    m->mode=m->faults?TRIPPED:OFF;
    m->tick=0;
}
void motor_trip(Motor *m,uint32_t fault) {
    m->faults|=fault;
    motor_stop(m);
}
int motor_init(Motor *m,const MotorConfig *c,MotorPort io) {
    float wc,wn,kt;
    if(!m || !c || !io.read || !io.write || !io.stop) return 0;
    io.stop(io.ctx);
    if(!positive(c->rs)||!positive(c->ls)||!positive(c->flux)||!positive(c->inertia)
        ||!positive(c->bus)||!positive(c->amps)||!positive(c->volts)||c->volts>0.55f*c->bus
        ||!positive(c->speed)||!positive(c->accel)||!positive(c->damping)
        ||!positive(c->current_hz)||!positive(c->speed_hz)||!positive(c->position_hz)
        ||!c->poles||c->poles>128||!c->rate||!c->speed_div||!c->position_div
        ||c->position_div%c->speed_div||!c->timeout_us||c->current_hz>=0.1f*c->rate
        ||c->speed_hz*c->speed_div>=0.1f*c->rate
        ||c->position_hz*c->position_div>=0.1f*c->rate) return 0;
    memset(m,0,sizeof(*m));
    m->cfg=c; m->io=io;
    wc=TAU*c->current_hz; wn=TAU*c->speed_hz; kt=1.5f*c->poles*c->flux;
    m->d.kp=m->q.kp=c->ls*wc;
    m->d.ki=m->q.ki=c->rs*wc;
    m->velocity.kp=2.f*c->damping*wn*c->inertia/kt;
    m->velocity.ki=wn*wn*c->inertia/kt;
    return positive(m->velocity.kp)&&positive(m->velocity.ki)
        &&positive(m->d.kp)&&positive(m->d.ki);
}
int motor_calibrate(Motor *m,int direction,float zero) {
    if(m->mode!=OFF || (direction!=1 && direction!=-1) || !sane(zero)) return 0;
    m->direction=direction; m->zero=fmodf(zero,TAU); m->ready=1;
    m->seen=0; m->omega=0.f;
    return 1;
}
int motor_request(Motor *m,Mode mode,float ref) {
    if(mode==OFF) { motor_stop(m); return 1; }
    if(!sane(ref)) { motor_trip(m,F_MATH); return 0; }
    if(!m->ready||m->faults||mode<TORQUE||mode>POSITION) return 0;
    if(mode!=m->mode) motor_stop(m);
    m->mode=mode; m->command=ref;
    return 1;
}
static uint32_t check(const Motor *m,const Feedback *f,uint32_t now) {
    float peak=1.5f*m->cfg->amps;
    if(f->fault) return F_DRIVER;
    if(!f->current_ok||!sane(f->ia)||!sane(f->ib)||fabsf(f->ia)>peak
        ||fabsf(f->ib)>peak||fabsf(f->ia+f->ib)>peak) return F_CURRENT;
    if(!f->angle_ok||!sane(f->angle)||fabsf(f->angle)>TAU
        ||now-f->encoder_us>m->cfg->timeout_us) return F_ENCODER;
    return 0;
}
int motor_reset(Motor *m) {
    Feedback f={0};
    if(m->mode!=TRIPPED) return 0;
    m->io.read(m->io.ctx,&f);
    if(check(m,&f,m->last_us)) return 0;
    m->faults=0; m->seen=0; m->omega=0.f; motor_stop(m);
    return 1;
}
static void observe(Motor *m,const Feedback *f,uint32_t now) {
    float a=m->direction*f->angle,delta,dt;
    if(!m->seen) {
        m->angle=a; m->seen=1;
    } else if(f->encoder_us!=m->stamp) {
        dt=(f->encoder_us-m->stamp)*1.e-6f;
        delta=wrap(a-m->last_angle);
        m->angle+=delta;
        m->omega+=(delta/dt-m->omega)*dt/(0.002f+dt);
    }
    m->last_angle=a; m->stamp=f->encoder_us;
    m->electrical=fmodf((a+m->omega*((now-m->stamp)*1.e-6f))*m->cfg->poles+m->zero,TAU);
}
void motor_step(Motor *m,uint32_t now) {
    Feedback f={0};
    const MotorConfig *c=m->cfg;
    uint32_t err,elapsed=now-m->last_us;
    float sn,cs,beta,vd,vq,mag,scale,goal,dt=1.f/c->rate;
    m->last_us=now;
    if(m->mode==TRIPPED) return;
    m->io.read(m->io.ctx,&f);
    if(m->mode==OFF && !f.fault) {
        if(m->ready && !check(m,&f,now)) observe(m,&f,now);
        else { m->seen=0; m->omega=0.f; }
        return;
    }
    err=check(m,&f,now);
    if(m->tick && elapsed>1500000u/c->rate) err|=F_TIMING;
    if(err) { motor_trip(m,err); return; }
    observe(m,&f,now);
    if(m->mode==POSITION && m->tick%c->position_div==0)
        m->target_w=limit(TAU*c->position_hz*(m->command-m->angle),c->speed);
    if(m->mode==TORQUE) m->target_i=limit(m->command,c->amps);
    else if(m->tick%c->speed_div==0) {
        goal=m->mode==POSITION?m->target_w:limit(m->command,c->speed);
        m->speed_ref=ramp(m->speed_ref,goal,c->accel*dt*c->speed_div);
        m->target_i=pi_step(&m->velocity,m->speed_ref-m->omega,dt*c->speed_div,c->amps);
    }
    sn=sinf(m->electrical); cs=cosf(m->electrical);
    beta=(f.ia+2.f*f.ib)*0.577350269f;
    m->id=f.ia*cs+beta*sn; m->iq=beta*cs-f.ia*sn;
    vd=pi_step(&m->d,-m->id,dt,c->volts);
    vq=pi_step(&m->q,m->target_i-m->iq,dt,c->volts);
    mag=vd*vd+vq*vq;
    if(mag>c->volts*c->volts) {
        scale=c->volts/sqrtf(mag);
        m->d.sum+=(scale-1.f)*vd; m->q.sum+=(scale-1.f)*vq;
        vd*=scale; vq*=scale;
    }
    foc_svpwm(vd*cs-vq*sn,vd*sn+vq*cs,c->bus,m->duty);
    if(!(m->duty[0]>=0.f && m->duty[0]<=1.f && m->duty[1]>=0.f &&
         m->duty[1]<=1.f && m->duty[2]>=0.f && m->duty[2]<=1.f)) {
        motor_trip(m,F_MATH); return;
    }
    m->io.write(m->io.ctx,m->duty); m->tick++;
}
