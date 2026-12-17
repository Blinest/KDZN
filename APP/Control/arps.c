#include "arps.h"
#include <math.h>
static float clip(float v,float lo,float hi){return v<lo?lo:(v>hi?hi:v);}

Config demo_config(void){
    return (Config){.K=1,.T=.08f,.delay=4,.kp=.6f,.ki=8,.kd=.002f,
        .filter_s=.05f,.enter_mm=1,.exit_mm=.35f,.scale=.1f,
        .limit=6,.rate=15,.timeout=30,.release_samples=5};
}
bool axis_start(Axis *x,Config c){
    *x=(Axis){.cfg=c,.alpha=1,.first=true,.status=BAD_CONFIG};
    const float a[]={c.K,c.T,c.kp,c.ki,c.kd,c.filter_s,c.enter_mm,
                     c.exit_mm,c.scale,c.limit,c.rate};
    for(unsigned j=0;j<sizeof a/sizeof a[0];j++)
        if(!isfinite(a[j]) || a[j]<0) return false;
    if(c.K<=0 || c.T<=0 || c.limit<=0 || c.rate<=0 || c.scale<=0 ||
       c.scale>1 || c.enter_mm<=c.exit_mm || !c.release_samples ||
       !c.timeout || c.timeout>=HIST || c.delay>=HIST-c.timeout) return false;
    x->a=expf(-DT_S/c.T);
    x->status=OK_RUN;
    return true;
}
Status axis_step(Axis *x,uint32_t k,float r,Sample m){
    if(x->status!=OK_RUN) return x->status;
    const Config *c=&x->cfg;
    if(!isfinite(r) || (m.valid && !isfinite(m.y))) return x->status=BAD_INPUT;
    if(!x->first && k-x->last!=1u) return x->status=BAD_TIME;
    if(x->first && (!m.valid || k-m.tick>=c->timeout)) return x->status=STALE;
    x->last=k;

    x->model=x->a*x->model+(1-x->a)*c->K*x->u;
    x->hist[k%HIST]=x->model;
    if(m.valid && k-m.tick>=0x80000000u) return x->status=BAD_TIME;

    if(m.valid && k-m.tick<c->timeout &&
       (x->first || k-m.tick<k-x->stamp)){
        x->stamp=m.tick;
        x->count++;
        x->delta=m.y-x->hist[(m.tick-c->delay)%HIST];
        float d=fabsf(x->delta);
        if(!x->guard && d>=c->enter_mm){
            x->guard=true;
            x->alpha=c->scale;
            x->i=0;
            x->trips++;
        }
        if(x->guard){
            x->good=d<=c->exit_mm?x->good+1:0;
            if(x->good>=c->release_samples){
                x->guard=false;
                x->good=0;
            }
        }
    }
    if(k-x->stamp>=c->timeout) return x->status=STALE;
    if(!x->guard) x->alpha=clip(x->alpha+DT_S,c->scale,1);

    float y=x->model+x->delta;
    float dy=x->first?0:(y-x->pred)/DT_S;
    x->d+=DT_S/(c->filter_s+DT_S)*(dy-x->d);
    x->pred=y;
    x->first=false;
    float e=r-y;
    float pd=x->alpha*(c->kp*e-c->kd*x->d);
    float di=x->alpha*c->ki*DT_S*e;
    float lo=clip(x->u-c->rate*DT_S,-c->limit,c->limit);
    float hi=clip(x->u+c->rate*DT_S,-c->limit,c->limit);
    float trial=pd+x->i+di;
    if(!isfinite(trial) || !isfinite(x->d)) return x->status=NUMERIC;

    if(!((trial>hi && di>0) || (trial<lo && di<0)))
        x->i=clip(x->i+di,-c->limit,c->limit);
    x->u=clip(pd+x->i,lo,hi);
    return x->status;
}
bool bank_start(Bank *b,const Config c[AXES]){
    b->faults=0;
    for(unsigned j=0;j<AXES;j++)
        if(!axis_start(&b->ch[j],c[j])) b->faults|=(uint16_t)(1u<<j);
    return !b->faults;
}
bool bank_step(Bank *b,uint32_t k,const float r[AXES],const Sample m[AXES],float out[AXES]){
    if(b->faults) return false;
    for(unsigned j=0;j<AXES;j++)
        if(axis_step(&b->ch[j],k,r[j],m[j])!=OK_RUN) b->faults|=(uint16_t)(1u<<j);
    if(b->faults) return false;
    for(unsigned j=0;j<AXES;j++) out[j]=b->ch[j].u;
    return true;
}
