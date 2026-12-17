#ifndef ARPS_H
#define ARPS_H
#include <stdint.h>
#include <stdbool.h>
#define AXES 12
#define HIST 128u
#define DT_S 0.01f
typedef struct {
    float K,T,kp,ki,kd,filter_s;
    float enter_mm,exit_mm,scale,limit,rate;
    unsigned delay,timeout,release_samples;
} Config;
typedef struct { uint32_t tick; float y; bool valid; } Sample;
typedef enum { OK_RUN, BAD_CONFIG, BAD_TIME, BAD_INPUT, STALE, NUMERIC } Status;
typedef struct {
    Config cfg;
    float a,model,hist[HIST],delta,pred,d,i,u,alpha;
    uint32_t last,stamp,count,trips,good;
    bool first,guard;
    Status status;
} Axis;
Config demo_config(void);
bool axis_start(Axis *x, Config c);
Status axis_step(Axis *x,uint32_t tick,float target,Sample sample);
typedef struct { Axis ch[AXES]; uint16_t faults; } Bank;
bool bank_start(Bank *b,const Config c[AXES]);

bool bank_step(Bank *b,uint32_t tick,const float ref[AXES],
               const Sample in[AXES],float out[AXES]);
#endif
