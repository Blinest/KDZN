#ifndef __CLOSED_LOOP_H
#define __CLOSED_LOOP_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CLOSED_LOOP_NONE = 0,
    CLOSED_LOOP_ARM,
    CLOSED_LOOP_HAND
} ClosedLoopTarget_t;

bool ClosedLoop_Start(ClosedLoopTarget_t target, float gain);

void ClosedLoop_Stop(ClosedLoopTarget_t target);

void ClosedLoop_StopAll(void);

void ClosedLoop_Tick(uint32_t now_ms);

bool ClosedLoop_IsActive(ClosedLoopTarget_t target);

#ifdef __cplusplus
}
#endif

#endif
