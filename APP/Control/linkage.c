#include "linkage.h"
#include "Motor/Motor.h"
#include "cmsis_os2.h"
#include <math.h>

#define LINKAGE_TIMEOUT_MS     8000u
#define LINKAGE_POS_TOL_MM     0.10f
#define LINKAGE_VEL_TOL_MM_S   0.50f
#define LINKAGE_POLL_MS        50u

typedef enum {
    LINKAGE_IDLE = 0,
    LINKAGE_MOVING
} LinkageState_t;

static LinkageState_t s_state = LINKAGE_IDLE;
static uint8_t  s_relay_ch = 0;
static uint8_t  s_first_idx = 0;
static uint8_t  s_count = 0;
static float    s_target_mm[MOTOR_NUM];
static uint32_t s_start_ms = 0;
static uint32_t s_last_poll = 0;

static bool _all_arrived(void)
{
    for (uint8_t i = 0; i < s_count; i++) {
        const uint8_t idx = (uint8_t)(s_first_idx + i);
        const float target_abs = s_target_mm[idx];
        const float pos        = global_motor[idx].stepper_motor.current_pos;
        const float vel        = global_motor[idx].stepper_motor.current_vel;

        if (fabsf(pos - target_abs) > LINKAGE_POS_TOL_MM) return false;
        if (fabsf(vel) > LINKAGE_VEL_TOL_MM_S)            return false;
    }
    return true;
}

static void _finish(void)
{
    (void)Relay_Set((RelayChannel_t)s_relay_ch, true);
    s_state = LINKAGE_IDLE;
}

bool Linkage_Start(uint8_t relay_ch, uint8_t first_idx, uint8_t count,
                   const float dist_mm[])
{
    if (s_state != LINKAGE_IDLE) return false;
    if (dist_mm == NULL) return false;
    if (relay_ch >= (uint8_t)RELAY_NUM) return false;
    if (count == 0u || first_idx >= MOTOR_NUM) return false;
    if (count > (uint8_t)(MOTOR_NUM - first_idx)) return false;

    (void)Relay_Set((RelayChannel_t)relay_ch, false);

    for (uint8_t i = 0; i < count; i++) {
        s_target_mm[first_idx + i] = dist_mm[i];
    }

    s_relay_ch  = relay_ch;
    s_first_idx = first_idx;
    s_count     = count;
    s_start_ms  = osKernelGetTickCount();
    s_last_poll = s_start_ms;

    motor_sync_control(count, first_idx, &s_target_mm[first_idx]);

    s_state = LINKAGE_MOVING;
    return true;
}

void Linkage_Tick(uint32_t now_ms)
{
    if (s_state != LINKAGE_MOVING) return;
    if (now_ms - s_last_poll < LINKAGE_POLL_MS) return;
    s_last_poll = now_ms;

    if (_all_arrived()) {
        _finish();
        return;
    }

    if (now_ms - s_start_ms >= LINKAGE_TIMEOUT_MS) {
        _finish();
    }
}

bool Linkage_IsBusy(void)
{
    return s_state == LINKAGE_MOVING;
}

void Linkage_Abort(void)
{
    if (s_state == LINKAGE_MOVING) {
        _finish();
    }
}
