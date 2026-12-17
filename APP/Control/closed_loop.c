#include "closed_loop.h"
#include "Motor/Motor.h"
#include "cmsis_os2.h"

#define CLOSED_LOOP_PERIOD_MS   50u
#define CLOSED_LOOP_MAX_STEP_MM 0.5f
#define CLOSED_LOOP_DEFAULT_GAIN 1.0f

typedef struct {
    bool    active;
    float   gain;
    uint8_t first_idx;
    uint8_t count;
} LoopState_t;

static LoopState_t s_arm  = { false, CLOSED_LOOP_DEFAULT_GAIN, 0, 0 };
static LoopState_t s_hand = { false, CLOSED_LOOP_DEFAULT_GAIN, 0, 0 };

static float s_target[MOTOR_NUM];

static uint32_t s_last_tick = 0;

static LoopState_t *_state_of(ClosedLoopTarget_t t)
{
    if (t == CLOSED_LOOP_ARM)  return &s_arm;
    if (t == CLOSED_LOOP_HAND) return &s_hand;
    return NULL;
}

static float _apply_torque_correction(uint8_t idx, float target_mm, float gain)
{
    const float torque = motor_get_torque(idx);

    float step = -gain * torque;
    if (step >  CLOSED_LOOP_MAX_STEP_MM) step =  CLOSED_LOOP_MAX_STEP_MM;
    if (step < -CLOSED_LOOP_MAX_STEP_MM) step = -CLOSED_LOOP_MAX_STEP_MM;

    return target_mm + step;
}

static void _loop_run(LoopState_t *s)
{
    if (s == NULL || !s->active || s->count == 0u) return;

    motor_read_current_pos(s->first_idx, s->count);

    for (uint8_t i = 0; i < s->count; i++) {
        const uint8_t idx = (uint8_t)(s->first_idx + i);

        const float base = global_motor[idx].stepper_motor.current_pos;
        s_target[idx] = _apply_torque_correction(idx, base, s->gain);
    }

    motor_sync_control(s->count, s->first_idx, &s_target[s->first_idx]);
}

bool ClosedLoop_Start(ClosedLoopTarget_t target, float gain)
{
    LoopState_t *s = _state_of(target);
    if (s == NULL) return false;

    if (gain <= 0.0f) gain = CLOSED_LOOP_DEFAULT_GAIN;

    if (target == CLOSED_LOOP_ARM) {
        s->first_idx = 0;
        s->count     = ARM_MOTOR_NUM;
    } else {
        const uint8_t start = (uint8_t)(MOTOR_HAND_FIRST_ID - 1u);
        if (start >= MOTOR_NUM) return false;
        s->first_idx = start;
        s->count     = HAND_MOTOR_NUM;
        if (s->count > (uint8_t)(MOTOR_NUM - start)) {
            s->count = (uint8_t)(MOTOR_NUM - start);
        }
    }

    if (s->count == 0u) return false;

    s->gain   = gain;
    s->active = true;
    return true;
}

void ClosedLoop_Stop(ClosedLoopTarget_t target)
{
    LoopState_t *s = _state_of(target);
    if (s != NULL) s->active = false;
}

void ClosedLoop_StopAll(void)
{
    s_arm.active  = false;
    s_hand.active = false;
}

void ClosedLoop_Tick(uint32_t now_ms)
{
    if (now_ms - s_last_tick < CLOSED_LOOP_PERIOD_MS) return;
    s_last_tick = now_ms;

    _loop_run(&s_arm);
    _loop_run(&s_hand);
}

bool ClosedLoop_IsActive(ClosedLoopTarget_t target)
{
    LoopState_t *s = _state_of(target);
    return (s != NULL) && s->active;
}
