#include "arps_port.h"
#include "arps.h"
#include "Motor/Motor.h"
#include "Motor/X_V2.h"
#include "Communicate/motor_cmd_parser.h"
#include "cmsis_os2.h"
#include <math.h>

#define ARPS_GAIN_MIN             0.05f
#define ARPS_GAIN_MAX             8.0f
#define ARPS_MAX_STEP_MM          50.0f
#define ARPS_STILL_VEL_MM_S       0.2f
#define ARPS_FEEDBACK_TIMEOUT_MS  300u

static Bank   s_bank;
static Config s_cfg[AXES];
static bool   s_valid;
static uint8_t s_start;
static uint8_t s_count;

static volatile bool     s_fault;
static volatile uint16_t s_fault_mask;

static uint32_t s_seq;
static uint32_t s_last_ms;

static void _fault_latch(void)
{
    if (s_fault) return;
    s_fault = true;
    s_valid = false;

    motor_stop_all();
}

static bool _finite(const GlobalMotor *m)
{
    return isfinite(m->current_pos) &&
           isfinite(m->stepper_motor.current_pos) &&
           isfinite(m->stepper_motor.current_vel) &&
           isfinite(m->phase_current_ma);
}

bool ARPS_Start(uint8_t first_idx, float gain)
{
    if (first_idx != 0u && first_idx != (uint8_t)(MOTOR_HAND_FIRST_ID - 1u))
        return false;

    if (s_valid) {

        if (((first_idx == 0u) && (s_start == 0u)) ||
            ((first_idx != 0u) && (s_start != 0u))) {
            motor_stop_all();
        } else {
            ARPS_StopAll();
        }
    }

    if (gain <= 0.0f) gain = 1.0f;
    if (gain < ARPS_GAIN_MIN) gain = ARPS_GAIN_MIN;
    if (gain > ARPS_GAIN_MAX) gain = ARPS_GAIN_MAX;

    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        const GlobalMotor *m = &global_motor[i];
        if (!m->state || !_finite(m)) return false;
        if (fabsf(m->stepper_motor.current_vel) > ARPS_STILL_VEL_MM_S)
            return false;
    }

    for (uint8_t i = 0; i < AXES; i++) {
        s_cfg[i] = demo_config();
        s_cfg[i].kp *= gain;
        s_cfg[i].ki *= gain;
        s_cfg[i].kd *= gain;
    }
    if (!bank_start(&s_bank, s_cfg)) return false;

    s_start = (first_idx == 0u) ? 0u : (uint8_t)(MOTOR_HAND_FIRST_ID - 1u);
    s_count = (first_idx == 0u) ? (uint8_t)ARM_MOTOR_NUM
                                : (uint8_t)HAND_MOTOR_NUM;
    s_fault = false;
    s_fault_mask = 0u;
    s_seq = 0u;
    s_last_ms = 0u;
    s_valid = true;

    const uint32_t now = osKernelGetTickCount();
    for (uint8_t i = 0; i < AXES; i++) {
        if (arps_rx_tick[i] == 0u) arps_rx_tick[i] = now;
    }
    return true;
}

void ARPS_StopAll(void)
{
    s_valid = false;
    s_fault = true;
    motor_stop_all();
}

bool ARPS_IsActive(uint8_t first_idx)
{
    return s_valid && s_start == first_idx;
}

void control_arps_service(void)
{
    if (!s_valid) return;

    static uint8_t div = 0u;
    div++;
    if ((div & 1u) != 0u) return;

    for (uint8_t i = 0; i < MOTOR_NUM; i++) {
        X_V2_Read_Sys_Params(global_motor[i].id, S_CPOS);
        X_V2_Read_Sys_Params(global_motor[i].id, S_CPHA);
    }
}

void control_arps_tick(void)
{
    if (!s_valid) return;

    const uint32_t now = osKernelGetTickCount();

    if (s_last_ms != 0u) {
        const uint32_t dt = now - s_last_ms;
        if (dt < 5u) return;
        if (dt > 40u) {
            s_fault_mask |= 0x8000u;
            _fault_latch();
            return;
        }
    }
    s_last_ms = now;

    float r[AXES];
    Sample m[AXES];
    float u[AXES];

    s_seq++;
    for (uint8_t i = 0; i < AXES; i++) {
        const GlobalMotor *gm = &global_motor[i];

        const bool fresh = _finite(gm) &&
                           (arps_rx_tick[i] != 0u) &&
                           ((now - arps_rx_tick[i]) <=
                            ARPS_FEEDBACK_TIMEOUT_MS);

        r[i] = 0.0f;
        m[i].tick = s_seq;
        m[i].y = gm->stepper_motor.current_pos;
        m[i].valid = fresh;
    }

    for (uint8_t i = 0; i < AXES; i++) {
        if (!m[i].valid) {
            s_fault_mask |= (uint16_t)(1u << i);
            _fault_latch();
            return;
        }
    }

    if (!bank_step(&s_bank, s_seq, r, m, u)) {
        s_fault_mask = s_bank.faults;
        _fault_latch();
        return;
    }

    if (s_start == 0u) {
        float disp[ARM_MOTOR_NUM];
        for (uint8_t i = 0; i < ARM_MOTOR_NUM; i++) {
            if (!isfinite(u[i]) || fabsf(u[i]) > ARPS_MAX_STEP_MM) {
                _fault_latch();
                return;
            }
            disp[i] = u[i];
        }
        motor_exec_arm(disp);
    } else {
        float disp[HAND_MOTOR_NUM];
        for (uint8_t i = 0; i < HAND_MOTOR_NUM; i++) {
            const uint8_t idx = (uint8_t)(s_start + i);
            if (!isfinite(u[idx]) || fabsf(u[idx]) > ARPS_MAX_STEP_MM) {
                _fault_latch();
                return;
            }
            disp[i] = u[idx];
        }
        motor_exec_hand(disp);
    }
}

uint16_t ARPS_GetFaultMask(void)
{
    return s_fault_mask;
}

bool ARPS_IsFaulted(void)
{
    return s_fault;
}
