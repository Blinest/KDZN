#include "hand_kinematics.h"
#include "Motor/Motor.h"

static HandFingerParams_t s_finger[HAND_FINGER_COUNT];

void HandKinematics_Init(void)
{
    for (uint8_t i = 0; i < HAND_FINGER_COUNT; i++) {

        s_finger[i].c[0] = 1.0f;
        s_finger[i].c[1] = 1.0f;

        s_finger[i].d[0] = 15.0f;
        s_finger[i].d[1] = 15.0f;
        s_finger[i].d[2] = 15.0f;
    }
}

bool HandKinematics_SetParams(uint8_t finger, const HandFingerParams_t *p)
{
    if (finger < 1u || finger > HAND_FINGER_COUNT) return false;
    if (p == NULL) return false;

    s_finger[finger - 1u] = *p;
    return true;
}

bool HandKinematics_GetParams(uint8_t finger, HandFingerParams_t *p)
{
    if (finger < 1u || finger > HAND_FINGER_COUNT) return false;
    if (p == NULL) return false;

    *p = s_finger[finger - 1u];
    return true;
}

bool HandKinematics_SplitAngle(uint8_t finger, float theta_tot,
                               float th[HAND_FINGER_JOINTS])
{
    if (finger < 1u || finger > HAND_FINGER_COUNT) return false;
    if (th == NULL) return false;

    const HandFingerParams_t *p = &s_finger[finger - 1u];

    const float denom = 1.0f + p->c[0] + p->c[0] * p->c[1];
    if (denom < 1e-6f) return false;

    th[0] = theta_tot / denom;
    th[1] = p->c[0] * th[0];
    th[2] = p->c[1] * th[1];
    return true;
}

float HandKinematics_StrandDelta(uint8_t finger, float theta_tot)
{
    float th[HAND_FINGER_JOINTS];

    if (!HandKinematics_SplitAngle(finger, theta_tot, th)) return 0.0f;

    const HandFingerParams_t *p = &s_finger[finger - 1u];

    const float k = p->d[0] + p->c[0] * p->d[1] + p->c[0] * p->c[1] * p->d[2];
    return -th[0] * k;
}

float HandKinematics_MotorAngle(uint8_t finger, float theta_tot)
{
    const float strand = HandKinematics_StrandDelta(finger, theta_tot);

    const uint8_t motor_idx = (uint8_t)(HAND_FINGER_FIRST_MOTOR_IDX + finger - 1u);
    if (motor_idx >= MOTOR_NUM) return 0.0f;

    return Pulley_MmToAngle(&global_motor[motor_idx].pulley, strand);
}

float HandKinematics_MotorTarget(uint8_t finger, float theta_tot)
{
    const float strand = HandKinematics_StrandDelta(finger, theta_tot);

    const uint8_t motor_idx = (uint8_t)(HAND_FINGER_FIRST_MOTOR_IDX + finger - 1u);
    if (motor_idx >= MOTOR_NUM) return 0.0f;

    const GlobalMotor *m = &global_motor[motor_idx];
    const float circ = Pulley_Circumference(&m->pulley);
    const float dao  = (float)m->stepper_motor.daocheng;
    if (circ <= 0.0f || dao <= 0.0f) return 0.0f;

    return strand * dao / circ;
}
