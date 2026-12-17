#ifndef __HAND_KINEMATICS_H
#define __HAND_KINEMATICS_H

#include <stdint.h>
#include <stdbool.h>
#include "Motor/Motor.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HAND_FINGER_JOINTS   3

#define HAND_FINGER_COUNT    5

#define HAND_FINGER_FIRST_MOTOR_IDX  (MOTOR_HAND_FIRST_ID - 1u)

typedef struct {
    float c[HAND_FINGER_JOINTS - 1];
    float d[HAND_FINGER_JOINTS];
} HandFingerParams_t;

void HandKinematics_Init(void);

bool HandKinematics_SetParams(uint8_t finger, const HandFingerParams_t *p);

bool HandKinematics_GetParams(uint8_t finger, HandFingerParams_t *p);

bool HandKinematics_SplitAngle(uint8_t finger, float theta_tot,
                               float th[HAND_FINGER_JOINTS]);

float HandKinematics_StrandDelta(uint8_t finger, float theta_tot);

float HandKinematics_MotorAngle(uint8_t finger, float theta_tot);

float HandKinematics_MotorTarget(uint8_t finger, float theta_tot);

static inline float HandKinematics_Deg2Rad(float deg)
{
    return deg * 0.0174532925199433f;
}

#ifdef __cplusplus
}
#endif

#endif
