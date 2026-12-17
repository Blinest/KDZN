#include "DHand.h"
#include "Robot.h"
#include "proto.h"
#include "cmsis_os2.h"
#include "usart.h"
#include "Motor/Motor.h"
#include "Kinematics/hand_kinematics.h"
#include <stdio.h>
#include "math.h"
#include "Sensor/Sensor.h"

#define DHAND_FINGERS        5

#define DHAND_FINGER_1_ID    7
#define DHAND_MOTOR_FIRST    DHAND_FINGER_1_ID
#define DHAND_MOTOR_LAST     (DHAND_MOTOR_FIRST + DHAND_FINGERS - 1)
#define DHAND_PALM_ID        12

#define DHAND_ANGLE_SCALE    100.0f

#define DHAND_PALM_BEND_MAX_MM   20.0f
#define DHAND_PALM_BEND_VEL      10.0f
#define DHAND_PALM_RETURN_VEL    10.0f

#define DHAND_PALM_STROKE_MM 50.0f
#define DHAND_PALM_VEL       10.0f

#define DHAND_PALM_BEND_MOTORS   DHAND_PALM_ID
#define DHAND_PALM_BEND_FIRST    (DHAND_MOTOR_FIRST - 1u)

static float s_palm_bend_angle_deg[DHAND_PALM_BEND_MOTORS];
static float s_palm_bend_mm[DHAND_PALM_BEND_MOTORS];

float DHand_PulleyMmToAngle(float mm)
{

    const uint8_t idx = (uint8_t)(DHAND_PALM_BEND_FIRST);
    return Pulley_MmToAngle(&global_motor[idx].pulley, mm);
}

float DHand_PulleyAngleToMm(float deg)
{
    const uint8_t idx = (uint8_t)(DHAND_PALM_BEND_FIRST);
    return Pulley_AngleToMm(&global_motor[idx].pulley, deg);
}

static float _palm_displacement_from_mm(uint8_t motor_idx, float mm)
{
    const GlobalMotor *m = &global_motor[motor_idx];
    const float circ = Pulley_Circumference(&m->pulley);
    const float dao  = (float)m->stepper_motor.daocheng;
    if (circ <= 0.0f || dao <= 0.0f) return 0.0f;
    return mm * dao / circ;
}

static bool _finger_to_motor(uint8_t finger, uint8_t *motor_idx)
{
    if (finger < 1u || finger > DHAND_FINGERS) return false;
    const uint8_t m = (uint8_t)(DHAND_MOTOR_FIRST + finger - 1u);
    if (m < 1u || m > MOTOR_NUM) return false;
    *motor_idx = (uint8_t)(m - 1u);
    return true;
}

static bool _palm_motor(uint8_t *motor_idx)
{
    if (DHAND_PALM_ID < 1u || DHAND_PALM_ID > MOTOR_NUM) return false;
    *motor_idx = (uint8_t)(DHAND_PALM_ID - 1u);
    return true;
}

static uint8_t _dhand_first_idx(void) { return (uint8_t)(DHAND_MOTOR_FIRST - 1u); }

void DHand_init(void)
{

    for (int s = 0; s < 2; s++) {
        robot.DHand.arm_params[s].L = 0.0;
    }
    for (int k = 0; k < 3; k++) robot.DHand.parameter.r[k] = 0.0f;

    robot.DHand.operation_space.scale = 0.0f;

    for (int i = 0; i < DHAND_FINGERS; i++) {
        robot.DHand.joint_space.target_angle[i]  = 0.0f;
        robot.DHand.joint_space.current_anlge[i] = 0.0f;
    }

    for (int i = 0; i < DHAND_PALM_BEND_MOTORS; i++) {
        s_palm_bend_angle_deg[i] = 0.0f;
        s_palm_bend_mm[i]        = 0.0f;
    }

    robot.DHand.state = false;
}

uint8_t DHand_PalmBend(float mm, float vel)
{
    if (isnan(mm) || isinf(mm)) return 1;
    if (fabsf(mm) > DHAND_PALM_BEND_MAX_MM) {

        mm = (mm > 0.0f) ? DHAND_PALM_BEND_MAX_MM : -DHAND_PALM_BEND_MAX_MM;
    }
    if (DHAND_PALM_BEND_FIRST + DHAND_PALM_BEND_MOTORS > MOTOR_NUM) return 3;

    if (vel <= 0.0f) vel = DHAND_PALM_BEND_VEL;

    float target[DHAND_PALM_BEND_MOTORS];

    for (int i = 0; i < DHAND_PALM_BEND_MOTORS; i++) {
        const uint8_t idx = (uint8_t)(DHAND_PALM_BEND_FIRST + i);

        s_palm_bend_mm[i]        = mm;
        s_palm_bend_angle_deg[i] = DHand_PulleyMmToAngle(mm);

        target[i] = _palm_displacement_from_mm(idx, mm);
    }

    motor_sync_control(DHAND_PALM_BEND_MOTORS, DHAND_PALM_BEND_FIRST, target);

    (void)vel;

    return 0;
}

uint8_t DHand_PalmStraight(float vel)
{

    return DHand_PalmBend(0.0f, vel);
}

void DHand_PalmBendGet(float *angle_deg, float *mm)
{
    for (int i = 0; i < DHAND_PALM_BEND_MOTORS; i++) {
        if (angle_deg) angle_deg[i] = s_palm_bend_angle_deg[i];
        if (mm)        mm[i]        = s_palm_bend_mm[i];
    }
}

uint8_t HandBend(int seg, char direction, double val)
{
    uint8_t idx;
    if (!_finger_to_motor((uint8_t)seg, &idx)) return 1;

    float theta_deg = (float)val;
    if (direction == 1) theta_deg = -theta_deg;

    const float theta_rad = HandKinematics_Deg2Rad(theta_deg);

    const float target = HandKinematics_MotorTarget((uint8_t)seg, theta_rad);

    robot.DHand.joint_space.target_angle[seg - 1] = theta_deg;

    motor_run((int)idx, DHAND_PALM_BEND_VEL, target, 0);

    return 0;
}

uint8_t fingerBend(int seg, char direction, double val)
{
    return HandBend(seg, direction, val);
}

uint8_t DHand_Sync(uint8_t count, uint8_t start_finger, const float angles[])
{
    if (count == 0u || count > DHAND_FINGERS) return 1;
    if (start_finger < 1u) start_finger = 1u;
    if ((uint16_t)start_finger + count - 1u > DHAND_FINGERS) {
        count = (uint8_t)(DHAND_FINGERS - start_finger + 1u);
    }
    if (count == 0u) return 1;

    uint8_t start_idx;
    if (!_finger_to_motor(start_finger, &start_idx)) return 1;

    for (uint8_t i = 0u; i < count; i++) {
        robot.DHand.joint_space.target_angle[start_finger - 1u + i] = angles[i];
    }

    motor_sync_control(count, start_idx, (float *)angles);
    return 0;
}

void DHand_Straight(void)
{
    for (int i = 0; i < DHAND_FINGERS; i++) {
        robot.DHand.joint_space.target_angle[i] = 0.0f;
        robot.DHand.joint_space.current_anlge[i] = 0.0f;
    }

    float zeros[DHAND_FINGERS] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    motor_sync_control(DHAND_FINGERS, _dhand_first_idx(), zeros);
}

void DHand_Demo(void)
{

    for (int round = 0; round < 2; round++) {
        for (int f = 1; f <= DHAND_FINGERS; f++) {
            HandBend(f, 1, (double)(5 * f));
            osDelay(150);
        }
        osDelay(200);
        DHand_Straight();
        osDelay(300);
    }
}

void DHand_MotorEnable(bool enable)
{
    for (uint8_t m = 1u; m <= DHAND_PALM_ID && m <= MOTOR_NUM; m++) {
        motor_enable(global_motor[m - 1u].id, enable);
        if (!enable) global_motor[m - 1u].state = false;
        osDelay(1);
    }
    robot_set_dhand_state(enable);
}

void DHand_MotorStop(void)
{
    for (uint8_t m = 1u; m <= DHAND_PALM_ID && m <= MOTOR_NUM; m++) {
        motor_single_control((uint8_t)(m - 1u), 0u, 0.0f, 0.0f);
        motor_enable(global_motor[m - 1u].id, false);
        global_motor[m - 1u].state = false;
        osDelay(1);
    }
    robot_set_dhand_state(false);
}

void DHand_Palm(bool open)
{
    uint8_t idx;
    if (!_palm_motor(&idx)) return;

    motor_single_control(idx, (uint8_t)(open ? 0u : 1u),
                         DHAND_PALM_STROKE_MM, DHAND_PALM_VEL);
}

uint8_t DHand_ParsePalmBend(const uint8_t *d, uint8_t len, float *mm_out)
{
    if (d == NULL || mm_out == NULL) return 1;
    if (len < 2u) return 1;

    const int16_t raw = (int16_t)(((uint16_t)d[0] << 8) | (uint16_t)d[1]);
    float mm = (float)raw / DHAND_ANGLE_SCALE;

    if (isnan(mm) || isinf(mm)) return 1;

    uint8_t rc = 0;
    if (mm > DHAND_PALM_BEND_MAX_MM) {
        mm = DHAND_PALM_BEND_MAX_MM;
        rc = 2;
    } else if (mm < -DHAND_PALM_BEND_MAX_MM) {
        mm = -DHAND_PALM_BEND_MAX_MM;
        rc = 2;
    }

    *mm_out = mm;
    return rc;
}

uint8_t DHand_HandlePalmBend(const uint8_t *d, uint8_t len)
{
    float mm = 0.0f;

    const uint8_t parse_rc = DHand_ParsePalmBend(d, len, &mm);
    if (parse_rc == 1) return 1;

    const uint8_t rc = DHand_PalmBend(mm, 0.0f);

    if (rc != 0) return rc;
    return (parse_rc == 2) ? 3 : 0;
}

bool DHand_HandleCommand(uint8_t func, const uint8_t *d, uint8_t len)
{
    switch (func)
    {

        case PROTO_C_FINGER_BEND:
            if (len < 4) break;
            HandBend((int)d[0], (char)d[1],
                     (double)(((uint16_t)d[2] << 8) | d[3]) / DHAND_ANGLE_SCALE);
            return true;

        case PROTO_C_FINGER_CUSTOM: {
            if (len < 1) break;
            const uint8_t count = d[0];
            if (count == 0u || count > DHAND_FINGERS) break;
            if ((uint16_t)len < (uint16_t)(1u + (uint16_t)count * 4u)) break;

            for (uint8_t i = 0u; i < count; i++) {
                const uint8_t  finger = d[1 + i * 4];
                const uint8_t  dir    = d[2 + i * 4];
                const uint16_t ang    = (uint16_t)(((uint16_t)d[3 + i * 4] << 8) | d[4 + i * 4]);
                HandBend((int)finger, (char)dir, (double)ang / DHAND_ANGLE_SCALE);
            }
            return true;
        }

        case PROTO_C_FINGER_DEMO:
            DHand_Demo();
            return true;

        case PROTO_C_FINGER_STRAIGHT:
            DHand_Straight();
            return true;

        case PROTO_C_HAND_MOTOR_ON:
            DHand_MotorEnable(true);
            return true;

        case PROTO_C_HAND_MOTOR_OFF:
            DHand_MotorEnable(false);
            return true;

        case PROTO_C_HAND_MOTOR_STOP:
            DHand_MotorStop();
            return true;

        case PROTO_C_PALM_BEND:

            (void)DHand_HandlePalmBend(d, len);
            return true;

        case PROTO_C_PALM_STRAIGHT:
            (void)DHand_PalmStraight(0.0f);
            return true;

        case PROTO_C_PALM_OPEN:
            DHand_Palm(true);
            return true;

        case PROTO_C_PALM_CLOSE:
            DHand_Palm(false);
            return true;

        default:
            break;
    }
    return false;
}

