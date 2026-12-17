#ifndef __DHAND_H
#define __DHAND_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>

typedef struct DHand_Parameter
{
	float r[3];
} DHand_Parameter;

typedef struct HandSpace
{
    float target_angle[5];
    float current_anlge[5];
} HandSpace;

typedef struct DHand_OperationSpace
{
	float scale;
} DHand_OperationSpace;

typedef struct DHand_ArmParams
{
	double L;
} DHand_ArmParams;

typedef struct Dexterous_Hand
{
	HandSpace joint_space;
	DHand_OperationSpace operation_space;
	DHand_Parameter parameter;
	DHand_ArmParams arm_params[2];
	bool state;
} Dexterous_Hand;

void DHand_init(void);
uint8_t HandBend(int seg, char direction, double val);

uint8_t DHand_Sync(uint8_t count, uint8_t start_finger, const float angles[]);
void DHand_Straight(void);
void DHand_Demo(void);
void DHand_MotorEnable(bool enable);
void DHand_MotorStop(void);
void DHand_Palm(bool open);

float DHand_PulleyMmToAngle(float mm);
float DHand_PulleyAngleToMm(float deg);

uint8_t DHand_PalmBend(float mm, float vel);

uint8_t DHand_PalmStraight(float vel);

void DHand_PalmBendGet(float *angle_deg, float *mm);

uint8_t DHand_ParsePalmBend(const uint8_t *d, uint8_t len, float *mm_out);

uint8_t DHand_HandlePalmBend(const uint8_t *d, uint8_t len);

bool DHand_HandleCommand(uint8_t func, const uint8_t *d, uint8_t len);

#endif
