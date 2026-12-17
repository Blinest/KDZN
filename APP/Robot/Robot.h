#ifndef __ROBOT_H
#define __ROBOT_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include "CR/CR.h"
#include "DHand/DHand.h"

typedef struct Robot
{
	Dexterous_Hand DHand;
	ContinuumRobot CR;
	bool state;
} Robot;

extern Robot robot;

void Robot_init(void);

void robot_set_cr_state(bool enabled);
void robot_set_dhand_state(bool enabled);

void CR_init(void);
uint8_t armBend(int seg, char direction, double val);
uint8_t armBend_edit(int seg, char direction, double val, double g_u, double g_r,
                     double g_d, double g_l, double seg1_limit, double seg2_limit);
void auto_straight(void);
void armRotate(float theta_deg, float step_deg);
void action_group_demo(void);
int direction_to_index(char direction);
double tendonCompensation(int seg, char direction, double angle_deg);

void DHand_init(void);
uint8_t HandBend(int seg, char direction, double val);
uint8_t fingerBend(int seg, char direction, double val);

#endif
