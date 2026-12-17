#include "Robot.h"

Robot robot;

void Robot_init(void)
{
    CR_init();
    DHand_init();
}

void robot_set_cr_state(bool enabled)
{
    robot.CR.state = enabled;
}

void robot_set_dhand_state(bool enabled)
{
    robot.DHand.state = enabled;
}
