#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen.
brain  Brain;

//The motor constructor takes motors as (port, ratio, reversed), so for example
//motor LeftFront = motor(PORT1, ratio6_1, false);
//motor LeftMiddle = motor(PORT2, ratio18_1, false);
//motor LeftBack = motor(PORT3, ratio18_1, false);
//motor RightFront = motor(PORT1, ratio6_1, false);
//motor RightMiddle = motor(PORT2, ratio18_1, false);
//motor RightBack = motor(PORT3, ratio18_1, false);
//motor Intake = motor(PORT20, ratio18_1, true);
//motor Outtake = motor(PORT21, ratio18_1, false);

//Add your devices below, and don't forget to do the same in robot-config.h:


void vexcodeInit( void ) {
  // nothing to initialize
}