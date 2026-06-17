#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen
brain  Brain;

// VEXcode device constructors
controller Controller1 = controller(primary);
motor leftMotorA = motor(PORT1, ratio18_1, false);
motor leftMotorB = motor(PORT3, ratio18_1, false);
motor_group LeftDriveSmart = motor_group(leftMotorA, leftMotorB);
motor rightMotorA = motor(PORT2, ratio18_1, true);
motor rightMotorB = motor(PORT4, ratio18_1, true);
motor_group RightDriveSmart = motor_group(rightMotorA, rightMotorB);
drivetrain Drivetrain = drivetrain(LeftDriveSmart, RightDriveSmart, 319.19, 295, 40, mm, 1);
motor MotorGroup5MotorA = motor(PORT5, ratio18_1, false);
motor MotorGroup5MotorB = motor(PORT6, ratio18_1, false);
motor_group MotorGroup5 = motor_group(MotorGroup5MotorA, MotorGroup5MotorB);
motor Motor7 = motor(PORT7, ratio18_1, false);
motor Motor8 = motor(PORT8, ratio18_1, false);
motor Motor9 = motor(PORT7, ratio18_1, false);
motor Motor10 = motor(PORT8, ratio18_1, false);
pneumatics wings = pneumatics(Brain.ThreeWirePort.A);

// VEXcode generated functions
// define variable for remote controller enable/disable
bool RemoteControlCodeEnabled = true;
// define variables used for controlling motors based on controller inputs
bool Controller1LeftShoulderControlMotorsStopped = true;
bool Controller1RightShoulderControlMotorsStopped = true;

bool Controller1UpDownButtonsControlMotorsStopped = true;
bool Controller1XBButtonsControlMotorsStopped = true;
bool Controller1LeftRightButtonsControlMotorsStopped = true;
bool Controller1YAButtonsControlMotorsStopped = true;

bool DrivetrainLNeedsToBeStopped_Controller1 = true;
bool DrivetrainRNeedsToBeStopped_Controller1 = true;
digital_out dig1 = digital_out( Brain.ThreeWirePort.H );

// define a task that will handle monitoring inputs from Controller1
int rc_auto_loop_function_Controller1() {
  // process the controller input every 20 milliseconds
  // update the motors based on the input values
  Motor7.setStopping(hold);
  Motor8.setStopping(hold);
  Motor9.setStopping(hold);
  Motor10.setStopping(hold);
  while(true) {
    Motor7.setStopping(hold);
    Motor8.setStopping(hold);
    Motor9.setStopping(hold);
    Motor10.setStopping(hold);
    MotorGroup5.setStopping(hold);
    if(RemoteControlCodeEnabled) {
      // calculate the drivetrain motor velocities from the controller joystick axies
      // left = Axis3 + Axis1
      // right = Axis3 - Axis1
      int drivetrainLeftSideSpeed = Controller1.Axis3.position() + Controller1.Axis1.position();
      int drivetrainRightSideSpeed = Controller1.Axis3.position() - Controller1.Axis1.position();
      
      // check if the value is inside of the deadband range
      if (drivetrainLeftSideSpeed < 5 && drivetrainLeftSideSpeed > -5) {
        // check if the left motor has already been stopped
        if (DrivetrainLNeedsToBeStopped_Controller1) {
          // stop the left drive motor
          LeftDriveSmart.stop();
          // tell the code that the left motor has been stopped
          DrivetrainLNeedsToBeStopped_Controller1 = false;
        }
      } else {
        DrivetrainLNeedsToBeStopped_Controller1 = true;
      }
      if (drivetrainRightSideSpeed < 5 && drivetrainRightSideSpeed > -5) {
        if (DrivetrainRNeedsToBeStopped_Controller1) {
          RightDriveSmart.stop();
          DrivetrainRNeedsToBeStopped_Controller1 = false;
        }
      } else {
        DrivetrainRNeedsToBeStopped_Controller1 = true;
      }
      
      if (DrivetrainLNeedsToBeStopped_Controller1) {
        LeftDriveSmart.setVelocity(drivetrainLeftSideSpeed, percent);
        LeftDriveSmart.spin(forward);
      }
      if (DrivetrainRNeedsToBeStopped_Controller1) {
        RightDriveSmart.setVelocity(drivetrainRightSideSpeed, percent);
        RightDriveSmart.spin(forward);
      }
      if (Controller1.ButtonL1.pressing()) {
        MotorGroup5.spin(forward);
        Controller1LeftShoulderControlMotorsStopped = false;
      } else if (Controller1.ButtonL2.pressing()) {
        MotorGroup5.spin(reverse);
        Controller1LeftShoulderControlMotorsStopped = false;
      } else if (!Controller1LeftShoulderControlMotorsStopped) {
        MotorGroup5.setStopping(hold);
        MotorGroup5.stop();
        MotorGroup5.setStopping(hold);
        Controller1LeftShoulderControlMotorsStopped = true;
      }




      if (Controller1.ButtonR1.pressing()) {
        Motor7.spin(forward);
        Controller1RightShoulderControlMotorsStopped = false;
      } else if (Controller1.ButtonR2.pressing()) {
        Motor7.spin(reverse);
        Controller1RightShoulderControlMotorsStopped = false;
      } else if (!Controller1RightShoulderControlMotorsStopped) {
        Motor7.setStopping(hold);
        Motor7.stop();
        Motor7.setStopping(hold);
        Controller1RightShoulderControlMotorsStopped = true;
      }



      if (Controller1.ButtonRight.pressing()) {
        Motor8.spin(forward);
        Controller1LeftRightButtonsControlMotorsStopped = false;
      } else if (Controller1.ButtonDown.pressing()) {
        Motor8.spin(reverse);
        Controller1UpDownButtonsControlMotorsStopped = false;
      } else if (!Controller1UpDownButtonsControlMotorsStopped) {
        Motor8.setStopping(hold);
        Motor8.stop();
        Motor8.setStopping(hold);
        Controller1UpDownButtonsControlMotorsStopped = true;
      } else if (!Controller1LeftRightButtonsControlMotorsStopped) {
        Motor8.setStopping(hold);
        Motor8.stop();
        Motor8.setStopping(hold);
        Controller1LeftRightButtonsControlMotorsStopped = true;
      }


      if (Controller1.ButtonY.pressing()) {
        Motor8.spin(forward);
        Controller1YAButtonsControlMotorsStopped = false;
      } else if (Controller1.ButtonB.pressing()) {
        Motor8.spin(reverse);
        Controller1XBButtonsControlMotorsStopped = false;
      } else if (!Controller1YAButtonsControlMotorsStopped) {
        Motor9.setStopping(hold);
        Motor9.stop();
        Motor9.setStopping(hold);
        Controller1YAButtonsControlMotorsStopped = true;
      } else if (!Controller1XBButtonsControlMotorsStopped) {
        Motor9.setStopping(hold);
        Motor9.stop();
        Motor9.setStopping(hold);
        Controller1XBButtonsControlMotorsStopped = true;
      }





      if (Controller1.ButtonX.pressing())
      {
      wings.open();
      }
      else if (Controller1.ButtonA.pressing())
      {
        wings.close();
      }
    }
    // wait before repeating the process
    wait(20, msec);
  }
  return 0;
}

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * 
 * This should be called at the start of your int main function.
 */
void vexcodeInit( void ) {
  task rc_auto_loop_task_Controller1(rc_auto_loop_function_Controller1);
}