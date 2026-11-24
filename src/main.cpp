#include "main.h"
#include "lemlib/api.hpp"

// Change these ports to match the robot. A negative port reverses that motor.
pros::MotorGroup leftDrive({1, 2});
pros::MotorGroup rightDrive({-3, -4});
pros::Motor intakeFull(7);
pros::Motor intakeHalf(8);

pros::Controller master(pros::E_CONTROLLER_MASTER);

// Change the track width, wheel size and rpm to match the robot.
lemlib::Drivetrain drivetrain(&leftDrive, &rightDrive,
                              12,                         // track width (inches)
                              lemlib::Omniwheel::NEW_325, // wheel size
                              450,                        // wheel rpm
                              2);                         // horizontal drift

// LemLib requires these. They are only used for autonomous movements.

// Forward/backward movement
lemlib::ControllerSettings lateralController(10,   // kP (proportional gain)
                                             0,    // kI (integral gain)
                                             3,    // kD (derivative gain)
                                             3,    // anti-windup range (inches)
                                             1,    // small error range (inches)
                                             100,  // small error timeout (milliseconds)
                                             3,    // large error range (inches)
                                             500,  // large error timeout (milliseconds)
                                             20);  // slew (max acceleration, 0 = off)

// Turning
lemlib::ControllerSettings angularController(2,    // kP (proportional gain)
                                             0,    // kI (integral gain)
                                             10,   // kD (derivative gain)
                                             3,    // anti-windup range (degrees)
                                             1,    // small error range (degrees)
                                             100,  // small error timeout (milliseconds)
                                             3,    // large error range (degrees)
                                             500,  // large error timeout (milliseconds)
                                             0);   // slew (max acceleration, 0 = off)

lemlib::OdomSensors sensors(nullptr, nullptr, nullptr, nullptr, nullptr);

lemlib::Chassis chassis(drivetrain, lateralController, angularController, sensors);

void initialize() {}
void disabled() {}
void competition_initialize() {}
void autonomous() {}

void opcontrol() {
	while (true) {
		// Drive: left stick = forward/back, right stick = turn
		int forward = master.get_analog(ANALOG_LEFT_Y);
		int turn = master.get_analog(ANALOG_RIGHT_X);
		chassis.arcade(forward, turn);

		// Intake: R1 = one way, R2 = the other way
		if (master.get_digital(DIGITAL_R1)) {
			intakeFull.move(127);
			intakeHalf.move(127);
		} else if (master.get_digital(DIGITAL_R2)) {
			intakeFull.move(-127);
			intakeHalf.move(-127);
		} else {
			intakeFull.move(0);
			intakeHalf.move(0);
		}

		pros::delay(20);
	}
}
