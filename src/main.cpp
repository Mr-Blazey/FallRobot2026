#include "main.h"
#include "lemlib/api.hpp"

// Change these ports to match the robot. A negative port reverses that motor.
pros::MotorGroup leftDrive({1, 2});
pros::MotorGroup rightDrive({-3, -4});
pros::Motor intakeFull(7);
pros::Motor intakeHalf(8);



// -------------------- IMU -----------------------------------


pros::Imu imu(16);


// -------------------------Tracking---------------------------
pros::Rotation vertical_sensor(4);


lemlib::TrackingWheel vertical_tracking_wheel( 
	&vertical_sensor,
	lemlib::Omniwheel::NEW_2,0
);


// -------------------- CONTROLLER ----------------------------

pros::Controller controller(pros::E_CONTROLLER_MASTER);

// Change the track width, wheel size and rpm to match the robot.
lemlib::Drivetrain drivetrain(&leftDrive, &rightDrive,
                              12,                         // track width (inches)
                              lemlib::Omniwheel::NEW_325, // wheel size
                              450,                        // wheel rpm
                              2);                         // horizontal drift


lemlib::OdomSensors sensors(nullptr, nullptr, nullptr, nullptr, nullptr);

lemlib::ControllerSettings lateral_controller(
	9,   // kP - Lowered significantly to prevent violent launching
	0.001,     // kI
	0,    // kD - Adjusted relative to the new kP
	3,     // anti-windup
	1.5,     // small error range (inches)
	100,   // small error timeout (ms)
	5.5,     // large error range (inches) <-- Increased to give it space to slow down
	500,   // large error timeout (ms)
	20	     // maximum acceleration / slew <-- Lowered to smooth out the initial start
);

lemlib::ControllerSettings angular_controller(
	2,      // kP
	0,      // kI
	13,     // kD
	3,      // anti-windup
	1,      // small error range (degrees)
	100,    // small error timeout (ms)
	1,      // large error range (degrees)
	500,    // large error timeout (ms)
	0       // maximum acceleration / slew
);


lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);

void initialize() {}
void disabled() {}
void competition_initialize() {}
void autonomous() {}

void opcontrol() {
	while (true) {
		// Drive: left stick = forward/back, right stick = turn
		int forward = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
		chassis.arcade(forward, turn);

		// Intake: R1 = one way, R2 = the other way
		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
			intakeFull.move(200);
			intakeHalf.move(200);
		} else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
			intakeFull.move(-200);
			intakeHalf.move(-200);
		} else {
			intakeFull.move(0);
			intakeHalf.move(0);
		}

		pros::delay(20);
	}
}
