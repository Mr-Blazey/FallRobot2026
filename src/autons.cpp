#include "autons.hpp"
#include "robot.hpp"

void pid_lateral_auton() {


	chassis.setPose(0, 0, 0);
	chassis.moveToPoint(0,48,5000);

}


void pid_angular_auton() {


	chassis.setPose(0, 0, 0);
	angular_test_turn(90);
	pros::delay(4200);
	angular_test_turn(180);
	pros::delay(4200);
	angular_test_turn(270);
	pros::delay(4200);
	angular_test_turn(0);

	leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
}

void pid_lateral_auton() {
	leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

	chassis.setPose(0, 0, 0);
	const double start = vertical_tracking_wheel.getDistanceTraveled();
	double maxDist = 0;
	const std::uint32_t startTime = pros::millis();

	chassis.moveToPoint(0, 24, 3000);
	while (chassis.isInMotion()) {
		maxDist = std::max(maxDist, vertical_tracking_wheel.getDistanceTraveled() - start);
		pros::delay(10);
	}
	const double seconds = (pros::millis() - startTime) / 1000.0;

	for (int i = 0; i < 30; i++) {
		maxDist = std::max(maxDist, vertical_tracking_wheel.getDistanceTraveled() - start);
		pros::delay(10);
	}
	const double finalDist = vertical_tracking_wheel.getDistanceTraveled() - start;

	controller.print(1, 0, "%.2f max%.2f %.1fs  ", finalDist, maxDist, seconds);

	leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
}