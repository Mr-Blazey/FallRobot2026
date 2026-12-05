#include "autons.hpp"
#include "robot.hpp"
#include <algorithm>



double heading_error(double target) {
	double error = target - chassis.getPose().theta;
	while (error > 180) error -= 360;
	while (error < -180) error += 360;
	return error;
}

void angular_test_turn(int target) {
	double overshoot = 0;
	const std::uint32_t startTime = pros::millis();

	chassis.turnToHeading(target, 1000);
	while (chassis.isInMotion()) {
		overshoot = std::max(overshoot, -heading_error(target));
		pros::delay(10);
	}
	const double seconds = (pros::millis() - startTime) / 1000.0;

	for (int i = 0; i < 30; i++) {
		overshoot = std::max(overshoot, -heading_error(target));
		pros::delay(10);
	}

	controller.print(2, 0, "%d e%.1f o%.1f %.1fs  ", target, heading_error(target), overshoot, seconds);
}

void approach_cup(int stop_mm, int timeout_ms) {
	const std::uint32_t start = pros::millis();

	while (pros::millis() - start < timeout_ms) {
		int mm = clawdistance.get_distance();
		if (mm <= stop_mm) break;

		int power = (mm - stop_mm) / 3;
		power = std::clamp(power, 20, 80);

		leftDrive.move(power);
		rightDrive.move(power);
		pros::delay(10);
	}

	leftDrive.brake();
	rightDrive.brake();
}

void move_lift(double target, int timeout_ms) {
	target = std::clamp(target, 0.0, LIFT_TOP);
	const std::uint32_t start = pros::millis();

	while (pros::millis() - start < timeout_ms) {
		double error = target - lift.get_position();
		if (std::abs(error) < 10) break;

		int power = std::clamp(static_cast<int>(error / 3), -127, 127);
		if (std::abs(power) < 25) power = error > 0 ? 25 : -25;

		lift.move(power);
		pros::delay(10);
	}

	lift.brake();
}

void lift_up(int timeout_ms) {
	move_lift(LIFT_TOP, timeout_ms);
}

void lift_down(int timeout_ms) {
	move_lift(0, timeout_ms);
}

void pid_angular_auton() {
	leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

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
void driverwall_auton() {
}

void skills_auton() {
}

// Runs the lift up for a set time (stops early if it reaches the top).
void lift_up_for(int time_ms) {
	const std::uint32_t endTime = pros::millis() + time_ms;
	while (pros::millis() < endTime && lift.get_position() < LIFT_TOP) {
		lift.move(127);
		pros::delay(10);
	}
	lift.brake();
}

void only_toggle_auton() {
	const double FORWARD_INCHES = 5;     // How far to drive out from the wall.
	const double FINAL_FORWARD_INCHES = 3; // Small drive forward at the end.
	const double WALL_Y = -2;            // Aim a little past the start so it backs into the wall.

	chassis.setPose(0, 0, 0);

	// 1. Lift up for 2 seconds.
	lift_up_for(2000);

	// 2. Drive forward 5 inches.
	chassis.moveToPoint(0, FORWARD_INCHES, 1500);
	chassis.waitUntilDone();

	// 3. Lift all the way down.
	lift_down();

	// 4. Drive backwards into the wall (times out against the wall).
	chassis.moveToPoint(0, WALL_Y, 1500, {.forwards = false});
	chassis.waitUntilDone();

	// 5. Lift up for 2 seconds.
	lift_up_for(2000);

	// 6. Drive forward a bit.
	chassis.setPose(0, 0, 0); // Reset against the wall.
	chassis.moveToPoint(0, FINAL_FORWARD_INCHES, 1000);
	chassis.waitUntilDone();
}

void sidewall() {
	chassis.setPose(0, 0, 0);
	chassis.turnToHeading(90,1000);
	chassis.waitUntilDone();
	pros::delay(4500);
	chassis.turnToHeading(180,1000);
	chassis.waitUntilDone();
	pros::delay(4500);
	chassis.turnToHeading(270,1000);
	chassis.waitUntilDone();
	pros::delay(4500);
	chassis.turnToHeading(0,1000);
}
