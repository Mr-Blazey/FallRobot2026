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
	chassis.setPose(0, 0, 0);

	chassis.moveToPoint(0, 80, 5000);
	chassis.waitUntilDone();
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

	chassis.setPose(0, 0, 0);

	// 1. Lift up for 2 seconds.
	lift_up_for(350);

	// 2. Drive forward 5 inches.
	chassis.moveToPoint(0, 8, 900);
	chassis.waitUntilDone();

	// 3. Lift all the way down.
	lift_down();

	// 4. Drive backwards into the wall (times out against the wall).
	chassis.moveToPoint(0, -2, 1300, {.forwards = false});
	chassis.waitUntilDone();

	// 5. Lift up for half a second
	lift_up_for(350);

	// 6. Drive forward a bit.
	chassis.setPose(0, 0, 0); // Reset against the wall.
	chassis.moveToPoint(0, 5, 1000);
	chassis.waitUntilDone();
}

void sidewall() {
	const double GOAL_DISTANCE = 18; // How far to drive to the goal after turning.

	chassis.setPose(0, 0, 0);

	// 1. Lift up for a moment.
	lift_up_for(350);

	// 2. Drive forward.
	chassis.moveToPoint(0, 8, 600);
	chassis.waitUntilDone();

	// 3. Lift all the way down.
	lift_down();

	// 4. Drive backwards into the wall (times out against the wall).
	chassis.moveToPoint(0, -2, 1300, {.forwards = false});
	chassis.waitUntilDone();

	// 5. Lift up for a moment.
	lift_up_for(350);

	// 6. Drive forward a bit (end of the toggle part).
	chassis.setPose(0, 0, 0); // Reset against the wall.
	chassis.moveToPoint(0, 5, 1000);
	chassis.waitUntilDone();

	// 7. Drive forward 12 more inches.
	chassis.moveToPoint(0, 14.5, 1500);
	chassis.waitUntilDone();

	// 8. Turn 90 degrees to the left.
	chassis.turnToHeading(270, 1000);
	chassis.waitUntilDone();

	// 9. Drive to the goal. Slower top speed so it doesn't overshoot, and
	// minSpeed makes it stop once it reaches the goal instead of backing up to correct.
	chassis.moveToPoint(-GOAL_DISTANCE, 14.5, 2000, {.maxSpeed = 40, .minSpeed = 1});
	chassis.waitUntilDone();
	leftDrive.brake();
	rightDrive.brake();

	// 10. Lift all the way down.
	lift_down();

	// 11. Open the claw to drop the preload.
	clawPiston.set_value(true);
	pros::delay(300); // Give the piston time to open before the auton ends.
}
