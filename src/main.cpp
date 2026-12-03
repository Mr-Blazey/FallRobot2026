#include "robot.hpp"
#include "controller_menu.hpp"

// Change these ports to match the robot. A negative port reverses that motor.
pros::MotorGroup leftDrive({-1, -11});
pros::MotorGroup rightDrive({3, 4});
pros::Motor intakeFull(-9);
pros::Motor intakeHalf(14);
pros::MotorGroup lift({5, -6}); // Mirrored lift motors on ports 5 and 6.
pros::Motor liftMotor5(5);
pros::Motor liftMotor6(-6);
pros::Motor clawhalf(2);
pros::MotorGroup toggle({7, 8}); // Mirrored toggle motors on ports 7 and 8.
pros::Distance clawdistance(12);
pros::Optical optical_sensor(13);

const int CLAW_OUT_TIME = 300;
const double LIFT_TOP = 2451;

// -------------------------- IMU -----------------------------------

pros::Imu imu(16);

// -------------------------Tracking---------------------------
pros::Rotation vertical_sensor(10);

lemlib::TrackingWheel vertical_tracking_wheel( 
	&vertical_sensor,
	lemlib::Omniwheel::NEW_275,0
);

//------------------- AUTO TOGGLE CODE ------------------------

enum class ToggleColor {RED, YELLOW, BLUE, NONE};

ToggleColor ourColor = ToggleColor::RED;

ToggleColor read_toggle_color() {
	if (optical_sensor.get_proximity() < 150) return ToggleColor::NONE;

	double hue = optical_sensor.get_hue();
	if (hue < 25 || hue > 330) return ToggleColor::RED;
	if (hue > 35 && hue < 80)  return ToggleColor::YELLOW;
	if (hue > 180 && hue < 260) return ToggleColor::BLUE;
	return ToggleColor::NONE;
}

// -------------------- CONTROLLER ----------------------------

// Driver controls
//   Left stick up/down drives forward/back. Right stick left/right turns.
//   Hold R1 to raise the lift or R2 to lower it. L1 spins the claw in, L2 spins it out.
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// Change the track width, wheel size and rpm to match the robot.
lemlib::Drivetrain drivetrain(&leftDrive, &rightDrive,
                              11.25,                         // track width (inches)
                              lemlib::Omniwheel::NEW_275, // wheel size
                              450,                        // wheel rpm
                              8);                         // horizontal drift

lemlib::OdomSensors sensors(
				&vertical_tracking_wheel, // vert tracking wheel 1
				nullptr, // vert tracking wheel 2
				nullptr, //horiz tracking wheel 1
				nullptr, //horiz tracking wheel 2
				&imu // IMU
			);

lemlib::ControllerSettings lateral_controller(
	10,   // kP 
	0.,     // kI
	3,    // kD 
	3,     // anti-windup
	1,     // small error range (inches)
	100,   // small error timeout (ms)
	3,     // large error range (inches) 
	500,   // large error timeout (ms)
	20	     // maximum acceleration / slew <-- Lowered to smooth out the initial start
);

lemlib::ControllerSettings angular_controller(
	2,      // kP
	0,      // kI
	10,     // kD
	3,      // anti-windup
	1,      // small error range (degrees)
	100,    // small error timeout (ms)
	3,      // large error range (degrees)
	500,    // large error timeout (ms)
	0       // maximum acceleration / slew
);

// Combine the drive motors, straight-line and turning settings, and sensors into the object we drive.
lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);

void initialize() {
	lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	lift.tare_position_all();
	clawhalf.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
	toggle.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	chassis.calibrate();
	controller_menu::start();
}
void disabled() {}
void competition_initialize() {}

void opcontrol() {
	double distStart = vertical_tracking_wheel.getDistanceTraveled();
	int distLoops = 0;
	std::uint32_t clawOutUntil = 0;
	bool flipping = false;
	std::uint32_t flipStart = 0;
	while (true) {

		int forward = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
		chassis.arcade(forward, turn);

		
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
			lift.tare_position_all();
		}

		double lift5Pos = liftMotor5.get_position();
		double lift6Pos = liftMotor6.get_position();
		bool lift5AtTop = LIFT_TOP != 0 && (LIFT_TOP > 0 ? lift5Pos >= LIFT_TOP : lift5Pos <= LIFT_TOP);
		bool lift6AtTop = LIFT_TOP != 0 && (LIFT_TOP > 0 ? lift6Pos >= LIFT_TOP : lift6Pos <= LIFT_TOP);

		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
			if (lift5AtTop) liftMotor5.brake(); else liftMotor5.move(200);
			if (lift6AtTop) liftMotor6.brake(); else liftMotor6.move(200);
		} else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
			lift.move(-200);
		} else {
			lift.brake();
		}


		//claw controls
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
			clawOutUntil = pros::millis() + CLAW_OUT_TIME;
		}

		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
			clawOutUntil = 0;
			clawhalf.move(-200);
		} else if (pros::millis() < clawOutUntil) {
			clawhalf.move(200);
		} else {
			clawhalf.brake();
		}

		ToggleColor color = read_toggle_color();

		if (!flipping && color != ToggleColor::NONE && color != ourColor) {
			flipping = true;
			flipStart = pros::millis();
		}

		if (flipping) {
			if (color == ourColor || pros::millis() - flipStart > 2000) {
				flipping = false;
				toggle.brake();
			} else {
				toggle.move(127);
			}
		} else {
			toggle.brake();
		}

		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
			distStart = vertical_tracking_wheel.getDistanceTraveled();
		}
		if (++distLoops >= 10) {
			distLoops = 0;
			controller.print(0, 0, "Dist: %.2f in    ", vertical_tracking_wheel.getDistanceTraveled() - distStart);
		}
		if (distLoops == 5) {
			controller.print(2, 0, "Lift %.0f %.0f      ", lift5Pos, lift6Pos);
		}

		pros::delay(20);
	}
}
