#include "robot.hpp"
#include "controller_menu.hpp"

// Change these ports to match the robot. A negative port reverses that motor.
pros::MotorGroup leftDrive({-1, -11});
pros::MotorGroup rightDrive({10, 4});
pros::Motor intakeFull(-9);
pros::Motor intakeHalf(14);
pros::MotorGroup lift({5, -6}); // Mirrored lift motors on ports 5 and 6.
pros::Motor clawhalf(2);
pros::MotorGroup toggle({7, -9}); // Mirrored toggle motors on ports 7 and 15.
pros::Distance clawdistance(12);
pros::Optical optical_sensor(3);
pros::Optical optical_sensor2(13); // Second color sensor. Change 13 to its real port.


const int CLAW_OUT_TIME = 300;

// -------------------------- IMU -----------------------------------

pros::Imu imu(18);

// -------------------------Tracking---------------------------
pros::Rotation vertical_sensor(8);

lemlib::TrackingWheel vertical_tracking_wheel( 
	&vertical_sensor,
	lemlib::Omniwheel::NEW_275,0
);

//------------------- AUTO TOGGLE CODE ------------------------

// Picked on the brain screen before each match (tap the RED/BLUE button).
ToggleColor ourColor = ToggleColor::RED;

ToggleColor read_color(pros::Optical& sensor) {
	if (sensor.get_proximity() < 150) return ToggleColor::NONE;

	double hue = sensor.get_hue();
	if (hue < 25 || hue > 330) return ToggleColor::RED;
	if (hue > 35 && hue < 80)  return ToggleColor::YELLOW;
	if (hue > 180 && hue < 260) return ToggleColor::BLUE;
	return ToggleColor::NONE;
}

// Uses the first sensor that sees something; if it sees nothing, checks the second one.
ToggleColor read_toggle_color() {
	ToggleColor color = read_color(optical_sensor);
	if (color != ToggleColor::NONE) return color;
	return read_color(optical_sensor2);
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
	optical_sensor.set_led_pwm(100);
	optical_sensor2.set_led_pwm(100);
	chassis.calibrate();
	controller_menu::start();
}
void disabled() {}
void competition_initialize() {}

void opcontrol() {
	int screenLoops = 0;
	bool liftHomed = false;
	controller.clear();
	std::uint32_t clawOutUntil = 0;
	bool flipping = false;
	std::uint32_t flipStart = 0;
	while (true) {

		int forward = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
		int turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
		chassis.arcade(forward, turn);

		
		if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
			lift.tare_position_all();
			liftHomed = true;
		}

		double liftPos = lift.get_position();
		bool liftAtTop = LIFT_TOP != 0 && (LIFT_TOP > 0 ? liftPos >= LIFT_TOP : liftPos <= LIFT_TOP);

		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
			if (liftAtTop) lift.brake(); else lift.move(200);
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

		if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
			flipping = false;
			toggle.move(-127);
		} else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
			flipping = false;
			toggle.move(127);
		} else if (flipping) {
			if (color == ourColor || pros::millis() - flipStart > 2000) {
				flipping = false;
				toggle.brake();
			} else {
				toggle.move(-127);
			}
		} else {
			toggle.brake();
		}

		if (++screenLoops >= 10) {
			screenLoops = 0;
			controller.print(2, 0, "%4.0f  %s", liftPos, liftHomed ? " HOMED" : "NOHOME");
		}

		pros::delay(20);
	}
}
