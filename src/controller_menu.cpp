#include "controller_menu.hpp"
#include "autons.hpp"
#include "robot.hpp"
#include <atomic>
#include <cstdio>
#include <cmath>
#include <cstring>

// Brain selector adapted from github.com/ThePoloDinosaur/Vex--V5.
namespace {
enum Auton {
	DRIVERWALL,
	SIDEWALL,
	SKILLS,
	ONLY_TOGGLE,
	PID_LATERAL,
	PID_ANGULAR,
	PLACEHOLDER_4
};


// Default auton
std::atomic<Auton> selected_auton{DRIVERWALL};


bool on_more_screen = false;
bool checking_sensors = false;


// ============================================================
// GUI COLORS
// ============================================================

const int BLACK      = 0x000000;
const int WHITE      = 0xFFFFFF;

const int DARK_GRAY  = 0x202020;
const int GRAY       = 0x404040;
const int LIGHT_GRAY = 0x808080;

const int RED        = 0xE53935;
const int BLUE       = 0x2979FF;
const int GREEN      = 0x32CD75;

const int RED_DARK   = 0x551515;
const int BLUE_DARK  = 0x112C58;
const int GREEN_DARK = 0x164D2C;


// ============================================================
// SCREEN SIZE
// ============================================================


constexpr int SCREEN_WIDTH  = 480;
constexpr int SCREEN_HEIGHT = 240;


// ============================================================
// BUTTON STRUCTURE
// ============================================================


struct Button {
	int x1;
	int y1;
	int x2;
	int y2;
};


// ============================================================
// BUTTON LOCATIONS
// ============================================================
const Button driverwall_button = {20, 65, 225, 150};
const Button sidewall_button = {255, 65, 460, 150};
const Button skills_button = {20, 158, 225, 198};
const Button more_button = {255, 158, 460, 198};
const Button sensor_button = {15, 58, 311, 124};
const Button back_button = {8, 8, 88, 42};


const Button only_toggle_button = {321, 58, 464, 124};
const Button lateral_button = {15, 132, 158, 198};
const Button angular_button = {168, 132, 311, 198};
const Button placeholder_4_button = {321, 132, 464, 198};

// ============================================================
// DRAW BUTTON
// ============================================================

void draw_button(const Button& button, int fill_color, int border_color) {


	// Fill
	pros::screen::set_pen(fill_color);
	pros::screen::fill_rect(button.x1, button.y1, button.x2, button.y2);

	// Border
	pros::screen::set_pen(border_color);
	pros::screen::draw_rect(button.x1, button.y1, button.x2, button.y2);
}


void print_centered(pros::text_format_e_t format, int char_width, int center_x, int y, const char* text) {
	int text_width = std::strlen(text) * char_width;
	pros::screen::print(format, center_x - text_width / 2, y, "%s", text);
}


// ============================================================
// DRAW CENTERED BUTTON TEXT
// ============================================================


void draw_button_text(const Button& button, const char* text) {
	int center_x = (button.x1 + button.x2) / 2;
	int center_y = (button.y1 + button.y2) / 2;
	pros::screen::set_pen(WHITE);
	print_centered(pros::E_TEXT_MEDIUM, 10, center_x, center_y - 7, text);
}


// ============================================================
// GET AUTON NAME
// ============================================================

const char* get_auton_name() {


	switch (selected_auton) {

		case DRIVERWALL:
			return "DRIVER WALL";

		case SIDEWALL:
			return "SIDE WALL";

		case SKILLS:
			return "SKILLS";

		case ONLY_TOGGLE:
			return "ONLY TOGGLE";

		case PID_LATERAL:
			return "PID LATERAL";

		case PID_ANGULAR:
			return "PID ANGULAR";

		case PLACEHOLDER_4:
			return "PLACEHOLDER 4";
	}

	return "UNKNOWN";
}


bool more_auton_selected() {
	return selected_auton != DRIVERWALL && selected_auton != SIDEWALL && selected_auton != SKILLS;
}


void draw_battery() {

	pros::screen::set_pen(DARK_GRAY);
	pros::screen::fill_rect(405, 10, 479, 40);
	int battery = pros::battery::get_capacity();
	pros::screen::set_pen(LIGHT_GRAY);
	pros::screen::print(pros::E_TEXT_LARGE, 420, 18, "%d%%", battery);
}


void draw_selected_bar() {
	pros::screen::set_pen(GRAY);
	pros::screen::fill_rect(15, 224, 465, 239);
	pros::screen::set_pen(WHITE);
	pros::screen::print(pros::E_TEXT_SMALL, 25, 229, "SELECTED: %s", get_auton_name());
}


void draw_pose() {

	lemlib::Pose pose = chassis.getPose();

	char text[96];
	// This robot has no configured lift distance sensor.
	std::snprintf(text, sizeof(text), "X: %.2f, Y: %.2f, Heading: %.2f, Lift: --", pose.x, pose.y, pose.theta);
	pros::screen::set_pen(GRAY);
	pros::screen::fill_rect(15, 204, 465, 220);
	pros::screen::set_pen(WHITE);
	pros::screen::print(pros::E_TEXT_SMALL, 25, 209, "%s", text);
}


// ============================================================
// DRAW AUTON SELECTOR
// ============================================================


void draw_auton_gui() {

	pros::screen::set_pen(BLACK);
	pros::screen::fill_rect(0, 50, SCREEN_WIDTH - 1, SCREEN_HEIGHT - 1);

	// --------------------------------------------------------
	// HEADER
	// --------------------------------------------------------
	pros::screen::set_pen(DARK_GRAY);
	pros::screen::fill_rect(0, 0, 479, 49);

	// Header title
	pros::screen::set_pen(WHITE);
	print_centered(pros::E_TEXT_LARGE, 20, 240, 8, "AUTON SELECTOR");

	// --------------------------------------------------------
	// BATTERY
	// --------------------------------------------------------
	draw_battery();

	// --------------------------------------------------------
	// DRIVER WALL BUTTON
	// --------------------------------------------------------
	draw_button(driverwall_button, selected_auton == DRIVERWALL ? RED : RED_DARK, RED);
	draw_button_text(driverwall_button, "DRIVER WALL");

	// --------------------------------------------------------
	// SIDE WALL BUTTON
	// --------------------------------------------------------
	draw_button(sidewall_button, selected_auton == SIDEWALL ? BLUE : BLUE_DARK, BLUE);
	draw_button_text(sidewall_button, "SIDE WALL");

	// --------------------------------------------------------
	// SKILLS BUTTON
	// --------------------------------------------------------
	draw_button(skills_button, selected_auton == SKILLS ? GREEN : GREEN_DARK, GREEN);
	draw_button_text(skills_button, "SKILLS");

	// --------------------------------------------------------
	// MORE BUTTON
	// --------------------------------------------------------
	draw_button(more_button, more_auton_selected() ? LIGHT_GRAY : GRAY, LIGHT_GRAY);
	draw_button_text(more_button, "MORE");

	// --------------------------------------------------------
	// SELECTED BAR
	// --------------------------------------------------------
	draw_selected_bar();
	draw_pose();
}


void draw_more_button(const Button& button, Auton auton, const char* text) {
	draw_button(button, selected_auton == auton ? LIGHT_GRAY : GRAY, LIGHT_GRAY);
	draw_button_text(button, text);
}


// Read the physical sensors directly so this page also works before the
// tracking wheel is included in LemLib odometry. Viewing it never zeros them.
double wheel_start_inches = 0;

void draw_sensor_values() {
	pros::screen::set_pen(BLACK);
	pros::screen::fill_rect(12, 68, 470, 195);
	pros::screen::set_pen(WHITE);
	const auto wheel = vertical_sensor.get_position();
	const int wheelPort = vertical_sensor.get_port();
	if (wheel == PROS_ERR)
		pros::screen::print(pros::E_TEXT_MEDIUM, 16, 80, "Wheel P%d: check port / connection", wheelPort);
	else
	{
		pros::screen::print(pros::E_TEXT_MEDIUM, 16, 80, "Wheel P%d: %.2f deg", wheelPort, wheel / 100.0);
		pros::screen::print(pros::E_TEXT_MEDIUM, 16, 112, "Distance: %.2f in", vertical_tracking_wheel.getDistanceTraveled() - wheel_start_inches);
	}

	const int imuPort = imu.get_port();
	const auto status = static_cast<unsigned>(imu.get_status());
	if (status == pros::E_IMU_STATUS_ERROR)
		pros::screen::print(pros::E_TEXT_MEDIUM, 16, 145, "IMU P%d: check port / connection", imuPort);
	else if (status & pros::E_IMU_STATUS_CALIBRATING)
		pros::screen::print(pros::E_TEXT_MEDIUM, 16, 145, "IMU P%d: calibrating", imuPort);
	else {
		const double heading = imu.get_heading();
		if (std::isfinite(heading))
			pros::screen::print(pros::E_TEXT_MEDIUM, 16, 145, "IMU P%d: heading %.2f deg", imuPort, heading);
		else
			pros::screen::print(pros::E_TEXT_MEDIUM, 16, 145, "IMU P%d: reading unavailable", imuPort);
	}
}

void draw_sensor_page() {
	wheel_start_inches = vertical_tracking_wheel.getDistanceTraveled();
	pros::screen::set_pen(BLACK);
	pros::screen::fill_rect(0, 0, 479, 239);
	draw_button(back_button, GRAY, LIGHT_GRAY);
	draw_button_text(back_button, "< BACK");
	print_centered(pros::E_TEXT_MEDIUM, 10, 240, 16, "SENSOR CHECK");
	draw_sensor_values();
}

void draw_more_gui() {
	pros::screen::set_pen(BLACK);
	pros::screen::fill_rect(0, 50, SCREEN_WIDTH - 1, SCREEN_HEIGHT - 1);
	pros::screen::set_pen(DARK_GRAY);
	pros::screen::fill_rect(0, 0, 479, 49);
	pros::screen::set_pen(WHITE);
	print_centered(pros::E_TEXT_LARGE, 20, 240, 8, "MORE");
	draw_battery();
	draw_button(back_button, GRAY, LIGHT_GRAY);
	draw_button_text(back_button, "< BACK");


	draw_button(sensor_button, GRAY, LIGHT_GRAY);
	draw_button_text(sensor_button, "SENSOR CHECK");
	draw_more_button(only_toggle_button, ONLY_TOGGLE, "ONLY TOGGLE");
	draw_more_button(lateral_button, PID_LATERAL, "PID LATERAL");
	draw_more_button(angular_button, PID_ANGULAR, "PID ANGULAR");
	draw_more_button(placeholder_4_button, PLACEHOLDER_4, "PLACEHOLDER 4");
	draw_selected_bar();
	draw_pose();
}


// ============================================================
// CHECK BUTTON COLLISION
// ============================================================


bool inside_button(const Button& button, int x, int y) {
	return x >= button.x1 && x <= button.x2 && y >= button.y1 && y <= button.y2;
}


// ============================================================
// AUTON SELECTOR TASK
// ============================================================

void auton_selector_task() {

	int last_press_count = 0;

	int battery_loops = 0;

	int pose_loops = 0;
	pros::delay(100);

	draw_auton_gui();


	while (true) {

		pros::screen_touch_status_s_t touch = pros::screen::touch_status();


		// ----------------------------------------------------
		// HANDLE NEW TOUCH
		// ----------------------------------------------------

		const bool editable = pros::competition::is_disabled() || (!pros::competition::is_connected() && !pros::competition::is_autonomous());
		if (editable && touch.touch_status == pros::E_TOUCH_PRESSED && touch.press_count != last_press_count) {


			last_press_count = touch.press_count;

			int x = touch.x;
			int y = touch.y;


			if (checking_sensors) {
				if (inside_button(back_button, x, y)) {
					checking_sensors = false;
					draw_more_gui();
				}
			} else if (on_more_screen) {


				if (inside_button(back_button, x, y)) {


					on_more_screen = false;

					draw_auton_gui();
				}


				else if (inside_button(sensor_button, x, y)) {
					checking_sensors = true;
					draw_sensor_page();
				}
				else if (inside_button(only_toggle_button, x, y)) {


					selected_auton = ONLY_TOGGLE;

					draw_more_gui();
				}


				else if (inside_button(lateral_button, x, y)) {


					selected_auton = PID_LATERAL;

					draw_more_gui();
				}


				else if (inside_button(angular_button, x, y)) {


					selected_auton = PID_ANGULAR;

					draw_more_gui();
				}


				else if (inside_button(placeholder_4_button, x, y)) {


					selected_auton = PLACEHOLDER_4;

					draw_more_gui();
				}
			}


			else {


				// ------------------------------------------------
				// DRIVER WALL
				// ------------------------------------------------


				if (inside_button(driverwall_button, x, y)) {


					selected_auton = DRIVERWALL;

					draw_auton_gui();
				}


				// ------------------------------------------------
				// SIDE WALL
				// ------------------------------------------------


				else if (inside_button(sidewall_button, x, y)) {


					selected_auton = SIDEWALL;

					draw_auton_gui();
				}


				// ------------------------------------------------
				// SKILLS
				// ------------------------------------------------


				else if (inside_button(skills_button, x, y)) {


					selected_auton = SKILLS;

					draw_auton_gui();
				}


				// ------------------------------------------------
				// MORE
				// ------------------------------------------------


				else if (inside_button(more_button, x, y)) {


					on_more_screen = true;

					draw_more_gui();
				}
			}
		}


		// ----------------------------------------------------
		// UPDATE BATTERY DISPLAY
		// ----------------------------------------------------


		battery_loops++;


		if (battery_loops >= 50) {


			battery_loops = 0;

			if (!checking_sensors) draw_battery();
		}


		pose_loops++;


		if (pose_loops >= 5) {


			pose_loops = 0;

			if (checking_sensors) draw_sensor_values();
			else draw_pose();
		}

		pros::delay(20);
	}
}
}

void controller_menu::start() {
	static pros::Task task(auton_selector_task);
}

void autonomous() {
	// Add this robot's match routines to the corresponding slots.
	switch (selected_auton.load()) {
	case DRIVERWALL: driverwall_auton(); break;
	case SIDEWALL: sidewall(); break;
	case SKILLS: skills_auton(); break;
	case ONLY_TOGGLE: only_toggle_auton(); break;
	case PID_LATERAL: pid_lateral_auton(); break;
	case PID_ANGULAR: pid_angular_auton(); break;
	case PLACEHOLDER_4: break;
	}
}
