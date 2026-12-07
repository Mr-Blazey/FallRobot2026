#pragma once

#include "main.h"
#include "lemlib/api.hpp"

// These devices and settings are defined once in main.cpp and shared with autonomous code.
extern pros::MotorGroup leftDrive, rightDrive, lift;
extern pros::Motor intakeFull, intakeHalf;
extern pros::Controller controller;
extern pros::Imu imu;
extern pros::Rotation vertical_sensor;
extern lemlib::TrackingWheel vertical_tracking_wheel;
extern lemlib::ControllerSettings lateral_controller, angular_controller;
extern lemlib::Chassis chassis;
extern pros::Distance clawdistance;
extern pros::adi::DigitalOut clawPiston;
inline constexpr double LIFT_TOP = 2451;

enum class ToggleColor {RED, YELLOW, BLUE, NONE};
extern ToggleColor ourColor;
extern pros::MotorGroup toggle;
