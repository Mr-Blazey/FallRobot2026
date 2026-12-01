#include "autons.hpp"
#include "robot.hpp"

void driverwall_auton() {
}


void skills_auton() {
}


void only_toggle_auton() {
}


void pid_lateral_auton() {


	chassis.setPose(0, 0, 0);
	chassis.moveToPoint(0,48,5000);

}


void pid_angular_auton() {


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
