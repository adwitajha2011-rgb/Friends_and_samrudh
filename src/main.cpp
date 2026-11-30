#include "main.h"
#include "drivecode/objects.hpp"
#include "drivecode/intake.hpp"
#include "liblvgl/llemu.hpp"

void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}

void initialize() {
	pros::lcd::initialize();
	pros::lcd::set_text(1, "Hello PROS User!");

	pros::lcd::register_btn1_cb(on_center_button);
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

pros::Controller controller(pros::E_CONTROLLER_MASTER);

void opcontrol() {
  while (true) {
       int throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
       int turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
       
       chassis.arcade(throttle, turn);
       
       intake_control();
	   
	   lift_control()
       
       pros::delay(10);
    }
}
