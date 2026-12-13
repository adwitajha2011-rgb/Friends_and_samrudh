#include "drivecode/lift.hpp"
#include "drivecode/objects.hpp"

pros::Motor lift_motor(12,pros::MotorGears::green);

const double LIFT_DOWN = 0.0;
const double LIFT_UP = 600.0;

void lift_init() {
    lift_motor.set_brake_mode(pros::MotorBrake::hold);
    lift_motor.set_encoder_units(pros::MotorUnits::degrees);
    lift_motor.tare_position(); 
}

void lift_control() {
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
        lift_motor.move(127);
    } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
        lift_motor.move(-127);
    } else {
        lift_motor.brake(); 
    }
}

