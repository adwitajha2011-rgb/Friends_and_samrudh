#include "drivecode/intake.hpp"
#include "drivecode/objects.hpp"

//Motors
pros::Motor intake_motor(19,pros::MotorGears::blue);


//Intake control
void intake_control() {
    if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
        intake_motor.move_velocity(127);
    } else if(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
        intake_motor.move_velocity(-127);
    } else {
        intake_motor.move_velocity(0);
    }
}

//Intake stop
void intake_stop() {
    intake_motor.move_velocity(0);
}