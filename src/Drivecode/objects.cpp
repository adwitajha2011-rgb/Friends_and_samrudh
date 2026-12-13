#include "drivecode/objects.hpp"
#include "main.h"

//Left motors 
// pros::Motor left_1 (-2, pros::MotorGears::blue);
// pros::Motor left_2 (-5, pros::MotorGears::blue);
// pros::Motor left_3 (3, pros::MotorGears::blue);

pros::Controller controller(pros::E_CONTROLLER_MASTER);

pros::MotorGroup left_group({1,4,0}, pros::MotorGears::blue);

//Right motors 
// pros::Motor right_1 (-8, pros::MotorGears::blue);
// pros::Motor right_2 (-10, pros::MotorGears::blue);
// pros::Motor right_3 (7, pros::MotorGears::blue);

pros::MotorGroup right_group({7,10,0}, pros::MotorGears::blue);

//Drivetrain 
lemlib::Drivetrain drivetrain (
    &left_group, 
    &right_group,
    0,
    3.25,
    360,
    0
);

//Chassis
lemlib::OdomSensors odomsensors (
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr
);

lemlib::ControllerSettings lateralController (
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0
);

lemlib::ControllerSettings angularController (
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0
);

lemlib::Chassis chassis (
    drivetrain,
    lateralController,
    angularController,
    odomsensors
);

