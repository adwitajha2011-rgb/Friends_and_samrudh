#include "drivecode/objects.hpp"
#include "main.h"


pros::Controller controller(pros::E_CONTROLLER_MASTER);

pros::MotorGroup left_group({1,4,0}, pros::MotorGears::blue);


pros::MotorGroup right_group({7,9,0}, pros::MotorGears::blue);

//Drivetrain 
lemlib::Drivetrain drivetrain (
    &left_group, 
    &right_group,
    3.25,
    360,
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

