#include "drivecode/objects.hpp"
#include "main.h"
using namespace std;

//Left motors 
pros::Motor left_1 (1, pros::MotorGears::blue);
pros::Motor left_2 (2, pros::MotorGears::blue);
pros::Motor left_3 (3, pros::MotorGears::blue);

pros::MotorGroup left_group({1, 2, 3}, pros::MotorGears::blue);

//Right motors 
pros::Motor right_1 (-4, pros::MotorGears::blue);
pros::Motor right_2 (-5, pros::MotorGears::blue);
pros::Motor right_3 (-6, pros::MotorGears::blue);

pros::MotorGroup right_group({-4, -5, -6}, pros::MotorGears::blue);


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

