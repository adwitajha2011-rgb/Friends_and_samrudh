#include "drivecode/objects.hpp"

pros::motor_group left_motors({1,6, 2}); // ask team which ports should be reversed in both left and right motor goups
pros::motor_group right_motors({3, 4, 5});

lemlib::Drivetrain drivetrain(
    &left_motors,
    &right_motors,
    0,
    lemlib::Omniwheel::NEW_325,
    360,
    0
);

Chassis(Drivetrain drivetrain, ControllerSettings linearSettings, ControllerSettings angluarSettings, 
        OdomSensors sensors, DriveCurve* throttleCurve = &defaultDriveCurve, 
        DriveCurve* steerCruve = &defaultDriveCurve);

lemlib::Chassis chassis(
    drivetrain,
    lateralController,
    angularController,
    odomSensors
);

lemlib::ControllerSettings lateralController(
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
);


lemlib::ControllerSettings angularController(
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
    0,
);


lemlib::OdomSensors odomsensors(
    nullptr,
    nullptr,
    nullptr,
    nullptr,
    nullptr,
);


pros::Controller controller(pros::E_CONTROLLER_MASTER);