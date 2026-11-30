#include "drivecode/objects.hpp"
#include "main.h"
using namespace std;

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


void opcontrol(){
    left_motors.tare_postion();
    right_motors.tare_postion();

    const double speed_cap = 0.85; //max speed cap at 85% cuz of drift
    const double FF_V = 0.9; // feedforward voltage boost for the drifting side (0.9V) --> make more if not breaking thru 
    const double slew_rate = 0.05; //small rate when driving to minus cuz of slip/frict

    //encoder sync pid consts
    const double kP = 0.0015;
    const double kI = 0.0001;
    double integral_err = 0.0;

    //note if robot weaves/wiggles kP is too high
    // if robot still drifts, PID gains are not strong enough or FF_V is too low or kP too low

    double smoothed_throttle = 0.0;

    while (true) {
        // joystick inps
        double raw_throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y) / 127.0;
        double raw_turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X) / 127.0;

        //accel ramping so the robot gradually ramps up
        smoothed_throttle += slew_rate * (raw_throttle - smoothed_throttle);

        //apply speed cap so there's reserved power to give
        double target_throttle = smoothed_throttle * speed_cap;
        double target_turn = raw_turn * speed_cap;

        //base voltages (in mv)
        double base_left = (target_throttle + target_turn) * 12000.0;
        double base_right = (target_throttle - target_turn) * 12000.0;

        // centering joystick then sync loop
        if (abs(raw_turn) < 0.05 && abs(target_throttle) > 0.05) {
            
            // read encoder pos
            double left_pos = left_motors.get_position();
            double right_pos = right_motors.get_position();

            // Error = Left position - Right position (assuming right side is the dragging/bent channel)
            double pos_error = left_pos - right_pos;

            // accumulate integral error with anti-windup clamping
            integral_error += pos_error;
            if (integral_error > 2000) integral_error = 2000;
            if (integral_error < -2000) integral_error = -2000;

            // pid correction calc
            double sync_correction = (pos_error * kP) + (integral_error * kI);

            // apply constant feedforward boost + PID correction to the high fric side
            base_right += (FF_V * 1000.0) + (sync_correction * 1000.0);
            base_left  -= (sync_correction * 1000.0);

        } else {
            // reset integral accumulator when turning or if stopped
            integral_error = 0.0;

            if (target_throttle > 0.05) {
                base_right += (FF_V * 1000.0);
            }
        }

        // sending voltage to the motor grps
        left_motors.move_voltage(base_left);
        right_motors.move_voltage(base_right);

        pros::delay(10);
    }
}