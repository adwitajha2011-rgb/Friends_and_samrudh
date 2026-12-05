#include "main.h"
#include "drivecode/objects.hpp"
using namespace std;
pros::Controller controller(pros::E_CONTROLLER_MASTER);

void on_center_button() {}

void initialize() {}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

// global state variables so they persist across loop iterations
double integral_err = 0.0;
double smoothed_throttle = 0.0;

void updateDriveSync() {
    const double speed_cap = 0.85; //max speed cap at 85% cuz of drift
    const double FF_V = 0.9; // feedforward voltage boost for the drifting side (0.9V) --> make more if not breaking thru 
    const double slew_rate = 0.05; //small rate when driving to minus cuz of slip/frict

    //encoder sync pid consts
    const double kP = 0.0015;
    const double kI = 0.0001;
    // sync_correction = (pos_error * kP) + (integral_err * kI)
    // kP (0.0015): small proportional gain for smooth correction without weaving
    // kI (0.0001): tiny integral gain to slowly push past bent axle friction (max 0.2V boost = 2000 * 0.0001 * 1000mV) 

    //note if robot weaves/wiggles kP is too high
    // if robot still drifts, PID gains are not strong enough or FF_V is too low or kP too low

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
        integral_err += pos_error;
        if (integral_err > 2000) integral_err = 2000;
        if (integral_err < -2000) integral_err = -2000;

        // pid correction calc
        double sync_correction = (pos_error * kP) + (integral_err * kI);

        // apply constant feedforward boost + PID correction to the high fric side
        base_right += (FF_V * 1000.0) + (sync_correction * 1000.0);
        base_left  -= (sync_correction * 1000.0);

    } else {
        // reset integral accumulator when turning or if stopped
        integral_err = 0.0;

        if (target_throttle > 0.05) {
            base_right += (FF_V * 1000.0);
        }
    }

    // sending voltage to the motor grps
    left_motors.move_voltage(base_left);
    right_motors.move_voltage(base_right);
}

void opcontrol(){
    left_motors.tare_position();
    right_motors.tare_position();

    while (true) {
        updateDriveSync();
        pros::delay(10);
    }
}