#include "robotics/control/pid_controller.hpp"

namespace robot {

PIDController::PIDController(double kp, double ki, double kd, double dt, double max_output)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      dt_(dt),
      max_output_(max_output),
      integral_(0.0),
      prev_error_(0.0),
      first_run_(true) {}

void PIDController::reset() {
    integral_ = 0.0;
    prev_error_ = 0.0;
    first_run_ = true;
}

double PIDController::update(double setpoint, double measurement) {
    double error = setpoint - measurement;

    integral_ += error * dt_;

    double derivative = 0.0;
    if (!first_run_) {
        derivative = (error - prev_error_) / dt_;
    }

    prev_error_ = error;
    first_run_ = false;

    double output = kp_ * error + ki_ * integral_ + kd_ * derivative;

    if (output > max_output_) output = max_output_;
    if (output < -max_output_) output = -max_output_;

    if ((output >= max_output_ && error > 0) ||
        (output <= -max_output_ && error < 0)) {
        integral_ -= error * dt_;
    }

    return output;
}

}  // namespace robot
