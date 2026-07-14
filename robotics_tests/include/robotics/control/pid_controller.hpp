#pragma once

namespace robot {

class PIDController {
public:
    PIDController(double kp, double ki, double kd, double dt, double max_output = 1e6);

    void reset();
    double update(double setpoint, double measurement);

    double integral() const { return integral_; }
    double prevError() const { return prev_error_; }

private:
    double kp_;
    double ki_;
    double kd_;
    double dt_;
    double max_output_;
    double integral_;
    double prev_error_;
    bool first_run_;
};

}  // namespace robot
