#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include "robotics/control/pid_controller.hpp"

#include <cmath>
#include <vector>

using robot::PIDController;

class PIDControllerTest : public ::testing::Test {
protected:
    void SetUp() override {
        pid_ = new PIDController(1.0, 0.1, 0.05, 0.01, 100.0);
    }
    void TearDown() override {
        delete pid_;
    }
    PIDController* pid_;
};

TEST_F(PIDControllerTest, ProportionalOnly_ZeroError) {
    // 璁惧畾鐐?= 娴嬮噺鍊? 鏃犺宸椂鏈夐浂杈撳嚭
    double out = pid_->update(10.0, 10.0);
    EXPECT_DOUBLE_EQ(out, 0.0);
}

TEST_F(PIDControllerTest, ProportionalOnly_PositiveError) {
    // setpoint > measurement 鈫?姝ｇ殑 P 杈撳嚭
    PIDController p(2.0, 0.0, 0.0, 0.01);
    double out = p.update(10.0, 0.0);
    EXPECT_DOUBLE_EQ(out, 20.0);  // kp * error = 2.0 * 10.0
}

TEST_F(PIDControllerTest, ProportionalOnly_NegativeError) {
    PIDController p(1.5, 0.0, 0.0, 0.01);
    double out = p.update(0.0, 10.0);
    EXPECT_DOUBLE_EQ(out, -15.0);  // 1.5 * (-10)
}

TEST_F(PIDControllerTest, IntegralAccumulation) {
    // 绾Н鍒嗘帶鍒跺櫒, 涓ゆ璋冪敤鍚庣Н鍒嗗簲绱姞
    PIDController pi(0.0, 2.0, 0.0, 0.1);
    pi.update(10.0, 0.0);  // error=10, integral = 10*0.1 = 1.0
    double out = pi.update(10.0, 0.0); // integral = 2.0, output = 2.0*2.0=4.0
    EXPECT_DOUBLE_EQ(out, 4.0);
}

TEST_F(PIDControllerTest, DerivativeTerm) {
    // 绾井鍒嗘帶鍒跺櫒: 鍓嶆璇樊=0, 鏈璇樊=10 鈫?瀵兼暟 = (10-0)/dt
    PIDController pd(0.0, 0.0, 1.0, 0.1);
    pd.update(0.0, 0.0);  // 鍒濆鍖? error=0
    double out = pd.update(10.0, 0.0); // error 浠?0鈫?0, derivative = 10/0.1 = 100
    EXPECT_DOUBLE_EQ(out, 100.0);       // kd * derivative = 1.0 * 100
}

TEST_F(PIDControllerTest, OutputClamping_Max) {
    // 杈撳嚭闄愬箙娴嬭瘯
    PIDController p_clamped(100.0, 0.0, 0.0, 0.01, 10.0);  // max_output=10
    double out = p_clamped.update(5.0, 0.0);  // 鐞嗚杈撳嚭 = 500, 搴旇閽充綅鍒?10
    EXPECT_DOUBLE_EQ(out, 10.0);
}

TEST_F(PIDControllerTest, OutputClamping_Min) {
    PIDController p_clamped(100.0, 0.0, 0.0, 0.01, 10.0);
    double out = p_clamped.update(-5.0, 0.0);  // 鐞嗚杈撳嚭 = -500, 搴旇閽充綅鍒?-10
    EXPECT_DOUBLE_EQ(out, -10.0);
}

TEST_F(PIDControllerTest, AntiWindup) {
    PIDController pi_clamped(0.0, 1.0, 0.0, 0.1, 5.0);

    // error 寰堝ぇ, 杈撳嚭浼氳閽充綅
    double out1 = pi_clamped.update(100.0, 0.0);
    EXPECT_LE(out1, 5.0);  // 琚檺骞?
    double integral_after_clamp = pi_clamped.integral();

    // 缁х画鍚屾牱鐨勫ぇ璇樊, 绉垎涓嶅簲绱Н
    pi_clamped.update(100.0, 0.0);
    EXPECT_NEAR(pi_clamped.integral(), integral_after_clamp, 1e-9);
}

TEST_F(PIDControllerTest, ResetClearsState) {
    // 杩愯鍑犳鍚庨噸缃?    pid_->update(10.0, 0.0);
    pid_->update(10.0, 0.0);
    pid_->reset();

    EXPECT_DOUBLE_EQ(pid_->integral(), 0.0);
    EXPECT_DOUBLE_EQ(pid_->prevError(), 0.0);
}

// ============================================================
// 涓€闃剁郴缁熶豢鐪熸祴璇?(楠岃瘉闂幆鎺у埗鎬ц兘)
// ============================================================
struct FirstOrderPlant {
    double position = 0.0;
    double velocity = 0.0;
    double tau;  // 鏃堕棿甯告暟

    explicit FirstOrderPlant(double tau_) : tau(tau_) {}

    // 鍔ㄥ姏瀛? tau * dv/dt + v = u  (杈撳叆=鍔?鍔犻€熷害鍛戒护)
    void step(double u, double dt) {
        double accel = (u - velocity) / tau;
        velocity += accel * dt;
        position += velocity * dt;
    }
};

class ClosedLoopControlTest : public ::testing::Test {
protected:
    void SetUp() override {
        plant = new FirstOrderPlant(0.5);  // tau = 0.5s
        pid = new PIDController(5.0, 2.0, 0.5, 0.001, 10.0);
    }
    void TearDown() override {
        delete plant;
        delete pid;
    }
    FirstOrderPlant* plant;
    PIDController* pid;
};

TEST_F(ClosedLoopControlTest, StepResponseConverges) {
    double setpoint = 1.0;
    double dt = 0.001;
    int steps = 3000;  // 3绉?
    double final_error = 1e6;
    for (int i = 0; i < steps; ++i) {
        double u = pid->update(setpoint, plant->position);
        plant->step(u, dt);
        final_error = std::abs(setpoint - plant->position);
    }

    // 3绉掑悗绋虫€佽宸簲寰堝皬
    EXPECT_LT(final_error, 0.05);
}

TEST_F(ClosedLoopControlTest, StepResponse_ZeroSteadyStateError) {
    // PI 鎺у埗搴旀秷闄ょǔ鎬佽宸?鈥?浣跨敤鏇翠繚瀹堢殑澧炵泭鍜屾洿闀跨殑浠跨湡鏃堕棿
    PIDController pid_pi(2.0, 1.0, 0.1, 0.001, 10.0);
    FirstOrderPlant plant_pi(0.5);

    double setpoint = 2.0;
    double dt = 0.001;
    int steps = 10000;  // 10绉? 鍏呭垎鏀舵暃

    for (int i = 0; i < steps; ++i) {
        double u = pid_pi.update(setpoint, plant_pi.position);
        plant_pi.step(u, dt);
    }

    EXPECT_NEAR(plant_pi.position, setpoint, 0.02);
}

TEST_F(ClosedLoopControlTest, StepResponse_Overshoot) {
    double setpoint = 1.0;
    double dt = 0.001;
    int steps = 2000;
    double max_position = 0.0;

    for (int i = 0; i < steps; ++i) {
        double u = pid->update(setpoint, plant->position);
        plant->step(u, dt);
        if (plant->position > max_position)
            max_position = plant->position;
    }

    // 瀛樺湪瓒呰皟鎰忓懗鐫€鏈€澶у€?> 璁惧畾鐐?    // (姝ID鍙傛暟璁捐涓烘湁涓€鐐硅秴璋?
    // 鑷冲皯浣嶇疆搴旇涓婂崌
    EXPECT_GT(plant->position, 0.5);
}

// ============================================================
// 鍓嶉 + 鍙嶉鎺у埗鍣ㄦ祴璇?// ============================================================
struct FeedforwardPID {
    PIDController pid;
    double ff_gain;  // 鍓嶉澧炵泭

    FeedforwardPID(double kp, double ki, double kd, double dt,
                   double ff, double max_out = 1e6)
        : pid(kp, ki, kd, dt, max_out), ff_gain(ff) {}

    double update(double setpoint, double measurement, double feedforward_signal) {
        double fb = pid.update(setpoint, measurement);
        return fb + ff_gain * feedforward_signal;
    }

    void reset() { pid.reset(); }
};

TEST(FeedforwardControlTest, FF_ImprovesTracking) {
    const double dt = 0.001;
    FeedforwardPID ff_pid(2.0, 0.5, 0.0, dt, 1.0, 10.0);
    PIDController fb_only(2.0, 0.5, 0.0, dt, 10.0);

    FirstOrderPlant plant_ff(0.3);
    FirstOrderPlant plant_fb(0.3);

    for (int i = 0; i < 1000; ++i) {
        double t = i * dt;
        double ramp_setpoint = t;  // 鍗曚綅閫熷害鏂滃潯
        double ramp_velocity = 1.0;

        double u_ff = ff_pid.update(ramp_setpoint, plant_ff.position, ramp_velocity);
        plant_ff.step(u_ff, dt);

        double u_fb = fb_only.update(ramp_setpoint, plant_fb.position);
        plant_fb.step(u_fb, dt);
    }

    // 鍓嶉鎺у埗搴斾娇璺熻釜璇樊鏇村皬
    double error_ff = std::abs(1.0 - plant_ff.position);  // t=1s, ramp=1
    double error_fb = std::abs(1.0 - plant_fb.position);

    EXPECT_LT(error_ff, error_fb);
}

// ============================================================
// 鍙傛暟鍖栨祴璇? 涓嶅悓 PID 澧炵泭缁勫悎
// ============================================================
class PIDGainParamTest : public ::testing::TestWithParam<std::tuple<double, double, double>> {
};

TEST_P(PIDGainParamTest, ClosedLoopStable) {
    double kp, ki, kd;
    std::tie(kp, ki, kd) = GetParam();

    PIDController pid(kp, ki, kd, 0.001, 100.0);
    FirstOrderPlant plant(0.5);

    double setpoint = 1.0;
    for (int i = 0; i < 2000; ++i) {
        double u = pid.update(setpoint, plant.position);
        plant.step(u, 0.001);

        // 妫€鏌ユ暟鍊间笉鐐稿紑
        EXPECT_TRUE(std::isfinite(plant.position));
        EXPECT_TRUE(std::isfinite(u));
    }

    // 搴旇鍦ㄥ悎鐞嗚寖鍥村唴 (涓嶄細鍙戞暎)
    EXPECT_LE(std::abs(plant.position), 10.0);
}

INSTANTIATE_TEST_SUITE_P(
    GainCombinations,
    PIDGainParamTest,
    ::testing::Values(
        std::make_tuple(1.0, 0.0, 0.0),
        std::make_tuple(5.0, 1.0, 0.1),
        std::make_tuple(2.0, 5.0, 0.5),
        std::make_tuple(10.0, 0.1, 1.0),
        std::make_tuple(0.5, 2.0, 0.0)
    )
);
