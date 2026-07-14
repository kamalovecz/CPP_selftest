#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include "robotics/robot_math.hpp"
#include <vector>

using namespace robot;

// ============================================================
// 五次多项式轨迹测试
// ============================================================
class QuinticTrajectoryTest : public ::testing::Test {
protected:
    void checkBoundaryConditions(const std::array<double, 6>& c,
                                  double T,
                                  double p0, double v0, double a0,
                                  double pf, double vf, double af,
                                  double tolerance) {
        // 检查 t=0
        EXPECT_NEAR(quinticEval(c, 0.0), p0, tolerance);
        EXPECT_NEAR(quinticEvalDerivative(c, 0.0), v0, tolerance)
            << "Initial velocity mismatch";

        // 检查 t=T
        EXPECT_NEAR(quinticEval(c, T), pf, tolerance);
        EXPECT_NEAR(quinticEvalDerivative(c, T), vf, tolerance)
            << "Final velocity mismatch";
    }
};

TEST_F(QuinticTrajectoryTest, ZeroVelocityBoundary) {
    // 静止→静止: p0=0 → pf=1, T=1s
    double p0 = 0.0, v0 = 0.0, a0 = 0.0;
    double pf = 1.0, vf = 0.0, af = 0.0;
    double T = 1.0;

    auto c = quinticCoefficients(p0, v0, a0, pf, vf, af, T);
    checkBoundaryConditions(c, T, p0, v0, a0, pf, vf, af, 1e-9);
}

TEST_F(QuinticTrajectoryTest, NonZeroVelocityBoundary) {
    // 带速度边界: p0=0, v0=0.5 → pf=2.0, vf=-0.2, T=2s
    double p0 = 0.0, v0 = 0.5, a0 = 0.1;
    double pf = 2.0, vf = -0.2, af = -0.1;
    double T = 2.0;

    auto c = quinticCoefficients(p0, v0, a0, pf, vf, af, T);
    checkBoundaryConditions(c, T, p0, v0, a0, pf, vf, af, 1e-9);
}

TEST_F(QuinticTrajectoryTest, LongerDuration) {
    // T=5s 的长时轨迹
    double p0 = -1.0, v0 = 0.0, a0 = 0.0;
    double pf = 3.0, vf = 0.0, af = 0.0;
    double T = 5.0;

    auto c = quinticCoefficients(p0, v0, a0, pf, vf, af, T);
    checkBoundaryConditions(c, T, p0, v0, a0, pf, vf, af, 1e-9);
}

TEST_F(QuinticTrajectoryTest, MonotonicIncrease) {
    // 单调递增: p0=0 → pf=10, 中间采样应单调不减
    double p0 = 0.0, v0 = 0.0, a0 = 0.0;
    double pf = 10.0, vf = 0.0, af = 0.0;
    double T = 3.0;

    auto c = quinticCoefficients(p0, v0, a0, pf, vf, af, T);

    double prev = p0;
    int samples = 100;
    for (int i = 1; i <= samples; ++i) {
        double t = T * i / samples;
        double val = quinticEval(c, t);
        EXPECT_GE(val, prev - 1e-9)
            << "Non-monotonic at t=" << t;
        prev = val;
    }
}

TEST_F(QuinticTrajectoryTest, SymmetricProfile) {
    // 对称轨迹: p0=0, pf=2, 静止到静止 → 中点应恰好在1.0
    double p0 = 0.0, v0 = 0.0, a0 = 0.0;
    double pf = 2.0, vf = 0.0, af = 0.0;
    double T = 4.0;

    auto c = quinticCoefficients(p0, v0, a0, pf, vf, af, T);
    double mid = quinticEval(c, T / 2.0);
    EXPECT_NEAR(mid, 1.0, 1e-9);
}

// ============================================================
// 梯形速度规划测试 (Trapezoidal Velocity Profile)
// ============================================================
struct TrapezoidalProfile {
    double v_max;   // 最大速度
    double a_max;   // 最大加速度
    double d;       // 总距离
    double t_acc;   // 加速时间
    double t_const; // 匀速时间
    double t_total; // 总时间
};

// 计算梯形速度轮廓 (完整梯形: 有匀速段)
inline TrapezoidalProfile computeTrapezoidal(double distance, double v_max, double a_max) {
    TrapezoidalProfile tp;
    tp.v_max = v_max;
    tp.a_max = a_max;
    tp.d = distance;

    double t_acc = v_max / a_max;           // 加速到最大速度的时间
    double d_acc = 0.5 * a_max * t_acc * t_acc; // 加/减速距离

    if (2 * d_acc <= distance) {
        // 可以到达最大速度 (完整梯形)
        tp.t_acc = t_acc;
        tp.t_const = (distance - 2 * d_acc) / v_max;
        tp.t_total = 2 * t_acc + tp.t_const;
    } else {
        // 三角轮廓 (达不到最大速度)
        tp.t_acc = std::sqrt(distance / a_max);
        tp.t_const = 0.0;
        tp.v_max = a_max * tp.t_acc;  // 实际最大速度
        tp.t_total = 2 * tp.t_acc;
    }
    return tp;
}

// 梯形速度规划的位置函数
inline double trapezoidalPosition(const TrapezoidalProfile& tp, double t) {
    if (t < 0) return 0.0;
    if (t > tp.t_total) return tp.d;

    if (t <= tp.t_acc) {
        // 加速段
        return 0.5 * tp.a_max * t * t;
    } else if (t <= tp.t_acc + tp.t_const) {
        // 匀速段
        double d_a = 0.5 * tp.a_max * tp.t_acc * tp.t_acc;
        return d_a + tp.v_max * (t - tp.t_acc);
    } else {
        // 减速段
        double t_dec = t - tp.t_acc - tp.t_const;
        double d_a = 0.5 * tp.a_max * tp.t_acc * tp.t_acc;
        double d_c = tp.v_max * tp.t_const;
        return d_a + d_c + tp.v_max * t_dec - 0.5 * tp.a_max * t_dec * t_dec;
    }
}

TEST(TrapezoidalProfileTest, FullTrapezoid_ShortDistance) {
    double d = 1.0, v_max = 2.0, a_max = 1.0;
    auto tp = computeTrapezoidal(d, v_max, a_max);

    // 终点位置应等于总距离
    EXPECT_NEAR(trapezoidalPosition(tp, tp.t_total), d, 1e-9);

    // 起始位置应为0
    EXPECT_NEAR(trapezoidalPosition(tp, 0.0), 0.0, 1e-9);

    // 中间时刻位置应合理 (不越界)
    EXPECT_GE(trapezoidalPosition(tp, tp.t_total / 2.0), 0.0);
    EXPECT_LE(trapezoidalPosition(tp, tp.t_total / 2.0), d);
}

TEST(TrapezoidalProfileTest, FullTrapezoid_LongDistance) {
    // 长距离: 确保有匀速段
    double d = 100.0, v_max = 5.0, a_max = 2.0;
    auto tp = computeTrapezoidal(d, v_max, a_max);

    // 匀速段时间应 > 0
    EXPECT_GT(tp.t_const, 0.0);

    // 检查距离守恒
    EXPECT_NEAR(trapezoidalPosition(tp, tp.t_total), d, 1e-9);
}

TEST(TrapezoidalProfileTest, TriangleProfile) {
    // 极短距离, 达不到最大速度 → 三角轮廓
    double d = 0.1, v_max = 10.0, a_max = 1.0;
    auto tp = computeTrapezoidal(d, v_max, a_max);

    // 匀速段应为0
    EXPECT_DOUBLE_EQ(tp.t_const, 0.0);

    // 实际最大速度应小于设定值
    EXPECT_LT(tp.v_max, v_max + 1e-9);

    // 验证距离
    EXPECT_NEAR(trapezoidalPosition(tp, tp.t_total), d, 1e-9);
}

TEST(TrapezoidalProfileTest, PositionMonotonic) {
    double d = 5.0, v_max = 3.0, a_max = 2.0;
    auto tp = computeTrapezoidal(d, v_max, a_max);

    double prev = 0.0;
    for (int i = 1; i <= 50; ++i) {
        double t = tp.t_total * i / 50;
        double pos = trapezoidalPosition(tp, t);
        EXPECT_GE(pos, prev - 1e-9) << "Non-monotonic at t=" << t;
        prev = pos;
    }
}

// ============================================================
// 参数化测试: 多种轨迹配置
// ============================================================
class TrajectoryParamTest : public ::testing::TestWithParam<std::tuple<double, double, double, double, double>> {
};

TEST_P(TrajectoryParamTest, QuinticEndpointsExact) {
    double p0, pf, T, v0, vf;
    std::tie(p0, pf, T, v0, vf) = GetParam();

    auto c = quinticCoefficients(p0, v0, 0.0, pf, vf, 0.0, T);

    // 使用宽松容差以适应极端参数
    EXPECT_NEAR(quinticEval(c, 0.0), p0, 1e-6);
    EXPECT_NEAR(quinticEval(c, T), pf, 1e-6);
}

INSTANTIATE_TEST_SUITE_P(
    EdgeCases,
    TrajectoryParamTest,
    ::testing::Values(
        std::make_tuple(0.0, 1.0, 1.0, 0.0, 0.0),
        std::make_tuple(0.0, 5.0, 2.0, 1.0, -1.0),
        std::make_tuple(-3.0, 7.0, 10.0, 0.0, 0.0),
        std::make_tuple(0.0, 0.0, 5.0, 1.0, 0.0),
        std::make_tuple(100.0, -50.0, 3.0, -2.0, 5.0)
    )
);
