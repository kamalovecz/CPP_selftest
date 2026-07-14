#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include "robotics/robot_math.hpp"

using namespace robot;

// ============================================================
// Vec3 基础运算测试
// ============================================================
TEST(Vec3Test, DefaultConstructor) {
    Vec3 v;
    EXPECT_DOUBLE_EQ(v.x, 0.0);
    EXPECT_DOUBLE_EQ(v.y, 0.0);
    EXPECT_DOUBLE_EQ(v.z, 0.0);
}

TEST(Vec3Test, ParameterizedConstructor) {
    Vec3 v(1.0, 2.0, 3.0);
    EXPECT_DOUBLE_EQ(v.x, 1.0);
    EXPECT_DOUBLE_EQ(v.y, 2.0);
    EXPECT_DOUBLE_EQ(v.z, 3.0);
}

TEST(Vec3Test, Addition) {
    Vec3 a(1.0, 2.0, 3.0);
    Vec3 b(4.0, 5.0, 6.0);
    Vec3 c = a + b;
    EXPECT_DOUBLE_EQ(c.x, 5.0);
    EXPECT_DOUBLE_EQ(c.y, 7.0);
    EXPECT_DOUBLE_EQ(c.z, 9.0);
}

TEST(Vec3Test, Subtraction) {
    Vec3 a(4.0, 5.0, 6.0);
    Vec3 b(1.0, 2.0, 3.0);
    Vec3 c = a - b;
    EXPECT_DOUBLE_EQ(c.x, 3.0);
    EXPECT_DOUBLE_EQ(c.y, 3.0);
    EXPECT_DOUBLE_EQ(c.z, 3.0);
}

TEST(Vec3Test, ScalarMultiplication) {
    Vec3 v(1.0, 2.0, 3.0);
    Vec3 r = v * 2.0;
    EXPECT_DOUBLE_EQ(r.x, 2.0);
    EXPECT_DOUBLE_EQ(r.y, 4.0);
    EXPECT_DOUBLE_EQ(r.z, 6.0);
}

TEST(Vec3Test, LeftScalarMultiplication) {
    Vec3 v(1.0, 2.0, 3.0);
    Vec3 r = 3.0 * v;
    EXPECT_DOUBLE_EQ(r.x, 3.0);
    EXPECT_DOUBLE_EQ(r.y, 6.0);
    EXPECT_DOUBLE_EQ(r.z, 9.0);
}

TEST(Vec3Test, Norm) {
    Vec3 v(3.0, 4.0, 0.0);
    EXPECT_DOUBLE_EQ(v.norm(), 5.0);
}

TEST(Vec3Test, DotProduct) {
    Vec3 a(1.0, 2.0, 3.0);
    Vec3 b(4.0, 5.0, 6.0);
    EXPECT_DOUBLE_EQ(a.dot(b), 32.0);  // 4 + 10 + 18
}

// ============================================================
// Mat3x3 测试
// ============================================================
TEST(Mat3x3Test, Identity) {
    auto I = Mat3x3::identity();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            EXPECT_DOUBLE_EQ(I(i, j), (i == j) ? 1.0 : 0.0);
}

TEST(Mat3x3Test, RotationZ_90Deg) {
    auto R = Mat3x3::rotationZ(M_PI / 2.0);
    Vec3 v(1.0, 0.0, 0.0);
    Vec3 r = R * v;
    EXPECT_NEAR(r.x, 0.0, 1e-9);
    EXPECT_NEAR(r.y, 1.0, 1e-9);
    EXPECT_DOUBLE_EQ(r.z, 0.0);
}

TEST(Mat3x3Test, RotationZ_180Deg) {
    auto R = Mat3x3::rotationZ(M_PI);
    Vec3 v(1.0, 2.0, 0.0);
    Vec3 r = R * v;
    EXPECT_NEAR(r.x, -1.0, 1e-9);
    EXPECT_NEAR(r.y, -2.0, 1e-9);
}

TEST(Mat3x3Test, MatrixMultiply) {
    auto R1 = Mat3x3::rotationZ(M_PI / 4.0);
    auto R2 = Mat3x3::rotationZ(M_PI / 4.0);
    auto R3 = R1 * R2;                     // 45° + 45° = 90°
    Vec3 v(1.0, 0.0, 0.0);
    Vec3 r = R3 * v;
    EXPECT_NEAR(r.x, 0.0, 1e-9);
    EXPECT_NEAR(r.y, 1.0, 1e-9);
}

// ============================================================
// 正运动学测试 (2-DOF 平面机械臂)
// ============================================================
class PlanarRobotTest : public ::testing::Test {
protected:
    void SetUp() override {
        robot.L1 = 1.0;  // 连杆1长度
        robot.L2 = 0.5;  // 连杆2长度
    }
    PlanarRobot2DOF robot;
};

TEST_F(PlanarRobotTest, FK_ZeroAngles) {
    // q1=0, q2=0 → 末端在 (L1+L2, 0)
    auto p = forwardKinematics(robot, 0.0, 0.0);
    EXPECT_NEAR(p.x, 1.5, 1e-9);
    EXPECT_NEAR(p.y, 0.0, 1e-9);
}

TEST_F(PlanarRobotTest, FK_StraightUp) {
    // q1=90°, q2=0 → 末端在 (0, L1+L2)
    auto p = forwardKinematics(robot, M_PI / 2.0, 0.0);
    EXPECT_NEAR(p.x, 0.0, 1e-9);
    EXPECT_NEAR(p.y, 1.5, 1e-9);
}

TEST_F(PlanarRobotTest, FK_FoldedBack) {
    // q1=0, q2=180° → 末端在 (L1-L2, 0)
    auto p = forwardKinematics(robot, 0.0, M_PI);
    EXPECT_NEAR(p.x, 0.5, 1e-9);  // 1.0 - 0.5
    EXPECT_NEAR(p.y, 0.0, 1e-9);
}

TEST_F(PlanarRobotTest, FK_AtMaxReach) {
    // q1=0, q2=0 → 最大伸展
    auto p = forwardKinematics(robot, 0.0, 0.0);
    double dist = p.norm();
    EXPECT_NEAR(dist, robot.L1 + robot.L2, 1e-9);
}

// ============================================================
// 逆运动学测试 (2-DOF 平面机械臂)
// ============================================================
TEST_F(PlanarRobotTest, IK_ReachablePoint) {
    double q1_a, q2_a, q1_b, q2_b;
    double x = 1.0, y = 0.5;

    bool ok = inverseKinematics(robot, x, y, q1_a, q2_a, q1_b, q2_b);
    EXPECT_TRUE(ok);

    // 验证: 用逆解算出的关节角做正运动学，应回到原始点
    auto p_a = forwardKinematics(robot, q1_a, q2_a);
    EXPECT_NEAR(p_a.x, x, 1e-6);
    EXPECT_NEAR(p_a.y, y, 1e-6);

    auto p_b = forwardKinematics(robot, q1_b, q2_b);
    EXPECT_NEAR(p_b.x, x, 1e-6);
    EXPECT_NEAR(p_b.y, y, 1e-6);
}

TEST_F(PlanarRobotTest, IK_MaxReach) {
    // 末端在工作空间边界上: (1.5, 0) = 最远可达点
    double q1_a, q2_a, q1_b, q2_b;
    bool ok = inverseKinematics(robot, 1.5, 0.0, q1_a, q2_a, q1_b, q2_b);
    EXPECT_TRUE(ok);

    // 两组解应相同 (奇异点)
    EXPECT_NEAR(q1_a, q1_b, 1e-9);
    EXPECT_NEAR(q2_a, q2_b, 1e-9);
}

TEST_F(PlanarRobotTest, IK_UnreachablePoint) {
    double q1_a, q2_a, q1_b, q2_b;
    // 太远了，超过 L1+L2 = 1.5
    bool ok = inverseKinematics(robot, 2.0, 0.0, q1_a, q2_a, q1_b, q2_b);
    EXPECT_FALSE(ok);
}

TEST_F(PlanarRobotTest, FK_IK_RoundTrip) {
    // 对多组关节角做正运动学后，逆运动学应能恢复原值
    std::vector<std::pair<double, double>> joints = {
        {0.0, 0.0},
        {0.5, 0.3},
        {1.0, -0.5},
        {-0.5, 1.0},
        {M_PI / 4, -M_PI / 4},
    };

    for (const auto& [q1_in, q2_in] : joints) {
        auto p = forwardKinematics(robot, q1_in, q2_in);
        double q1_a, q2_a, q1_b, q2_b;
        bool ok = inverseKinematics(robot, p.x, p.y, q1_a, q2_a, q1_b, q2_b);
        ASSERT_TRUE(ok);

        // 至少有一组解应匹配原始关节角
        auto p_a = forwardKinematics(robot, q1_a, q2_a);
        auto p_b = forwardKinematics(robot, q1_b, q2_b);

        bool match_a = (std::abs(p_a.x - p.x) < 1e-6 && std::abs(p_a.y - p.y) < 1e-6);
        bool match_b = (std::abs(p_b.x - p.x) < 1e-6 && std::abs(p_b.y - p.y) < 1e-6);
        EXPECT_TRUE(match_a || match_b);
    }
}

// ============================================================
// 参数化测试: 不同连杆长度组合的 FK 单调性测试
// ============================================================
class FKParamTest : public ::testing::TestWithParam<std::tuple<double, double, double, double>> {
};

TEST_P(FKParamTest, NormWithinBounds) {
    double L1, L2, q1, q2;
    std::tie(L1, L2, q1, q2) = GetParam();

    PlanarRobot2DOF robot{L1, L2};
    auto p = forwardKinematics(robot, q1, q2);
    double r = p.norm();

    EXPECT_GE(r, std::abs(L1 - L2) - 1e-9);
    EXPECT_LE(r, L1 + L2 + 1e-9);
}

INSTANTIATE_TEST_SUITE_P(
    VariousConfigs,
    FKParamTest,
    ::testing::Values(
        std::make_tuple(1.0, 0.5, 0.0, 0.0),
        std::make_tuple(1.0, 0.5, M_PI / 2, 0.0),
        std::make_tuple(1.0, 0.5, 0.0, M_PI),
        std::make_tuple(0.5, 0.5, 0.3, 0.7),
        std::make_tuple(2.0, 1.0, -1.0, 0.5)
    )
);
