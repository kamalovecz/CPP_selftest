#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include "robotics/robot_math.hpp"

using namespace robot;

// ============================================================
// Vec3::cross 测试 (新增方法)
// ============================================================
TEST(Vec3CrossTest, OrthogonalAxes) {
    // X × Y = Z
    Vec3 x(1, 0, 0), y(0, 1, 0);
    Vec3 z = x.cross(y);
    EXPECT_DOUBLE_EQ(z.x, 0.0);
    EXPECT_DOUBLE_EQ(z.y, 0.0);
    EXPECT_DOUBLE_EQ(z.z, 1.0);
}

TEST(Vec3CrossTest, Anticommutative) {
    // a × b = -(b × a)
    Vec3 a(1, 2, 3), b(4, 5, 6);
    Vec3 ab = a.cross(b);
    Vec3 ba = b.cross(a);
    EXPECT_DOUBLE_EQ(ab.x, -ba.x);
    EXPECT_DOUBLE_EQ(ab.y, -ba.y);
    EXPECT_DOUBLE_EQ(ab.z, -ba.z);
}

TEST(Vec3CrossTest, ParallelVectorsZero) {
    // a × a = 0
    Vec3 a(3, -2, 5);
    Vec3 r = a.cross(a);
    EXPECT_DOUBLE_EQ(r.x, 0.0);
    EXPECT_DOUBLE_EQ(r.y, 0.0);
    EXPECT_DOUBLE_EQ(r.z, 0.0);
}

// ============================================================
// Quaternion 基本运算测试
// ============================================================
TEST(QuaternionTest, DefaultConstructor_IsIdentity) {
    Quaternion q;
    EXPECT_DOUBLE_EQ(q.w, 1.0);
    EXPECT_DOUBLE_EQ(q.x, 0.0);
    EXPECT_DOUBLE_EQ(q.y, 0.0);
    EXPECT_DOUBLE_EQ(q.z, 0.0);
}

TEST(QuaternionTest, ParameterizedConstructor) {
    Quaternion q(0.5, 0.5, 0.5, 0.5);
    EXPECT_DOUBLE_EQ(q.w, 0.5);
    EXPECT_DOUBLE_EQ(q.x, 0.5);
    EXPECT_DOUBLE_EQ(q.y, 0.5);
    EXPECT_DOUBLE_EQ(q.z, 0.5);
}

TEST(QuaternionTest, Norm_UnitQuaternion) {
    Quaternion q = Quaternion::identity();
    EXPECT_DOUBLE_EQ(q.norm(), 1.0);
}

TEST(QuaternionTest, Norm_NonUnit) {
    Quaternion q(1, 2, 3, 4);  // norm = sqrt(30)
    EXPECT_NEAR(q.norm(), std::sqrt(30.0), 1e-9);
}

TEST(QuaternionTest, Normalize_MakesUnit) {
    Quaternion q(1, 2, 3, 4);
    q.normalize();
    EXPECT_NEAR(q.norm(), 1.0, 1e-12);
}

TEST(QuaternionTest, Conjugate) {
    Quaternion q(1, 2, 3, 4);
    Quaternion c = q.conjugate();
    EXPECT_DOUBLE_EQ(c.w, 1.0);
    EXPECT_DOUBLE_EQ(c.x, -2.0);
    EXPECT_DOUBLE_EQ(c.y, -3.0);
    EXPECT_DOUBLE_EQ(c.z, -4.0);
}

TEST(QuaternionTest, Inverse_ProductIsIdentity) {
    // q * q^{-1} = identity (单位四元数)
    Quaternion q = Quaternion::fromAxisAngle({0, 0, 1}, 0.7);
    Quaternion inv = q.inverse();
    Quaternion r = q * inv;

    EXPECT_NEAR(r.w, 1.0, 1e-12);
    EXPECT_NEAR(r.x, 0.0, 1e-12);
    EXPECT_NEAR(r.y, 0.0, 1e-12);
    EXPECT_NEAR(r.z, 0.0, 1e-12);
}

TEST(QuaternionTest, HamiltonProduct_KnownFormula) {
    // i*i = j*j = k*k = -1,  i*j = k
    Quaternion i(0, 1, 0, 0);  // 纯四元数 i
    Quaternion j(0, 0, 1, 0);  // 纯四元数 j

    Quaternion ij = i * j;
    // i*j = k, 即 (0, 0, 0, 1)
    EXPECT_NEAR(ij.w, 0.0, 1e-12);
    EXPECT_NEAR(ij.x, 0.0, 1e-12);
    EXPECT_NEAR(ij.y, 0.0, 1e-12);
    EXPECT_NEAR(ij.z, 1.0, 1e-12);
}

TEST(QuaternionTest, Rotate_90DegAroundZ) {
    // 绕 Z 轴 90°: (1,0,0) → (0,1,0)
    Quaternion q = Quaternion::fromAxisAngle({0, 0, 1}, M_PI / 2.0);
    Vec3 v(1, 0, 0);
    Vec3 r = q.rotate(v);

    EXPECT_NEAR(r.x, 0.0, 1e-9);
    EXPECT_NEAR(r.y, 1.0, 1e-9);
    EXPECT_NEAR(r.z, 0.0, 1e-9);
}

TEST(QuaternionTest, Rotate_PreservesNorm) {
    // 旋转应保持向量长度不变 (axis 需归一化)
    Quaternion q = Quaternion::fromAxisAngle({0.8, 0.6, 0.0}, 1.3);
    Vec3 v(3, 4, 5);
    Vec3 r = q.rotate(v);

    EXPECT_NEAR(v.norm(), r.norm(), 1e-9);
}

// ============================================================
// Quaternion 工厂方法测试
// ============================================================
TEST(QuaternionTest, Identity_ReturnsUnitQuaternion) {
    Quaternion q = Quaternion::identity();
    EXPECT_DOUBLE_EQ(q.w, 1.0);
    EXPECT_DOUBLE_EQ(q.norm(), 1.0);
}

TEST(QuaternionTest, FromAxisAngle_ZeroAngle) {
    // 角度 0 → 恒等四元数
    Quaternion q = Quaternion::fromAxisAngle({1, 0, 0}, 0.0);
    EXPECT_NEAR(q.w, 1.0, 1e-12);
    EXPECT_NEAR(q.x, 0.0, 1e-12);
}

TEST(QuaternionTest, FromAxisAngle_180Deg) {
    // 绕 X 轴 180°: (1,0,0) → (1,0,0), (0,1,0) → (0,-1,0)
    Quaternion q = Quaternion::fromAxisAngle({1, 0, 0}, M_PI);
    Vec3 v(0, 1, 0);
    Vec3 r = q.rotate(v);

    EXPECT_NEAR(r.x, 0.0, 1e-9);
    EXPECT_NEAR(r.y, -1.0, 1e-9);
    EXPECT_NEAR(r.z, 0.0, 1e-9);
}

TEST(QuaternionTest, FromRotationMatrix_RoundTrip) {
    // 矩阵 → 四元数 → 矩阵, 应回到原位
    Mat3x3 R = Mat3x3::rotationZ(1.2);  // 绕 Z 旋转 1.2 rad
    Quaternion q = Quaternion::fromRotationMatrix(R);
    Mat3x3 R2 = q.toRotationMatrix();

    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            EXPECT_NEAR(R(i, j), R2(i, j), 1e-9);
}

TEST(QuaternionTest, FromRotationMatrix_Identity) {
    Quaternion q = Quaternion::fromRotationMatrix(Mat3x3::identity());
    EXPECT_NEAR(q.w, 1.0, 1e-9);
    EXPECT_NEAR(q.x, 0.0, 1e-9);
    EXPECT_NEAR(q.y, 0.0, 1e-9);
    EXPECT_NEAR(q.z, 0.0, 1e-9);
}

TEST(QuaternionTest, FromEulerZYX_Zero) {
    // 零欧拉角 → 恒等
    Quaternion q = Quaternion::fromEulerZYX(0, 0, 0);
    EXPECT_NEAR(q.w, 1.0, 1e-12);
    EXPECT_NEAR(q.x, 0.0, 1e-12);
}

TEST(QuaternionTest, FromEulerZYX_Yaw90) {
    // 偏航 90° = 绕 Z 旋转 90°
    Quaternion q = Quaternion::fromEulerZYX(M_PI / 2.0, 0, 0);
    Vec3 v(1, 0, 0);
    Vec3 r = q.rotate(v);
    EXPECT_NEAR(r.x, 0.0, 1e-9);
    EXPECT_NEAR(r.y, 1.0, 1e-9);
}

TEST(QuaternionTest, FromEulerZYX_Pitch90) {
    // 俯仰 90° = 绕 Y 旋转 90°
    Quaternion q = Quaternion::fromEulerZYX(0, M_PI / 2.0, 0);
    Vec3 v(1, 0, 0);
    Vec3 r = q.rotate(v);

    // 绕 Y 轴 90°: (1,0,0) → (0,0,-1)
    EXPECT_NEAR(r.x, 0.0, 1e-9);
    EXPECT_NEAR(r.y, 0.0, 1e-9);
    EXPECT_NEAR(r.z, -1.0, 1e-9);
}

// ============================================================
// Quaternion SLERP 测试
// ============================================================
TEST(QuaternionTest, Slerp_T0_ReturnsQ1) {
    Quaternion q1 = Quaternion::identity();
    Quaternion q2 = Quaternion::fromAxisAngle({0, 0, 1}, M_PI / 2.0);
    Quaternion r = Quaternion::slerp(q1, q2, 0.0);

    EXPECT_NEAR(r.w, q1.w, 1e-12);
    EXPECT_NEAR(r.x, q1.x, 1e-12);
    EXPECT_NEAR(r.y, q1.y, 1e-12);
    EXPECT_NEAR(r.z, q1.z, 1e-12);
}

TEST(QuaternionTest, Slerp_T1_ReturnsQ2) {
    Quaternion q1 = Quaternion::identity();
    Quaternion q2 = Quaternion::fromAxisAngle({0, 0, 1}, M_PI / 2.0);
    Quaternion r = Quaternion::slerp(q1, q2, 1.0);

    EXPECT_NEAR(r.w, q2.w, 1e-12);
    EXPECT_NEAR(r.x, q2.x, 1e-12);
    EXPECT_NEAR(r.y, q2.y, 1e-12);
    EXPECT_NEAR(r.z, q2.z, 1e-12);
}

TEST(QuaternionTest, Slerp_Midpoint_IsHalfRotation) {
    // 中点应是原点旋转和90°旋转的正中间
    Quaternion q1 = Quaternion::identity();
    Quaternion q2 = Quaternion::fromAxisAngle({0, 0, 1}, M_PI / 2.0);
    Quaternion r = Quaternion::slerp(q1, q2, 0.5);

    // 中点四元数旋转 (1,0,0) 应到 (√2/2, √2/2, 0), 即 45°
    Vec3 v(1, 0, 0);
    Vec3 rotated = r.rotate(v);
    double sqrt2_2 = std::sqrt(2.0) / 2.0;
    EXPECT_NEAR(rotated.x, sqrt2_2, 1e-9);
    EXPECT_NEAR(rotated.y, sqrt2_2, 1e-9);
    EXPECT_NEAR(rotated.z, 0.0, 1e-9);
}

TEST(QuaternionTest, Slerp_ShortestArc) {
    // q 和 -q 表示相同旋转, slerp 应走短弧
    Quaternion q1 = Quaternion::identity();
    Quaternion q2(-1.0, 0.0, 0.0, 0.0);  // 与 identity 相同但翻转

    Quaternion r = Quaternion::slerp(q1, q2, 0.5);

    // 短弧意味着中点仍在恒等变换附近
    EXPECT_NEAR(std::abs(r.w), 1.0, 1e-9);
}

// ============================================================
// Mat4x4 测试
// ============================================================
TEST(Mat4x4Test, Identity_TransformPoint) {
    Mat4x4 I = Mat4x4::identity();
    Vec3 p(1, 2, 3);
    Vec3 r = I.transformPoint(p);
    EXPECT_DOUBLE_EQ(r.x, 1.0);
    EXPECT_DOUBLE_EQ(r.y, 2.0);
    EXPECT_DOUBLE_EQ(r.z, 3.0);
}

TEST(Mat4x4Test, Identity_TransformVector) {
    Mat4x4 I = Mat4x4::identity();
    Vec3 v(4, 5, 6);
    Vec3 r = I.transformVector(v);
    EXPECT_DOUBLE_EQ(r.x, 4.0);
    EXPECT_DOUBLE_EQ(r.y, 5.0);
    EXPECT_DOUBLE_EQ(r.z, 6.0);
}

TEST(Mat4x4Test, TransformPoint_WithTranslation) {
    // 手动构造平移矩阵: [1 0 0 10; 0 1 0 20; 0 0 1 30; 0 0 0 1]
    Mat4x4 T({
        1, 0, 0, 10,
        0, 1, 0, 20,
        0, 0, 1, 30,
        0, 0, 0, 1,
    });
    Vec3 p(1, 1, 1);
    Vec3 r = T.transformPoint(p);
    EXPECT_DOUBLE_EQ(r.x, 11.0);
    EXPECT_DOUBLE_EQ(r.y, 21.0);
    EXPECT_DOUBLE_EQ(r.z, 31.0);
}

TEST(Mat4x4Test, TransformVector_IgnoresTranslation) {
    // 同一平移矩阵: 向量变换应忽略平移部分
    Mat4x4 T({
        1, 0, 0, 10,
        0, 1, 0, 20,
        0, 0, 1, 30,
        0, 0, 0, 1,
    });
    Vec3 v(3, 4, 5);
    Vec3 r = T.transformVector(v);
    EXPECT_DOUBLE_EQ(r.x, 3.0);
    EXPECT_DOUBLE_EQ(r.y, 4.0);
    EXPECT_DOUBLE_EQ(r.z, 5.0);
}

// ============================================================
// SE3 测试
// ============================================================
class SE3Test : public ::testing::Test {
protected:
    void SetUp() override {
        T_identity = SE3::identity();
        T_translate = SE3::fromTranslation(10, 20, 30);
    }
    SE3 T_identity;
    SE3 T_translate;
};

TEST_F(SE3Test, Identity_TransformPoint) {
    Vec3 p(5, 6, 7);
    Vec3 r = T_identity.transformPoint(p);
    EXPECT_DOUBLE_EQ(r.x, 5.0);
    EXPECT_DOUBLE_EQ(r.y, 6.0);
    EXPECT_DOUBLE_EQ(r.z, 7.0);
}

TEST_F(SE3Test, Identity_TransformVector) {
    Vec3 v(1, 2, 3);
    Vec3 r = T_identity.transformVector(v);
    EXPECT_DOUBLE_EQ(r.x, 1.0);
    EXPECT_DOUBLE_EQ(r.y, 2.0);
    EXPECT_DOUBLE_EQ(r.z, 3.0);
}

TEST_F(SE3Test, FromTranslation_MovesPoint) {
    Vec3 p(0, 0, 0);
    Vec3 r = T_translate.transformPoint(p);
    EXPECT_DOUBLE_EQ(r.x, 10.0);
    EXPECT_DOUBLE_EQ(r.y, 20.0);
    EXPECT_DOUBLE_EQ(r.z, 30.0);
}

TEST_F(SE3Test, FromTranslation_VectorUnchanged) {
    // 纯平移不应影响向量
    Vec3 v(1, 1, 1);
    Vec3 r = T_translate.transformVector(v);
    EXPECT_DOUBLE_EQ(r.x, 1.0);
    EXPECT_DOUBLE_EQ(r.y, 1.0);
    EXPECT_DOUBLE_EQ(r.z, 1.0);
}

TEST_F(SE3Test, RotX_90Deg) {
    // 绕 X 90°: (0,1,0) → (0,0,1)
    SE3 R = SE3::rotX(M_PI / 2.0);
    Vec3 v(0, 1, 0);
    Vec3 r = R.transformPoint(v);

    EXPECT_NEAR(r.x, 0.0, 1e-9);
    EXPECT_NEAR(r.y, 0.0, 1e-9);
    EXPECT_NEAR(r.z, 1.0, 1e-9);
}

TEST_F(SE3Test, RotY_90Deg) {
    // 绕 Y 90°: (1,0,0) → (0,0,-1)
    SE3 R = SE3::rotY(M_PI / 2.0);
    Vec3 v(1, 0, 0);
    Vec3 r = R.transformPoint(v);

    EXPECT_NEAR(r.x, 0.0, 1e-9);
    EXPECT_NEAR(r.y, 0.0, 1e-9);
    EXPECT_NEAR(r.z, -1.0, 1e-9);
}

TEST_F(SE3Test, RotZ_90Deg) {
    // 绕 Z 90°: (1,0,0) → (0,1,0)
    SE3 R = SE3::rotZ(M_PI / 2.0);
    Vec3 v(1, 0, 0);
    Vec3 r = R.transformPoint(v);

    EXPECT_NEAR(r.x, 0.0, 1e-9);
    EXPECT_NEAR(r.y, 1.0, 1e-9);
    EXPECT_NEAR(r.z, 0.0, 1e-9);
}

TEST_F(SE3Test, TransformPoint_RotateThenTranslate) {
    // 先旋转 90° 再平移: (1,0,0) → rotate → (0,1,0) → + (10,20,30) = (10,21,30)
    SE3 T({10, 20, 30}, Quaternion::fromAxisAngle({0, 0, 1}, M_PI / 2.0));
    Vec3 p(1, 0, 0);
    Vec3 r = T.transformPoint(p);

    EXPECT_NEAR(r.x, 10.0, 1e-9);
    EXPECT_NEAR(r.y, 21.0, 1e-9);
    EXPECT_NEAR(r.z, 30.0, 1e-9);
}

TEST_F(SE3Test, TransformVector_RotationOnly) {
    // 即使有平移, transformVector 也只做旋转
    SE3 T({10, 20, 30}, Quaternion::fromAxisAngle({0, 0, 1}, M_PI / 2.0));
    Vec3 v(1, 0, 0);
    Vec3 r = T.transformVector(v);

    EXPECT_NEAR(r.x, 0.0, 1e-9);
    EXPECT_NEAR(r.y, 1.0, 1e-9);
    EXPECT_NEAR(r.z, 0.0, 1e-9);
}

TEST_F(SE3Test, Inverse_RoundTrip) {
    // T^{-1} * T = identity
    SE3 T({3, -2, 5}, Quaternion::fromAxisAngle({0.3, 0.7, 0.2}, 1.1));
    SE3 T_inv = T.inverse();
    SE3 composed = T_inv * T;

    Vec3 p(10, -4, 7);
    Vec3 r = composed.transformPoint(p);

    EXPECT_NEAR(r.x, p.x, 1e-9);
    EXPECT_NEAR(r.y, p.y, 1e-9);
    EXPECT_NEAR(r.z, p.z, 1e-9);
}

TEST_F(SE3Test, Composition_MatchesManual) {
    // T1 * T2 的结果应与手动分步变换一致
    SE3 T1({1, 0, 0}, Quaternion::fromAxisAngle({0, 0, 1}, M_PI / 4.0));
    SE3 T2({0, 2, 0}, Quaternion::fromAxisAngle({1, 0, 0}, M_PI / 6.0));

    SE3 T12 = T1 * T2;
    Vec3 p(3, 1, 4);
    Vec3 r_composed = T12.transformPoint(p);
    Vec3 r_manual = T1.transformPoint(T2.transformPoint(p));

    EXPECT_NEAR(r_composed.x, r_manual.x, 1e-9);
    EXPECT_NEAR(r_composed.y, r_manual.y, 1e-9);
    EXPECT_NEAR(r_composed.z, r_manual.z, 1e-9);
}

TEST_F(SE3Test, Mat4x4_RoundTrip) {
    // SE3 → Mat4x4 → SE3, 应回到原位
    SE3 T({5, -3, 8}, Quaternion::fromEulerZYX(0.5, -0.3, 1.2));
    Mat4x4 m = T.toMat4x4();
    SE3 T2 = SE3::fromMat4x4(m);

    Vec3 p(2, 7, -1);
    Vec3 r1 = T.transformPoint(p);
    Vec3 r2 = T2.transformPoint(p);

    EXPECT_NEAR(r1.x, r2.x, 1e-9);
    EXPECT_NEAR(r1.y, r2.y, 1e-9);
    EXPECT_NEAR(r1.z, r2.z, 1e-9);
}

// ============================================================
// 参数化测试: 多种轴角组合的 Quaternion 往返
// ============================================================
class QuatAxisAngleParamTest :
    public ::testing::TestWithParam<std::tuple<double, double, double, double>> {
};

TEST_P(QuatAxisAngleParamTest, AxisAngleRoundTrip) {
    double ax, ay, az, angle;
    std::tie(ax, ay, az, angle) = GetParam();

    Vec3 axis(ax, ay, az);
    // 归一化轴
    double n = axis.norm();
    if (n > 1e-9) {
        axis.x /= n; axis.y /= n; axis.z /= n;
    }

    Quaternion q = Quaternion::fromAxisAngle(axis, angle);

    // 旋转一个垂直于轴的向量, 角度应与 angle 匹配
    Vec3 v(axis.y, -axis.x, 0);  // 构造一个垂直于轴的向量
    double vn = v.norm();
    if (vn < 1e-9) {
        v = Vec3(0, axis.z, -axis.y);  // 换一个方向
    }
    // 归一化 v
    double vnorm = v.norm();
    v.x /= vnorm; v.y /= vnorm; v.z /= vnorm;

    Vec3 r = q.rotate(v);

    // r 在旋转前后的张角应为 angle
    double cosAngle = v.dot(r);
    // 期望 cos(angle)
    EXPECT_NEAR(cosAngle, std::cos(angle), 1e-9);
}

INSTANTIATE_TEST_SUITE_P(
    VariousAxes,
    QuatAxisAngleParamTest,
    ::testing::Values(
        std::make_tuple(0.0, 0.0, 1.0, 0.0),
        std::make_tuple(0.0, 0.0, 1.0, M_PI / 2.0),
        std::make_tuple(0.0, 0.0, 1.0, M_PI),
        std::make_tuple(1.0, 0.0, 0.0, M_PI / 3.0),
        std::make_tuple(0.0, 1.0, 0.0, -M_PI / 4.0),
        std::make_tuple(1.0, 1.0, 1.0, 1.2)
    )
);

// ============================================================
// 参数化测试: SE3 多种变换的逆变换验证
// ============================================================
class SE3InverseParamTest :
    public ::testing::TestWithParam<std::tuple<double, double, double, double, double, double>> {
};

TEST_P(SE3InverseParamTest, InverseCompositionIsIdentity) {
    double tx, ty, tz, rx, ry, rz;
    std::tie(tx, ty, tz, rx, ry, rz) = GetParam();

    // 构造变换: 平移 + ZYX 欧拉角旋转
    SE3 T({tx, ty, tz}, Quaternion::fromEulerZYX(rz, ry, rx));
    SE3 T_inv = T.inverse();
    SE3 comp = T * T_inv;

    // 验证 comp 是恒等变换
    Vec3 p(1, 1, 1);
    Vec3 r = comp.transformPoint(p);

    EXPECT_NEAR(r.x, p.x, 1e-9);
    EXPECT_NEAR(r.y, p.y, 1e-9);
    EXPECT_NEAR(r.z, p.z, 1e-9);
}

INSTANTIATE_TEST_SUITE_P(
    VariousTransforms,
    SE3InverseParamTest,
    ::testing::Values(
        std::make_tuple(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        std::make_tuple(1.0, 2.0, 3.0, 0.0, 0.0, 0.0),
        std::make_tuple(0.0, 0.0, 0.0, M_PI / 2.0, 0.0, 0.0),
        std::make_tuple(-5.0, 10.0, -3.0, 0.5, -0.3, 0.8),
        std::make_tuple(100.0, -50.0, 20.0, M_PI, 0.0, 0.0)
    )
);
