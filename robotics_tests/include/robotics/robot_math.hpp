#pragma once

#include <cmath>
#include <array>
#include <vector>

namespace robot {

// ============================================================
// 三维向量
// ============================================================
struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;

    Vec3() = default;
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }

    double norm() const { return std::sqrt(x * x + y * y + z * z); }
    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
};

inline Vec3 operator*(double s, const Vec3& v) { return v * s; }

// ============================================================
// 3x3 矩阵
// ============================================================
struct Mat3x3 {
    // row-major: m[row][col]
    std::array<double, 9> data{};

    Mat3x3() = default;
    Mat3x3(std::array<double, 9> d) : data(d) {}

    static Mat3x3 identity() {
        return Mat3x3({1, 0, 0, 0, 1, 0, 0, 0, 1});
    }

    static Mat3x3 rotationZ(double theta) {
        double c = std::cos(theta), s = std::sin(theta);
        return Mat3x3({c, -s, 0, s, c, 0, 0, 0, 1});
    }

    double operator()(int r, int c) const { return data[r * 3 + c]; }
    double& operator()(int r, int c) { return data[r * 3 + c]; }

    Vec3 operator*(const Vec3& v) const {
        return {
            data[0] * v.x + data[1] * v.y + data[2] * v.z,
            data[3] * v.x + data[4] * v.y + data[5] * v.z,
            data[6] * v.x + data[7] * v.y + data[8] * v.z,
        };
    }

    Mat3x3 operator*(const Mat3x3& o) const {
        Mat3x3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                for (int k = 0; k < 3; ++k)
                    r(i, j) += (*this)(i, k) * o(k, j);
        return r;
    }
};

// ============================================================
// 四元数 (Quaternion / SO3)
// ============================================================
struct Quaternion {
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;

    Quaternion() = default;
    Quaternion(double w_, double x_, double y_, double z_)
        : w(w_), x(x_), y(y_), z(z_) {}

    // ---- 基本运算 ----

    double norm() const {
        return std::sqrt(w * w + x * x + y * y + z * z);
    }

    void normalize() {
        double n = norm();
        if (n > 1e-30) {
            w /= n; x /= n; y /= n; z /= n;
        }
    }

    Quaternion conjugate() const {
        return {w, -x, -y, -z};
    }

    Quaternion inverse() const {
        double n2 = w * w + x * x + y * y + z * z;
        // 对单位四元数, 逆 = 共轭
        return {w / n2, -x / n2, -y / n2, -z / n2};
    }

    // Hamilton 乘积: q1 * q2
    Quaternion operator*(const Quaternion& q) const {
        return {
            w * q.w - x * q.x - y * q.y - z * q.z,
            w * q.x + x * q.w + y * q.z - z * q.y,
            w * q.y - x * q.z + y * q.w + z * q.x,
            w * q.z + x * q.y - y * q.x + z * q.w,
        };
    }

    // 旋转向量: q * (0, v) * q^{-1}
    Vec3 rotate(const Vec3& v) const {
        Quaternion qv(0.0, v.x, v.y, v.z);
        Quaternion r = (*this) * qv * this->conjugate();
        return {r.x, r.y, r.z};
    }

    // ---- 静态工厂 ----

    static Quaternion identity() {
        return {1.0, 0.0, 0.0, 0.0};
    }

    // 轴角 → 四元数 (axis 需归一化)
    static Quaternion fromAxisAngle(const Vec3& axis, double angle) {
        double half = angle * 0.5;
        double s = std::sin(half);
        return {std::cos(half), axis.x * s, axis.y * s, axis.z * s};
    }

    // 旋转矩阵 → 四元数 (trace 方法, 数值稳定)
    static Quaternion fromRotationMatrix(const Mat3x3& R) {
        double trace = R(0, 0) + R(1, 1) + R(2, 2);
        double qw, qx, qy, qz;

        if (trace > 0.0) {
            double s = 2.0 * std::sqrt(trace + 1.0);
            qw = 0.25 * s;
            qx = (R(2, 1) - R(1, 2)) / s;
            qy = (R(0, 2) - R(2, 0)) / s;
            qz = (R(1, 0) - R(0, 1)) / s;
        } else if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
            double s = 2.0 * std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2));
            qw = (R(2, 1) - R(1, 2)) / s;
            qx = 0.25 * s;
            qy = (R(0, 1) + R(1, 0)) / s;
            qz = (R(0, 2) + R(2, 0)) / s;
        } else if (R(1, 1) > R(2, 2)) {
            double s = 2.0 * std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2));
            qw = (R(0, 2) - R(2, 0)) / s;
            qx = (R(0, 1) + R(1, 0)) / s;
            qy = 0.25 * s;
            qz = (R(1, 2) + R(2, 1)) / s;
        } else {
            double s = 2.0 * std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1));
            qw = (R(1, 0) - R(0, 1)) / s;
            qx = (R(0, 2) + R(2, 0)) / s;
            qy = (R(1, 2) + R(2, 1)) / s;
            qz = 0.25 * s;
        }

        Quaternion q(qw, qx, qy, qz);
        q.normalize();
        return q;
    }

    // ZYX 欧拉角 (yaw-pitch-roll, 内旋)
    static Quaternion fromEulerZYX(double yaw, double pitch, double roll) {
        double cy = std::cos(yaw * 0.5), sy = std::sin(yaw * 0.5);
        double cp = std::cos(pitch * 0.5), sp = std::sin(pitch * 0.5);
        double cr = std::cos(roll * 0.5), sr = std::sin(roll * 0.5);

        return {
            cy * cp * cr + sy * sp * sr,
            cy * cp * sr - sy * sp * cr,
            sy * cp * sr + cy * sp * cr,
            sy * cp * cr - cy * sp * sr,
        };
    }

    // ---- 转换 ----

    Mat3x3 toRotationMatrix() const {
        double w2 = w * w, x2 = x * x, y2 = y * y, z2 = z * z;
        double wx = w * x, wy = w * y, wz = w * z;
        double xy = x * y, xz = x * z, yz = y * z;

        return Mat3x3({
            1.0 - 2.0 * (y2 + z2),  2.0 * (xy - wz),        2.0 * (xz + wy),
            2.0 * (xy + wz),        1.0 - 2.0 * (x2 + z2),  2.0 * (yz - wx),
            2.0 * (xz - wy),        2.0 * (yz + wx),        1.0 - 2.0 * (x2 + y2),
        });
    }

    // ---- 插值 ----

    static Quaternion slerp(const Quaternion& q1, const Quaternion& q2, double t) {
        double cosTheta = q1.w * q2.w + q1.x * q2.x + q1.y * q2.y + q1.z * q2.z;

        // 最短弧修正: 若内积为负则翻转 q2
        Quaternion q2_corrected = q2;
        if (cosTheta < 0.0) {
            cosTheta = -cosTheta;
            q2_corrected = {-q2.w, -q2.x, -q2.y, -q2.z};
        }

        // 夹角极小时退化为线性插值, 避免 sin(theta)/theta 奇异性
        if (cosTheta > 0.9995) {
            Quaternion r;
            r.w = q1.w + t * (q2_corrected.w - q1.w);
            r.x = q1.x + t * (q2_corrected.x - q1.x);
            r.y = q1.y + t * (q2_corrected.y - q1.y);
            r.z = q1.z + t * (q2_corrected.z - q1.z);
            r.normalize();
            return r;
        }

        double theta = std::acos(cosTheta);
        double sinTheta = std::sin(theta);

        double a = std::sin((1.0 - t) * theta) / sinTheta;
        double b = std::sin(t * theta) / sinTheta;

        return {
            a * q1.w + b * q2_corrected.w,
            a * q1.x + b * q2_corrected.x,
            a * q1.y + b * q2_corrected.y,
            a * q1.z + b * q2_corrected.z,
        };
    }
};

// ============================================================
// 4x4 齐次变换矩阵 (Homogeneous Matrix)
// ============================================================
// 主要用于与外部 API (OpenGL, URDF, ROS TF) 的互操作
struct Mat4x4 {
    // row-major: data[row * 4 + col]
    std::array<double, 16> data{};

    Mat4x4() = default;
    Mat4x4(std::array<double, 16> d) : data(d) {}

    static Mat4x4 identity() {
        return Mat4x4({
            1, 0, 0, 0,
            0, 1, 0, 0,
            0, 0, 1, 0,
            0, 0, 0, 1,
        });
    }

    double operator()(int r, int c) const { return data[r * 4 + c]; }
    double& operator()(int r, int c) { return data[r * 4 + c]; }

    // 变换点 (w=1, 含平移)
    Vec3 transformPoint(const Vec3& p) const {
        double x = data[0] * p.x + data[1] * p.y + data[2] * p.z + data[3];
        double y = data[4] * p.x + data[5] * p.y + data[6] * p.z + data[7];
        double z = data[8] * p.x + data[9] * p.y + data[10] * p.z + data[11];
        return {x, y, z};
    }

    // 变换向量 (w=0, 仅旋转/缩放)
    Vec3 transformVector(const Vec3& v) const {
        double x = data[0] * v.x + data[1] * v.y + data[2] * v.z;
        double y = data[4] * v.x + data[5] * v.y + data[6] * v.z;
        double z = data[8] * v.x + data[9] * v.y + data[10] * v.z;
        return {x, y, z};
    }

    Mat4x4 operator*(const Mat4x4& o) const {
        Mat4x4 r;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                for (int k = 0; k < 4; ++k)
                    r(i, j) += (*this)(i, k) * o(k, j);
        return r;
    }
};

// ============================================================
// SE(3) 刚体变换 (Rigid Body Transformation)
// ============================================================
// 存储为 (平移, 四元数旋转) 对, 比 4x4 矩阵更高效
struct SE3 {
    Vec3 translation;
    Quaternion rotation;

    SE3() : translation(), rotation() {}  // 恒等变换
    SE3(const Vec3& t, const Quaternion& q) : translation(t), rotation(q) {}

    // ---- 变换 ----

    // 变换点: q.rotate(p) + t
    Vec3 transformPoint(const Vec3& p) const {
        return rotation.rotate(p) + translation;
    }

    // 变换向量: 仅旋转, 忽略平移
    Vec3 transformVector(const Vec3& v) const {
        return rotation.rotate(v);
    }

    // ---- 逆变换 ----
    SE3 inverse() const {
        Quaternion q_inv = rotation.inverse();
        Vec3 t_inv = q_inv.rotate({-translation.x, -translation.y, -translation.z});
        return {t_inv, q_inv};
    }

    // ---- 复合: T_this ∘ T_other ----
    SE3 operator*(const SE3& other) const {
        Vec3 t = rotation.rotate(other.translation) + translation;
        Quaternion q = rotation * other.rotation;
        return {t, q};
    }

    // ---- 静态工厂 ----

    static SE3 identity() {
        return {};
    }

    static SE3 fromTranslation(double x, double y, double z) {
        return {{x, y, z}, Quaternion::identity()};
    }

    static SE3 rotX(double angle) {
        return {{}, Quaternion::fromAxisAngle({1, 0, 0}, angle)};
    }

    static SE3 rotY(double angle) {
        return {{}, Quaternion::fromAxisAngle({0, 1, 0}, angle)};
    }

    static SE3 rotZ(double angle) {
        return {{}, Quaternion::fromAxisAngle({0, 0, 1}, angle)};
    }

    // ---- Mat4x4 转换 ----

    Mat4x4 toMat4x4() const {
        Mat3x3 R = rotation.toRotationMatrix();
        return Mat4x4({
            R(0, 0), R(0, 1), R(0, 2), translation.x,
            R(1, 0), R(1, 1), R(1, 2), translation.y,
            R(2, 0), R(2, 1), R(2, 2), translation.z,
            0,       0,       0,       1,
        });
    }

    static SE3 fromMat4x4(const Mat4x4& m) {
        Vec3 t(m(0, 3), m(1, 3), m(2, 3));
        Mat3x3 R({
            m(0, 0), m(0, 1), m(0, 2),
            m(1, 0), m(1, 1), m(1, 2),
            m(2, 0), m(2, 1), m(2, 2),
        });
        return {t, Quaternion::fromRotationMatrix(R)};
    }
};

// ============================================================
// 二连杆平面机器人 (2-DOF Planar Robot)
// ============================================================
// 用于正/逆运动学测试
struct PlanarRobot2DOF {
    double L1;  // 连杆1长度
    double L2;  // 连杆2长度
};

// 正运动学: 给定关节角 (q1, q2)，返回末端位置
inline Vec3 forwardKinematics(const PlanarRobot2DOF& robot, double q1, double q2) {
    double x = robot.L1 * std::cos(q1) + robot.L2 * std::cos(q1 + q2);
    double y = robot.L1 * std::sin(q1) + robot.L2 * std::sin(q1 + q2);
    return {x, y, 0.0};
}

// 逆运动学: 给定末端位置 (x,y)，返回两组解 [q1_a, q2_a, q1_b, q2_b]
// 返回是否可达
inline bool inverseKinematics(const PlanarRobot2DOF& robot, double x, double y,
                               double& q1_a, double& q2_a,
                               double& q1_b, double& q2_b) {
    double r = std::sqrt(x * x + y * y);
    double L1 = robot.L1, L2 = robot.L2;

    // 检查可达性
    if (r > L1 + L2 || r < std::abs(L1 - L2)) {
        return false;
    }

    double cos_q2 = (r * r - L1 * L1 - L2 * L2) / (2 * L1 * L2);
    // 限制在 [-1, 1] 范围内
    if (cos_q2 > 1.0) cos_q2 = 1.0;
    if (cos_q2 < -1.0) cos_q2 = -1.0;

    double sin_q2_a = std::sqrt(1 - cos_q2 * cos_q2);  // 肘部上
    double sin_q2_b = -sin_q2_a;                        // 肘部下

    q2_a = std::atan2(sin_q2_a, cos_q2);
    q2_b = std::atan2(sin_q2_b, cos_q2);

    double alpha = std::atan2(y, x);

    double beta_a = std::atan2(L2 * sin_q2_a, L1 + L2 * cos_q2);
    q1_a = alpha - beta_a;

    double beta_b = std::atan2(L2 * sin_q2_b, L1 + L2 * cos_q2);
    q1_b = alpha - beta_b;

    return true;
}

// ============================================================
// 五次多项式轨迹
// ============================================================
// s(t) = a0 + a1*t + a2*t^2 + a3*t^3 + a4*t^4 + a5*t^5
// 约束: s(0)=p0, s'(0)=v0, s''(0)=a0
//        s(T)=pf, s'(T)=vf, s''(T)=af
inline std::array<double, 6> quinticCoefficients(
    double p0, double v0, double a0,
    double pf, double vf, double af,
    double T) {

    double T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;

    double dp = pf - p0;

    std::array<double, 6> c;
    c[0] = p0;
    c[1] = v0;
    c[2] = a0 / 2.0;
    c[3] = (20 * dp - (8 * vf + 12 * v0) * T - (3 * a0 - af) * T2) / (2 * T3);
    c[4] = (-30 * dp + (14 * vf + 16 * v0) * T + (3 * a0 - 2 * af) * T2) / (2 * T4);
    c[5] = (12 * dp - 6 * (vf + v0) * T - (a0 - af) * T2) / (2 * T5);
    return c;
}

inline double quinticEval(const std::array<double, 6>& c, double t) {
    double t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t;
    return c[0] + c[1] * t + c[2] * t2 + c[3] * t3 + c[4] * t4 + c[5] * t5;
}

inline double quinticEvalDerivative(const std::array<double, 6>& c, double t) {
    double t2 = t * t, t3 = t2 * t, t4 = t3 * t;
    return c[1] + 2 * c[2] * t + 3 * c[3] * t2 + 4 * c[4] * t3 + 5 * c[5] * t4;
}

} // namespace robot
