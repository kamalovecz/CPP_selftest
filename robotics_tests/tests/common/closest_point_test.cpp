#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include <cstdlib>

#include "robotics/closest_pair.hpp"

using namespace robot;

// ============================================================
// 最近点对 —— 基本功能测试
// ============================================================
TEST(ClosestPairTest, TwoPoints) {
    std::vector<Point> pts = {{0, 0}, {3, 4}};
    EXPECT_NEAR(closestPair(pts), 5.0, 1e-9);
}

TEST(ClosestPairTest, ThreePoints_SameX) {
    std::vector<Point> pts = {{1, 0}, {1, 3}, {1, 7}};
    EXPECT_NEAR(closestPair(pts), 3.0, 1e-9);
}

TEST(ClosestPairTest, ThreePoints_SameY) {
    std::vector<Point> pts = {{0, 2}, {4, 2}, {9, 2}};
    EXPECT_NEAR(closestPair(pts), 4.0, 1e-9);
}

TEST(ClosestPairTest, CrossMidline) {
    // 最近点对跨越中线
    std::vector<Point> pts = {
        {0, 0},
        {10, 0},         // 距离 10
        {4.9, 5},
        {5.1, 5},        // 距离 0.2 — 跨越中线
    };
    EXPECT_NEAR(closestPair(pts), 0.2, 1e-9);
}

TEST(ClosestPairTest, AllPointsOnOneLine) {
    std::vector<Point> pts = {{0, 0}, {1, 1}, {2, 2}, {3, 3}};
    double expected = std::sqrt(2.0);  // 相邻点距离
    EXPECT_NEAR(closestPair(pts), expected, 1e-9);
}

TEST(ClosestPairTest, EmptySet_ReturnsInfinity) {
    std::vector<Point> pts;
    EXPECT_GT(closestPair(pts), 1e50);
}

TEST(ClosestPairTest, SinglePoint_ReturnsInfinity) {
    std::vector<Point> pts = {{5, 5}};
    EXPECT_GT(closestPair(pts), 1e50);
}

TEST(ClosestPairTest, RandomizedTest) {
    // 随机生成 100 个点，与暴力法对比
    std::vector<Point> pts(100);
    for (auto& p : pts) {
        p.x = static_cast<double>(rand() % 10000) / 100.0;  // 0~99.99
        p.y = static_cast<double>(rand() % 10000) / 100.0;
    }

    double fast = closestPair(pts);

    // 暴力 O(n²) 验证
    double brute = 1e100;
    for (size_t i = 0; i < pts.size(); ++i)
        for (size_t j = i + 1; j < pts.size(); ++j)
            brute = std::min(brute, pointDistance(pts[i], pts[j]));

    EXPECT_NEAR(fast, brute, 1e-9);
}
