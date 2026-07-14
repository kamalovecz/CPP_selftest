#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include "robotics/moving_tables.hpp"

using namespace robot;

// ============================================================
// 搬桌子 —— 基本功能测试
// ============================================================
TEST(MovingTablesTest, EmptyMoves_ReturnsZero) {
    std::vector<std::pair<int, int>> moves;
    EXPECT_EQ(movingTables(moves), 0);
}

TEST(MovingTablesTest, SingleMove_TenMinutes) {
    // 一个桌子搬一次 → 10 分钟
    std::vector<std::pair<int, int>> moves = {{1, 2}};
    EXPECT_EQ(movingTables(moves), 10);
}

TEST(MovingTablesTest, NonOverlapping_CanRunParallel) {
    // 1→2 (段1) 和 5→6 (段3)，不重叠 → 可以同时进行 → 10 分钟
    std::vector<std::pair<int, int>> moves = {{1, 2}, {5, 6}};
    EXPECT_EQ(movingTables(moves), 10);
}

TEST(MovingTablesTest, Overlapping_MustBeSequential) {
    // 1→3 (段1~2) 和 2→4 (段1~2)，完全重叠 → 必须排队 → 20 分钟
    std::vector<std::pair<int, int>> moves = {{1, 3}, {2, 4}};
    EXPECT_EQ(movingTables(moves), 20);
}

TEST(MovingTablesTest, ThreeMoves_AllOverlap) {
    // 1→4 (段1~2), 3→6 (段2~3), 2→5 (段1~3)
    // 三趟都经过段 2 → 必须依次进行 → 30 分钟
    std::vector<std::pair<int, int>> moves = {{1, 4}, {3, 6}, {2, 5}};
    EXPECT_EQ(movingTables(moves), 30);
}

TEST(MovingTablesTest, RoomMapping_12_IsSegment1) {
    // 房间 1、2 共享走廊段 1
    std::vector<std::pair<int, int>> moves = {{1, 2}, {3, 4}};
    // 1→2 走段1，3→4 走段2，不重叠
    EXPECT_EQ(movingTables(moves), 10);
}

TEST(MovingTablesTest, ReverseOrder_SameAsForward) {
    // 从大号码搬到小号码，效果相同
    std::vector<std::pair<int, int>> forward = {{1, 5}, {6, 10}};
    std::vector<std::pair<int, int>> reverse = {{5, 1}, {10, 6}};
    EXPECT_EQ(movingTables(forward), movingTables(reverse));
}

TEST(MovingTablesTest, StressTest_LargeInput) {
    // 构造 100 趟全部经过段 50 的搬动 → 必须全部串行 → 1000 分钟
    std::vector<std::pair<int, int>> moves;
    for (int i = 0; i < 100; ++i) {
        // 房间 99→102 覆盖走廊段 50~51
        moves.push_back({99, 102});
    }
    EXPECT_EQ(movingTables(moves), 1000);  // 100 × 10
}

TEST(MovingTablesTest, ClassicSample_FromHDU1050) {
    // 来自原题的样例
    std::vector<std::pair<int, int>> moves1 = {{10, 20}, {30, 40}, {50, 60}, {70, 80}};
    EXPECT_EQ(movingTables(moves1), 10);

    std::vector<std::pair<int, int>> moves2 = {{1, 3}, {2, 200}};
    EXPECT_EQ(movingTables(moves2), 20);

    std::vector<std::pair<int, int>> moves3 = {{10, 100}, {20, 80}, {30, 50}};
    EXPECT_EQ(movingTables(moves3), 30);
}
