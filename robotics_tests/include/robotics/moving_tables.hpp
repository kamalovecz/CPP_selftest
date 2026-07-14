#pragma once

#include <vector>
#include <utility>

namespace robot {

// 搬桌子问题 (HDU 1050)
// moves: 每对 (a, b) 表示从房间 a 搬到房间 b
// 返回: 最少需要的时间 (每趟 10 分钟)
//
// 算法: 将房间号映射到走廊段，贪心求最大区间重叠数 × 10
// 房间 1,2 → 走廊段 1; 房间 3,4 → 走廊段 2; ...
// 复杂度 O(n × 段数)，n = moves.size()，段数最坏 200
int movingTables(const std::vector<std::pair<int, int>>& moves);

}  // namespace robot
