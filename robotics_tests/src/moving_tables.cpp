#include "robotics/moving_tables.hpp"

#include <algorithm>

namespace robot {

int movingTables(const std::vector<std::pair<int, int>>& moves) {
    if (moves.empty()) return 0;

    // cnt[i] = 走廊段 i 被占用的次数（段号 1~200）
    int cnt[205] = {0};

    for (const auto& m : moves) {
        int a = m.first;
        int b = m.second;

        // 将房间号映射到走廊段号
        int l = (std::min(a, b) + 1) / 2;
        int r = (std::max(a, b) + 1) / 2;

        for (int j = l; j <= r; ++j) {
            cnt[j]++;
        }
    }

    int maxConflict = 0;
    for (int i = 1; i <= 200; ++i) {
        maxConflict = std::max(maxConflict, cnt[i]);
    }

    return maxConflict * 10;
}

}  // namespace robot
