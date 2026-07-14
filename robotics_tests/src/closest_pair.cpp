#include "robotics/closest_pair.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace robot {

static bool cmpx(const Point& a, const Point& b) {
    if (a.x != b.x) return a.x < b.x;
    return a.y < b.y;
}

static double findClosest(const Point* p, int* num, int l, int r) {
    if (l == r) return 1e100;  // 一个点，无距离
    if (l + 1 == r) return pointDistance(p[l], p[r]);
    if (l + 2 == r) {
        double d1 = pointDistance(p[l], p[l + 1]);
        double d2 = pointDistance(p[l + 1], p[r]);
        double d3 = pointDistance(p[l], p[r]);
        return std::min({d1, d2, d3});
    }

    int mid = (l + r) / 2;
    double midX = p[mid].x;
    double ans = std::min(findClosest(p, num, l, mid),
                          findClosest(p, num, mid + 1, r));

    // 收集靠近中线的候选点
    int cnt = 0;
    for (int i = l; i <= r; ++i) {
        if (std::fabs(p[i].x - midX) <= ans)
            num[cnt++] = i;
    }

    // 按 y 排序候选点下标
    std::sort(num, num + cnt, [&](int a, int b) {
        return p[a].y < p[b].y;
    });

    for (int i = 0; i < cnt; ++i) {
        for (int j = i + 1; j < cnt; ++j) {
            if (p[num[j]].y - p[num[i]].y > ans) break;
            ans = std::min(ans, pointDistance(p[num[i]], p[num[j]]));
        }
    }

    return ans;
}

double closestPair(const std::vector<Point>& points) {
    if (points.size() < 2) return 1e100;

    // 拷贝一份按 x 排序
    std::vector<Point> sorted = points;
    std::sort(sorted.begin(), sorted.end(), cmpx);

    std::vector<int> num(sorted.size());
    return findClosest(sorted.data(), num.data(), 0,
                       static_cast<int>(sorted.size()) - 1);
}

}  // namespace robot
