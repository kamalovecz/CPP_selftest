#pragma once

#include <cmath>
#include <vector>

namespace robot {

struct Point {
    double x, y;
};

inline double pointDistance(const Point& a, const Point& b) {
    double dx = a.x - b.x;
    double dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

double closestPair(const std::vector<Point>& points);

}