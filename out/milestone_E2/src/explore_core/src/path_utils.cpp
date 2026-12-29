#include "explore_core/path_utils.hpp"
// Copied from HW2 (rayneharper/HW2 commit a836cdf) hw2_core/src/path_utils.cpp; namespace hw2->explore, include path hw2_core->explore_core; otherwise unchanged.

#include <cmath>
#include <utility>

namespace explore {

std::vector<int> douglas_peucker(const std::vector<Point2>& points, double eps) {
    const int N = static_cast<int>(points.size());
    std::vector<int> idx;
    if (N <= 1) {
        for (int i = 0; i < N; ++i) idx.push_back(i);
        return idx;
    }

    std::vector<char> keep(N, 0);
    keep[0] = keep[N - 1] = 1;
    std::vector<std::pair<int, int>> stack;
    stack.emplace_back(0, N - 1);

    while (!stack.empty()) {
        auto [i, j] = stack.back();
        stack.pop_back();
        if (j <= i + 1) continue;

        const double ax = points[i][0], ay = points[i][1];
        const double bx = points[j][0], by = points[j][1];
        const double abx = bx - ax, aby = by - ay;
        const double L = std::hypot(abx, aby);

        int k = -1;
        double best = -1.0;
        for (int m = i + 1; m < j; ++m) {
            double d;
            if (L < 1e-9) {
                d = std::hypot(points[m][0] - ax, points[m][1] - ay);
            } else {
                d = std::abs(abx * (points[m][1] - ay) - aby * (points[m][0] - ax)) / L;
            }
            // np.argmax returns the first maximum; strict '>' preserves that.
            if (d > best) {
                best = d;
                k = m;
            }
        }
        if (k >= 0 && best > eps) {
            keep[k] = 1;
            stack.emplace_back(i, k);
            stack.emplace_back(k, j);
        }
    }

    for (int i = 0; i < N; ++i) {
        if (keep[i]) idx.push_back(i);
    }
    return idx;
}

}  // namespace explore
