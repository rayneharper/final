#include "explore_core/astar.hpp"
// Copied from HW2 (rayneharper/HW2 commit a836cdf) hw2_core/src/astar.cpp; namespace hw2->explore, include path hw2_core->explore_core; otherwise unchanged.

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace explore {

bool diagonal_ok(const GridMap& gm, int r, int c, int dr, int dc) {
    if (dr != 0 && dc != 0) {
        return gm.is_free(r + dr, c) && gm.is_free(r, c + dc);
    }
    return true;
}

namespace {
struct Node {
    double f;
    int r;
    int c;
};

// Min-heap ordered by (f, r, c) to match Python heapq on (f, (r, c)).
struct NodeCmp {
    bool operator()(const Node& a, const Node& b) const {
        if (a.f != b.f) return a.f > b.f;
        if (a.r != b.r) return a.r > b.r;
        return a.c > b.c;
    }
};
}  // namespace

AstarResult astar(const GridMap& gm, std::pair<int, int> start_rc,
                  std::pair<int, int> end_rc) {
    const double SQ2 = std::sqrt(2.0);
    // Same move order as hw1.
    const int moves[8][3] = {
        {-1, 0, 1}, {1, 0, 1}, {0, -1, 1}, {0, 1, 1},
        {-1, -1, 0}, {-1, 1, 0}, {1, -1, 0}, {1, 1, 0}};
    const double move_cost[8] = {1.0, 1.0, 1.0, 1.0, SQ2, SQ2, SQ2, SQ2};

    auto h = [&](int r, int c) {
        int dr = std::abs(r - end_rc.first);
        int dc = std::abs(c - end_rc.second);
        return static_cast<double>(dr + dc) + (SQ2 - 2.0) * std::min(dr, dc);
    };

    const size_t n = static_cast<size_t>(gm.rows) * gm.cols;
    std::vector<double> g(n, std::numeric_limits<double>::infinity());
    std::vector<int> parent(n, -1);
    std::vector<char> closed(n, 0);

    auto idx = [&](int r, int c) { return static_cast<size_t>(r) * gm.cols + c; };

    std::priority_queue<Node, std::vector<Node>, NodeCmp> open;
    int sr = start_rc.first, sc = start_rc.second;
    int er = end_rc.first, ec = end_rc.second;
    if (!gm.is_free(sr, sc) || !gm.is_free(er, ec)) return {};
    g[idx(sr, sc)] = 0.0;
    open.push({h(sr, sc), sr, sc});

    AstarResult result;
    while (!open.empty()) {
        Node cur = open.top();
        open.pop();
        size_t ci = idx(cur.r, cur.c);
        if (closed[ci]) continue;
        closed[ci] = 1;
        if (cur.r == er && cur.c == ec) {
            result.found = true;
            result.length = g[ci];
            int r = er, c = ec;
            while (true) {
                result.path.emplace_back(r, c);
                int p = parent[idx(r, c)];
                if (p < 0) break;
                r = p / gm.cols;
                c = p % gm.cols;
            }
            std::reverse(result.path.begin(), result.path.end());
            return result;
        }
        for (int m = 0; m < 8; ++m) {
            int nr = cur.r + moves[m][0];
            int nc = cur.c + moves[m][1];
            if (!gm.is_free(nr, nc) || !diagonal_ok(gm, cur.r, cur.c, moves[m][0], moves[m][1])) {
                continue;
            }
            double ng = g[ci] + move_cost[m];
            size_t ni = idx(nr, nc);
            if (ng < g[ni]) {
                g[ni] = ng;
                parent[ni] = static_cast<int>(ci);
                open.push({ng + h(nr, nc), nr, nc});
            }
        }
    }
    return result;
}

}  // namespace explore
