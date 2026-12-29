// Copied from HW2 (hw2_core/src/sdf.cpp); namespace hw2->explore, include path hw2_core->explore_core.
// E3 change: Sdf::build() computes the same exact cell-grid EDT
//   free:  +sqrt(min_{obstacle cell} (dr^2+dc^2)) * res
//   obs :  -sqrt(min_{free cell} (dr^2+dc^2)) * res
// with a separable squared Euclidean distance transform (O(rows*cols)) instead
// of the HW2 O((rows*cols)^2) brute force, because E3 rebuilds the SDF every
// replan. Equivalence is checked in e3_check.
#include "explore_core/sdf.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace explore {

namespace {

constexpr double kInf = 1e12;

// 1D squared distance transform (Felzenszwalb & Huttenlocher 2012).
// f: size n (0 at a feature, kInf elsewhere) -> d[i] = min_q (f[q] + (i-q)^2).
void edt1d(const std::vector<double>& f, int n, std::vector<double>& d,
           std::vector<int>& v, std::vector<double>& z) {
    int k = 0;
    v[0] = 0;
    z[0] = -1e30;
    z[1] = 1e30;
    for (int q = 1; q < n; ++q) {
        double s = ((f[q] + static_cast<double>(q) * q) -
                    (f[v[k]] + static_cast<double>(v[k]) * v[k])) /
                   (2.0 * (q - v[k]));
        while (k > 0 && s <= z[k]) {
            --k;
            s = ((f[q] + static_cast<double>(q) * q) -
                 (f[v[k]] + static_cast<double>(v[k]) * v[k])) /
                (2.0 * (q - v[k]));
        }
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = 1e30;
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[k + 1] < q) ++k;
        const double dq = q - v[k];
        d[q] = dq * dq + f[v[k]];
    }
}

// Squared distance [cells^2] from every cell to the nearest cell with mask==1.
void squared_edt(const std::vector<uint8_t>& mask, int rows, int cols,
                 std::vector<double>& out) {
    std::vector<double> col(static_cast<size_t>(cols) * rows, kInf);
    std::vector<double> f(static_cast<size_t>(std::max(rows, cols)), 0.0);
    std::vector<double> d(f.size(), 0.0);
    std::vector<double> z(f.size() + 1, 0.0);
    std::vector<int> v(f.size(), 0);
    // Pass 1: along columns (within each row).
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            f[c] = mask[static_cast<size_t>(r) * cols + c] ? 0.0 : kInf;
        }
        edt1d(f, cols, d, v, z);
        for (int c = 0; c < cols; ++c) {
            col[static_cast<size_t>(r) * cols + c] = d[c];
        }
    }
    // Pass 2: along rows (within each column).
    out.assign(static_cast<size_t>(rows) * cols, 0.0);
    for (int c = 0; c < cols; ++c) {
        for (int r = 0; r < rows; ++r) {
            f[r] = col[static_cast<size_t>(r) * cols + c];
        }
        edt1d(f, rows, d, v, z);
        for (int r = 0; r < rows; ++r) {
            out[static_cast<size_t>(r) * cols + c] = d[r];
        }
    }
}

}  // namespace

void Sdf::build(const GridMap& gm) {
    rows_ = gm.rows;
    cols_ = gm.cols;
    res_ = gm.resolution;
    sdf_.assign(static_cast<size_t>(rows_) * cols_, 0.0);

    const size_t n = static_cast<size_t>(rows_) * cols_;
    std::vector<uint8_t> obs(n, 0), free_mask(n, 0);
    long n_obs = 0;
    for (size_t i = 0; i < n; ++i) {
        if (gm.grid[i] == 1) {
            obs[i] = 1;
            ++n_obs;
        } else {
            free_mask[i] = 1;
        }
    }

    if (n_obs == 0 || n_obs == static_cast<long>(n)) {
        const double big = 1e9;
        std::fill(sdf_.begin(), sdf_.end(), (n_obs == 0) ? big : -big);
        return;
    }

    std::vector<double> d_to_obs, d_to_free;
    squared_edt(obs, rows_, cols_, d_to_obs);
    squared_edt(free_mask, rows_, cols_, d_to_free);
    for (size_t i = 0; i < n; ++i) {
        if (obs[i]) {
            sdf_[i] = -std::sqrt(d_to_free[i]) * res_;
        } else {
            sdf_[i] = std::sqrt(d_to_obs[i]) * res_;
        }
    }
}

namespace {
inline double clampd(double v, double lo, double hi) {
    return std::min(std::max(v, lo), hi);
}
}  // namespace

void Sdf::query(double x, double y, double& d, double& gx, double& gy) const {
    if (sdf_.empty() || cols_ < 2 || rows_ < 2) {
        d = 1e9;
        gx = gy = 0.0;
        return;
    }
    // E3 robustness (2026-12-29): non-finite trial points (e.g. from a
    // diverging L-BFGS line search) are treated as blocked; this also prevents
    // NaN from reaching the integer grid indexing below.
    if (!std::isfinite(x) || !std::isfinite(y)) {
        d = -1e6;
        gx = 0.0;
        gy = 0.0;
        return;
    }
    // E3: points outside the map are treated as blocked, matching the dense
    // trajectory check (out-of-map cell = collision). The value is minus the
    // distance outside the map border and the gradient points inward.
    const double W = cols_ * res_;
    const double H = rows_ * res_;
    if (x < 0.0 || x > W || y < 0.0 || y > H) {
        const double dxo = (x < 0.0) ? -x : ((x > W) ? x - W : 0.0);
        const double dyo = (y < 0.0) ? -y : ((y > H) ? y - H : 0.0);
        const double dist = std::hypot(dxo, dyo);
        d = -dist;
        gx = 0.0;
        gy = 0.0;
        if (dist > 1e-12) {
            gx = (x < 0.0) ? dxo / dist : ((x > W) ? -dxo / dist : 0.0);
            gy = (y < 0.0) ? dyo / dist : ((y > H) ? -dyo / dist : 0.0);
        }
        return;
    }
    // Grid cell centers are at (col+0.5)*res, (row+0.5)*res.
    double fxg = clampd(x / res_ - 0.5, 0.0, static_cast<double>(cols_ - 1));
    double fyg = clampd(y / res_ - 0.5, 0.0, static_cast<double>(rows_ - 1));
    int i0 = std::min(static_cast<int>(std::floor(fxg)), cols_ - 2);
    int j0 = std::min(static_cast<int>(std::floor(fyg)), rows_ - 2);
    int i1 = i0 + 1;
    int j1 = j0 + 1;
    const double fx = fxg - i0;
    const double fy = fyg - j0;

    const double v00 = sdf_[static_cast<size_t>(j0) * cols_ + i0];
    const double v10 = sdf_[static_cast<size_t>(j0) * cols_ + i1];
    const double v01 = sdf_[static_cast<size_t>(j1) * cols_ + i0];
    const double v11 = sdf_[static_cast<size_t>(j1) * cols_ + i1];

    d = (1 - fx) * (1 - fy) * v00 + fx * (1 - fy) * v10 +
        (1 - fx) * fy * v01 + fx * fy * v11;

    const double dfx = (1 - fy) * (v10 - v00) + fy * (v11 - v01);
    const double dfy = (1 - fx) * (v01 - v00) + fx * (v11 - v10);
    gx = dfx / res_;
    gy = dfy / res_;

    // E3 (default ON, confirmed 2026-12-29): continuous border obstacle.
    if (boundary_obstacle_) {
        const double db = std::min(std::min(x, W - x), std::min(y, H - y));
        if (db < d) {
            d = db;
            if (db == x) {
                gx = 1.0;
                gy = 0.0;
            } else if (db == W - x) {
                gx = -1.0;
                gy = 0.0;
            } else if (db == y) {
                gx = 0.0;
                gy = 1.0;
            } else {
                gx = 0.0;
                gy = -1.0;
            }
        }
    }
}

double Sdf::value(double x, double y) const {
    double d, gx, gy;
    query(x, y, d, gx, gy);
    return d;
}

}  // namespace explore
