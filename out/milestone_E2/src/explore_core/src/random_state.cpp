#include "explore_core/random_state.hpp"
// Copied from HW2 (rayneharper/HW2 commit a836cdf) hw2_core/src/random_state.cpp; namespace hw2->explore, include path hw2_core->explore_core; otherwise unchanged.

namespace explore {

namespace {
constexpr uint32_t kMask32 = 0xFFFFFFFFu;
}

RandomState::RandomState(uint32_t seed) {
    // init_genrand (same as numpy's mt19937_seed / randomkit rk_seed)
    mt_[0] = seed & kMask32;
    for (int i = 1; i < 624; ++i) {
        mt_[i] = (1812433253u * (mt_[i - 1] ^ (mt_[i - 1] >> 30)) + static_cast<uint32_t>(i)) & kMask32;
    }
    idx_ = 624;
}

uint32_t RandomState::gen_u32() {
    if (idx_ >= 624) {
        for (int i = 0; i < 624; ++i) {
            uint32_t y = (mt_[i] & 0x80000000u) | (mt_[(i + 1) % 624] & 0x7fffffffu);
            mt_[i] = mt_[(i + 397) % 624] ^ (y >> 1) ^ ((y & 1u) ? 0x9908b0dfu : 0u);
        }
        idx_ = 0;
    }
    uint32_t y = mt_[idx_++];
    y ^= (y >> 11);
    y ^= (y << 7) & 0x9d2c5680u;
    y ^= (y << 15) & 0xefc60000u;
    y ^= (y >> 18);
    return y & kMask32;
}

uint32_t RandomState::interval(uint32_t max) {
    // randomkit rk_interval: mask up to the next 2^k-1, reject values > max.
    uint32_t mask = max;
    mask |= mask >> 1;
    mask |= mask >> 2;
    mask |= mask >> 4;
    mask |= mask >> 8;
    mask |= mask >> 16;
    while (true) {
        uint32_t value = gen_u32() & mask;
        if (value <= max) return value;
    }
}

int RandomState::randint(int lo, int hi) {
    // numpy randint(low, high) = low + rk_interval(high - low - 1)
    return lo + static_cast<int>(interval(static_cast<uint32_t>(hi - lo - 1)));
}

}  // namespace explore
