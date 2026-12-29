// Copied from HW2 (rayneharper/HW2 commit a836cdf) hw2_core/include/hw2_core/random_state.hpp; namespace hw2->explore, include path hw2_core->explore_core; otherwise unchanged.
// Bit-exact replication of numpy.random.RandomState(seed).randint(lo, hi).
// numpy legacy RandomState = MT19937 (init_genrand) + randomkit rk_interval
// (masked rejection). Verified against numpy 2.2.6 for seeds 1000..1003.
#pragma once

#include <cstdint>

namespace explore {

class RandomState {
public:
    explicit RandomState(uint32_t seed);

    uint32_t gen_u32();                 // one MT19937 32-bit output
    uint32_t interval(uint32_t max);    // uniform in [0, max] (rk_interval)
    int randint(int lo, int hi);        // uniform in [lo, hi)

private:
    uint32_t mt_[624];
    int idx_;
};

}  // namespace explore
