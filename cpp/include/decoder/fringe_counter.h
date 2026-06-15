#ifndef DECODER_FRINGE_COUNTER_H
#define DECODER_FRINGE_COUNTER_H

#include <cstdint>
#include <cmath>

namespace litho {

class FringeCounter {
public:
    FringeCounter() noexcept = default;

    void reset() noexcept {
        total_fringes_ = 0;
        last_phase_ = 0;
        overflow_count_ = 0;
    }

    int32_t update(uint32_t current_phase) noexcept {
        constexpr uint32_t MODULUS = 1u << 28;
        constexpr int32_t HALF_MOD = static_cast<int32_t>(MODULUS / 2);

        int32_t delta = static_cast<int32_t>(current_phase) - static_cast<int32_t>(last_phase_);

        if (delta > HALF_MOD) {
            delta -= static_cast<int32_t>(MODULUS);
            --overflow_count_;
        } else if (delta < -HALF_MOD) {
            delta += static_cast<int32_t>(MODULUS);
            ++overflow_count_;
        }

        int32_t fringe_delta = delta >> 8;
        total_fringes_ += fringe_delta;
        last_phase_ = current_phase;

        return fringe_delta;
    }

    int32_t total_fringes() const noexcept { return total_fringes_; }
    uint32_t last_phase() const noexcept { return last_phase_; }
    int32_t overflow_count() const noexcept { return overflow_count_; }

    double displacement_nm() const noexcept {
        return static_cast<double>(total_fringes_) * FRINGE_RESOLUTION_NM;
    }

    static int32_t phase_to_fringe_delta(uint32_t prev_phase, uint32_t curr_phase) noexcept {
        constexpr uint32_t MODULUS = 1u << 28;
        constexpr int32_t HALF_MOD = static_cast<int32_t>(MODULUS / 2);

        int32_t delta = static_cast<int32_t>(curr_phase) - static_cast<int32_t>(prev_phase);

        if (delta > HALF_MOD) {
            delta -= static_cast<int32_t>(MODULUS);
        } else if (delta < -HALF_MOD) {
            delta += static_cast<int32_t>(MODULUS);
        }

        return delta >> 8;
    }

private:
    int32_t total_fringes_ = 0;
    uint32_t last_phase_ = 0;
    int32_t overflow_count_ = 0;
};

}
#endif
