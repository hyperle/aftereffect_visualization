#pragma once

#include <cstdint>

namespace rmcs_aftereffect_visualization {

inline int64_t normalize_sampling_divider(int64_t sampling_divider) {
    return sampling_divider > 0 ? sampling_divider : 1;
}

class SamplingDivider {
public:
    explicit SamplingDivider(int64_t sampling_divider = 1)
        : sampling_divider_(normalize_sampling_divider(sampling_divider)) {}

    int64_t value() const { return sampling_divider_; }

    bool should_sample_now() {
        const bool should_sample = (update_counter_ % sampling_divider_) == 0;
        ++update_counter_;
        return should_sample;
    }

private:
    int64_t sampling_divider_{1};
    int64_t update_counter_{0};
};

} // namespace rmcs_aftereffect_visualization
