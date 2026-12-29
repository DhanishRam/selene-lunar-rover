// Read-only scoring adapter. The policy receives the six measurements only.
#include "../portable/slip_detector.hpp"
#include <cstddef>
#include <cstdint>

extern "C" int evaluate_windows(const double* values, std::size_t n, std::uint8_t* out) {
    selene::SlipDetector detector;
    std::size_t samples = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const double* m = values + i*6;
        const auto tick = static_cast<std::uint64_t>(m[4]);
        const auto d = detector.update({m[0],m[1],m[2],m[3],tick,m[5]});
        if (!d) return -1;
        if (d->sampled) {
            out[3*samples] = d->features[0] >= .20;  // fixed relative velocity deficit
            out[3*samples+1] = d->tree;              // raw tree without alarm hold
            out[3*samples+2] = d->alert;             // tree + onset + 0.8 s hold
            ++samples;
        }
    }
    return static_cast<int>(samples);
}
