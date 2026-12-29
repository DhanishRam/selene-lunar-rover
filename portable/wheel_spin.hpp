#pragma once

#include "slip_detector.hpp"  // Reading, in SI units
#include "spin_weights.hpp"
#include <limits>

namespace selene {

// Offline research classifier. The watchdog and the rover's detector are unchanged.
// Starts at rest. One 20 Hz observation per tick. Fixes must be from this tick.
struct SpinResult {
    bool sampled{};
    bool alert{};
    double probability{};  // meaningful only on a sampled tick
};

class WheelSpin {
public:
    void reset() noexcept { *this = WheelSpin{}; }

    // A rejected reading consumes no tick, including on arithmetic overflow.
    [[nodiscard]] std::optional<SpinResult> update(const Reading& r) noexcept {
        if (!std::isfinite(r.left) || !std::isfinite(r.right) ||
            !std::isfinite(r.accel) || !std::isfinite(r.gyro) ||
            !std::isfinite(r.correction) || tick_ == std::numeric_limits<std::uint64_t>::max() ||
            (r.fixTick ? r.fixTick != tick_ + 1 : r.correction != 0.))
            return std::nullopt;
        WheelSpin next = *this;
        auto result = next.consume(r);
        if (!next.finite() || !std::isfinite(result.probability)) return std::nullopt;
        *this = next;
        return result;
    }

private:
    static constexpr double dt = .05;
    static constexpr std::size_t width = 10;
    std::uint64_t tick_{}, lastFix_{};
    double raw_{}, fused_{}, lastRim_{}, drift_{}, rate_{};
    std::array<double, 8> sums_{};
    std::array<double, width> spin_{};

    bool finite() const noexcept {
        for (double x : {raw_, fused_, lastRim_, drift_, rate_})
            if (!std::isfinite(x)) return false;
        return std::all_of(sums_.begin(), sums_.end(), [](double x){return std::isfinite(x);});
    }

    SpinResult consume(const Reading& r) noexcept {
        const double rim = .5 * (r.left + r.right);
        const double wheel = (rim - lastRim_) / dt;
        lastRim_ = rim;
        raw_ += dt * r.accel;
        fused_ += dt * r.accel;
        if (std::max(std::abs(r.left), std::abs(r.right)) < .02) raw_ = fused_ = 0;
        drift_ += (fused_ - rim) * dt;
        if (r.fixTick) {
            if (lastFix_) {
                const double interval = dt * (r.fixTick - lastFix_);
                rate_ = r.correction / interval;
                fused_ += .35 * std::clamp((r.correction - drift_) / interval, -.15, .15);
            }
            drift_ = 0;
            lastFix_ = r.fixTick;
        }
        auto deficit = [rim](double v) {
            return std::abs(rim) > .15 ? std::clamp(1. - v / rim, -1., 1.) : 0.;
        };
        const std::array<double, 8> row = {
            rim, deficit(raw_), deficit(fused_), std::abs(wheel), std::abs(r.accel),
            std::abs(wheel-r.accel), std::abs(r.gyro), std::abs((r.right-r.left)/.58-r.gyro)
        };
        for (std::size_t i=0; i<row.size(); ++i) sums_[i] += row[i];
        spin_[tick_ % width] = std::max(0., row[2]);
        if (++tick_ % width) return {};
        if (!finite()) return {true, false, std::numeric_limits<double>::quiet_NaN()};
        for (double& x : sums_) x /= width;
        double mean = 0., variance = 0.;
        for (double x : spin_) mean += x;
        mean /= width;
        for (double x : spin_) variance += (x-mean)*(x-mean);
        const std::array<double, 13> features = {
            sums_[0], double(sums_[0] <= .15), sums_[1], sums_[2], mean,
            std::sqrt(variance/width), sums_[3], sums_[4], sums_[5], sums_[6],
            sums_[7], rate_, std::min(2., (tick_-lastFix_)*dt)
        };
        sums_.fill(0.);
        double z = spin_model::intercept;
        for (std::size_t i=0; i<features.size(); ++i)
            z += spin_model::weights[i] * ((features[i]-spin_model::mean[i])/spin_model::scale[i]);
        if (!std::isfinite(z)) return {true, false, std::numeric_limits<double>::quiet_NaN()};
        const double e = std::exp(-std::abs(z));
        const double p = z >= 0 ? 1./(1.+e) : e/(1.+e);
        return {true, p >= spin_model::threshold, p};
    }
};
}  // namespace selene
