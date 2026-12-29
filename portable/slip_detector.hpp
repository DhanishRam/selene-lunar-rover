#pragma once

#include "generated_tree.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>

namespace selene {
struct Reading {
    double left, right;       // encoder rim speeds [m/s]
    double gyro, accel;       // yaw [rad/s], longitudinal acceleration [m/s^2]
    std::uint64_t fixTick{};  // acquisition tick of a newly accepted fix, else 0
    double correction{};      // longitudinal EKF correction [m], else 0
};

using Features = std::array<double, 5>;

struct Decision {
    bool sampled{}, tree{}, onset{}, alert{};
    Features features{};      // valid only on a sampling tick
};

inline bool predict(const Features& x) noexcept {
    int i = 0;
    while (model::nodes[i].feature >= 0) {
        const auto& node = model::nodes[i];
        i = node.left + (x[node.feature] >= node.cut);
    }
    return model::nodes[i].positive;
}

// One instance per mission, one update per 50 ms. Fixed-size state only.
class SlipDetector {
public:
    void reset() noexcept { *this = SlipDetector{}; }

    // Invalid input leaves state unchanged. The caller can correct the same tick.
    [[nodiscard]] std::optional<Decision> update(const Reading& s) noexcept {
        if (!std::isfinite(s.left) || !std::isfinite(s.right) || !std::isfinite(s.gyro)
            || !std::isfinite(s.accel) || !std::isfinite(s.correction)
            || (!s.fixTick && s.correction != 0)
            || (s.fixTick && (s.fixTick <= lastFix_ || s.fixTick > tick_ + 1
                               || tick_ + 1 - s.fixTick > 40))) {
            return std::nullopt;
        }

        ++tick_;
        if (s.fixTick) {
            const double interval = s.fixTick * dt - lastFix_ * dt;
            correctionRate_ = s.correction / std::max(dt, interval);
            lastFix_ = s.fixTick;
        }
        velocity_ += dt * s.accel;
        if (std::abs(s.left) < .02 && std::abs(s.right) < .02) velocity_ = 0;
        const double rim = .5 * (s.left + s.right);
        const double deficit = std::abs(rim) > .15
            ? std::clamp(1. - velocity_ / rim, -1., 1.) : 0.;
        ring_[tick_ % ring_.size()] = {
            rim, s.accel, deficit, std::abs((s.right - s.left) / track - s.gyro)
        };

        Decision d;
        if (tick_ % stride == 0) {
            d.sampled = true;
            d.features = window();
            d.tree = predict(d.features);
            d.onset = tick_ > width && onset();
            if (d.tree || d.onset) holdThrough_ = tick_ + 16; // 0.8 s
            alert_ = tick_ <= holdThrough_;
        }
        d.alert = alert_;
        return d;
    }

private:
    static constexpr double dt = .05, track = .58;
    static constexpr unsigned stride = 5, width = 10;
    struct Point { double rim, accel, deficit, yawError; };
    std::array<Point, width + 1> ring_{};
    std::uint64_t tick_{}, lastFix_{}, holdThrough_{};
    double velocity_{}, correctionRate_{};
    bool alert_{};

    const Point& ago(unsigned age) const noexcept {
        return ring_[(tick_ - age) % ring_.size()];
    }

    Features window() const noexcept {
        const unsigned n = tick_ < width ? static_cast<unsigned>(tick_) : width;
        double deficit = 0, yaw = 0, accel = 0;
        for (unsigned i = n; i > 0; --i) {
            const auto& p = ago(i - 1);
            deficit += p.deficit;
            yaw += p.yawError;
            accel += std::abs(p.accel);
        }
        const bool missing = !lastFix_ || tick_ * dt - lastFix_ * dt > 1.25;
        return {deficit / n, yaw / n, accel / n,
                missing ? 0. : correctionRate_, missing ? 1. : 0.};
    }

    // Compare five changes from the older half of the window. The extra
    // reading immediately before the window supplies the first baseline.
    bool onset() const noexcept {
        for (unsigned i = width; i > stride; --i) {
            const auto& before = ago(i);
            const auto& after = ago(i - 1);
            const double change = (after.rim - before.rim) - after.accel * dt;
            if (before.rim > .15 && change > .20 * before.rim) return true;
        }
        return false;
    }
};
} // namespace selene
