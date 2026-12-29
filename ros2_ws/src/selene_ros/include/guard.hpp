#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace selene5 {
using Stamp = std::int64_t;  // nanoseconds in the /clock domain
constexpr Stamp tick = 50000000;
struct Command { double v{}, yaw{}; };
struct Output { Command cmd; const char* reason; };

// Arrival time never substitutes for acquisition time. Invalid input revokes
// permission to move until a newer, well-formed message arrives.
struct Stream {
    Stamp stamp{};
    double received{};
    bool valid{};
    void put(Stamp t, double wall, bool ok) {
        valid = t > stamp && ok && std::isfinite(wall);
        // A corrected packet must be newer than the rejected one as well.
        stamp = std::max(stamp, t);
        if (valid) received = wall;
    }
    bool fresh(Stamp now, double wall, Stamp max_age) const {
        return valid && now >= stamp && now - stamp <= max_age
            && wall >= received && wall - received <= .30;
    }
};

class Guard {
    Stream command_, motion_, scan_, charge_;
    Command request_{};
    bool slip_{}, stop_{};
    double battery_{}, range_{};
public:
    void latch(bool stop, Stamp now) {
        stop_ = stop;
        // Invalidate in-flight requests generated before or during the stop.
        command_.put(now, 0., false);
    }
    void command(Stamp s, double wall, Command c) {
        command_.put(s, wall, std::isfinite(c.v) && std::isfinite(c.yaw)
                     && c.v >= 0 && c.v <= .7 && std::abs(c.yaw) <= .8);
        request_ = c;
    }
    void motion(Stamp s, double wall, bool ok, bool slip) {
        motion_.put(s, wall, ok);
        slip_ = slip;
    }
    void scan(Stamp s, double wall, double distance) {
        scan_.put(s, wall, std::isfinite(distance) && distance >= 0);
        range_ = distance;
    }
    void charge(Stamp s, double wall, double fraction) {
        charge_.put(s, wall, std::isfinite(fraction) && fraction >= 0 && fraction <= 1);
        battery_ = fraction;
    }
    Output step(Stamp sim, double wall) const {
        if (stop_) return {{}, "estop"};
        if (!command_.fresh(sim, wall, 4*tick)) return {{}, "command"};
        if (!motion_.fresh(sim, wall, 4*tick)) return {{}, "motion"};
        if (!scan_.fresh(sim, wall, 5*tick)) return {{}, "scan"};
        if (!charge_.fresh(sim, wall, 5*tick)) return {{}, "battery"};
        // BatteryState.percentage is float32, including its exact 10% code.
        if (battery_ <= static_cast<double>(.10f)) return {{}, "reserve"};
        if (range_ < .60) return {{}, "obstacle"};
        if (slip_) return {{std::min(.12, request_.v), request_.yaw}, "slip"};
        return {request_, "ready"};
    }
};
}  // namespace selene5
