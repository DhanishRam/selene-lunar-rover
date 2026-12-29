#pragma once

#include "guard.hpp"

// The templates consume ROS message fields directly. The same code runs in
// adapter tests with plain C++ structs, without a ROS installation.
namespace selene5 {
template<class Time>
Stamp sensor_time(const Time& s, Stamp now) {
    // /clock and samples arrive on independent queues. Permit one tick of skew
    // at intake. Guard::step still withholds output until /clock catches up.
    if (s.sec < 0 || s.nanosec >= 1000000000u || now <= 0) return 0;
    const Stamp t = Stamp(s.sec) * 1000000000 + s.nanosec;
    return t - now <= tick ? t : 0;
}

template<class TwistStamped>
Command planar_request(const TwistStamped& msg) {
    const auto& v = msg.twist.linear;
    const auto& w = msg.twist.angular;
    if (msg.header.frame_id != "base_link" || v.y != 0 || v.z != 0 || w.x != 0 || w.y != 0)
        return {-1.,0.};
    return {v.x, w.z};
}

template<class Battery>
double charge_fraction(const Battery& msg) {
    return msg.present && msg.header.frame_id == "base_link" ? msg.percentage : -1.;
}

template<class Scan>
double nearest_return(const Scan& msg) {
    // SELENE's scan spans -90 to +90 degrees at 6 degree intervals. A
    // truncated scan or short range limit cannot certify the braking zone.
    constexpr double half_pi = 1.5707963267948966;
    auto near = [](double a, double b) { return std::abs(a-b) < 1.e-6; };
    if (msg.header.frame_id != "lidar_link" || msg.ranges.size() != 31 ||
        !near(msg.angle_min,-half_pi) || !near(msg.angle_max,half_pi) ||
        !near(msg.angle_increment,half_pi/15) || !near(msg.range_min,.04) ||
        !near(msg.range_max,4.)) return -1.;
    double nearest = msg.range_max;
    for (auto r : msg.ranges) {
        if (!std::isfinite(r) || r < msg.range_min || r > msg.range_max) return -1.;
        nearest = std::min(nearest, double(r));
    }
    return nearest;
}

template<class Imu, class Joint>
bool motion_fields(const Imu& imu, const Joint& joint, double& left, double& right) {
    if (imu.header.frame_id != "imu_link" || joint.header.frame_id != "base_link" ||
        joint.name.size() != joint.velocity.size() || joint.name.size() != joint.position.size() ||
        !std::isfinite(imu.angular_velocity.z) || !std::isfinite(imu.linear_acceleration.x))
        return false;
    auto speed = [&](const char* name, double& result) {
        const auto& names = joint.name;
        auto it = std::find(names.begin(), names.end(), name);
        if (it == names.end() || std::find(it+1, names.end(), name) != names.end()) return false;
        result = joint.velocity[it - names.begin()] * .14;
        return std::isfinite(result);
    };
    return speed("left_middle_spin", left) && speed("right_middle_spin", right);
}
} // namespace selene5
