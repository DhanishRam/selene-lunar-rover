#include "contracts.hpp"

#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using namespace selene5;
namespace {
struct Header { std::string frame_id; };
struct Time { int32_t sec; uint32_t nanosec; };
struct Vector { double x{}, y{}, z{}; };
struct Twist { Vector linear, angular; };
struct Request { Header header{"base_link"}; Twist twist; };
struct Battery { Header header{"base_link"}; bool present{true}; float percentage{.10f}; };
struct Scan {
    Header header{"lidar_link"};
    std::vector<float> ranges = std::vector<float>(31, 4.f);
    float angle_min{-1.5707963f}, angle_max{1.5707963f}, angle_increment{.10471976f};
    float range_min{.04f}, range_max{4.f};
};
struct Imu { Header header{"imu_link"}; Vector angular_velocity, linear_acceleration; };
struct Joint {
    Header header{"base_link"};
    std::vector<std::string> name{"right_middle_spin", "left_middle_spin"};
    std::vector<double> velocity{1.,2.}, position{0.,0.};
};
constexpr Stamp t = 40*tick;
constexpr float bad = std::numeric_limits<float>::quiet_NaN();

void stopped(Output out, const char* reason) {
    assert(out.cmd.v == 0 && out.cmd.yaw == 0 && std::strcmp(out.reason, reason) == 0);
}
void timestamp_checks() {
    assert(sensor_time(Time{2,0},0) == 0);
    assert(sensor_time(Time{-1,1},t) == 0);
    assert(sensor_time(Time{1,1000000000},t) == 0);
    assert(sensor_time(Time{2,50000000},t) == t+tick);
    assert(sensor_time(Time{2,50000001},t) == 0);
    assert(sensor_time(Time{1,999999999},t) == t-1);
}
void request_checks() {
    Guard guard;
    Request msg;
    msg.twist.linear.x = .5;
    msg.twist.angular.z = .2;
    guard.motion(t, 0., true, false);
    guard.scan(t, 0., 4.);
    guard.charge(t, 0., .9);
    guard.command(t, 0., planar_request(msg));
    assert(guard.step(t, 0.).cmd.v == .5);
    guard.latch(true, t);
    guard.latch(false, t+tick);
    // A request queued in DDS before release must not restart the drive.
    guard.command(t+tick, .01, planar_request(msg));
    stopped(guard.step(t+tick,.01), "command");
    guard.command(t+2*tick, .02, planar_request(msg));
    assert(guard.step(t+2*tick,.02).cmd.yaw == .2);
    msg.twist.linear.y = bad;
    guard.command(t+3*tick, .03, planar_request(msg));
    stopped(guard.step(t+3*tick,.03), "command");
    msg.twist.linear.y = 0.;
    guard.command(t+3*tick, .04, planar_request(msg));
    stopped(guard.step(t+3*tick,.04), "command"); // replay after invalid
    msg.header.frame_id = "map";
    guard.command(t+4*tick, .05, planar_request(msg));
    stopped(guard.step(t+4*tick,.05), "command");
}
void battery_checks() {
    Guard guard;
    Battery msg;
    guard.motion(t, 0., true, false);
    guard.scan(t, 0., 4.);
    guard.command(t, 0., {.4, .1});
    guard.charge(t, 0., charge_fraction(msg));
    stopped(guard.step(t, 0.), "reserve");
    msg.percentage = std::nextafter(.10f,1.f);
    guard.charge(t+1, 0., charge_fraction(msg));
    assert(guard.step(t+1, 0.).cmd.v == .4);
    msg.present = false;
    guard.charge(t+2, 0., charge_fraction(msg));
    stopped(guard.step(t+2, 0.), "battery");
    msg.present = true;
    msg.header.frame_id = "map";
    guard.charge(t+3, 0., charge_fraction(msg));
    stopped(guard.step(t+3, 0.), "battery");
}
void scan_checks() {
    Scan msg;
    msg.ranges[30] = .5f;
    assert(nearest_return(msg) == .5);
    msg.ranges.pop_back();
    assert(nearest_return(msg) < 0);
    msg.ranges.push_back(bad);
    assert(nearest_return(msg) < 0);
    msg.ranges.back() = 4.f;
    msg.angle_increment = 0.f;
    assert(nearest_return(msg) < 0);
    msg = Scan{};
    msg.range_min = bad;
    assert(nearest_return(msg) < 0);
    msg = Scan{};
    msg.header.frame_id = "imu_link";
    assert(nearest_return(msg) < 0);
}
void motion_checks() {
    Imu imu;
    Joint joints;
    double left{}, right{};
    assert(motion_fields(imu, joints, left, right));
    assert(left == .28 && right == .14);
    joints.name[0] = joints.name[1];
    assert(!motion_fields(imu, joints, left, right));
    joints = Joint{};
    joints.velocity.pop_back();
    assert(!motion_fields(imu, joints, left, right));
    joints = Joint{};
    imu.header.frame_id = "map";
    assert(!motion_fields(imu, joints, left, right));
    imu = Imu{};
    imu.angular_velocity.z = bad;
    assert(!motion_fields(imu, joints, left, right));
}
} // namespace

int main() {
    timestamp_checks();
    request_checks();
    battery_checks();
    scan_checks();
    motion_checks();
    std::cout << "C++ adapter checks passed (clock, request, battery, scan, motion).\n";
}
