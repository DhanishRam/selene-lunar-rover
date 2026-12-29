#include "contracts.hpp"
#include "slip_detector.hpp"
#include <chrono>
#include <map>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

using namespace std::chrono_literals;
using namespace selene5;
using Imu = sensor_msgs::msg::Imu;
using Joint = sensor_msgs::msg::JointState;
using Scan = sensor_msgs::msg::LaserScan;
using Battery = sensor_msgs::msg::BatteryState;
using Cmd = geometry_msgs::msg::TwistStamped;
using Bool = std_msgs::msg::Bool;
using Text = std_msgs::msg::String;
using Stop = std_srvs::srv::SetBool;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;

double wall() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

class Supervisor final : public rclcpp::Node {
    struct Pair { Imu::ConstSharedPtr imu; Joint::ConstSharedPtr joint; };
    std::map<Stamp, Pair> pending_;
    Stamp last_{};
    selene::SlipDetector detector_;
    Guard guard_;
    rclcpp::Publisher<Cmd>::SharedPtr cmd_;
    rclcpp::Publisher<Text>::SharedPtr status_;
    rclcpp::Publisher<Diagnostics>::SharedPtr diag_;
    rclcpp::Publisher<Bool>::SharedPtr slip_;
    rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<Joint>::SharedPtr joint_sub_;
    rclcpp::Subscription<Battery>::SharedPtr battery_sub_;
    rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
    rclcpp::Subscription<Cmd>::SharedPtr request_sub_;
    rclcpp::Service<Stop>::SharedPtr estop_;
    rclcpp::TimerBase::SharedPtr timer_;

    template<class Msg> Stamp stamp(const Msg& x) {
        return sensor_time(x.header.stamp, now().nanoseconds());
    }
    void combine(Stamp t) {
        if (!t) {
            pending_.erase(t);
            guard_.motion(0, wall(), false, false);
            detector_.reset();
            return;
        }
        const auto& p = pending_.at(t);
        if (t > last_ && p.imu && p.joint) {
            if (t-last_ != tick) detector_.reset();
            double left{}, right{};
            std::optional<selene::Decision> d;
            if (motion_fields(*p.imu, *p.joint, left, right)) {
                d = detector_.update({left, right, p.imu->angular_velocity.z,
                                      p.imu->linear_acceleration.x, 0, 0});
            }
            guard_.motion(t, wall(), d.has_value(), d && d->alert);
            if (d) { Bool m; m.data = d->alert; slip_->publish(m); }
            else detector_.reset();
            last_ = t;
        }
        while (!pending_.empty() && (pending_.size() > 8 || pending_.begin()->first <= last_))
            pending_.erase(pending_.begin());
    }
    void send() {
        auto clock = now();
        Output out = guard_.step(clock.nanoseconds(), wall());
        Cmd m;
        m.header.stamp = clock;
        m.header.frame_id = "base_link";
        m.twist.linear.x = out.cmd.v;
        m.twist.angular.z = out.cmd.yaw;
        cmd_->publish(m);
        Text s; s.data = out.reason; status_->publish(s);
        Diagnostics d;
        d.header.stamp = clock;
        auto& row = d.status.emplace_back();
        row.name = "selene/supervisor"; row.hardware_id = "simulation";
        row.message = s.data;
        row.level = s.data=="ready" ? 0 : (s.data=="slip" ? 1 : 2);
        diag_->publish(d);
    }
public:
    Supervisor() : Node("supervisor") {
        auto sensors = rclcpp::SensorDataQoS();
        cmd_ = create_publisher<Cmd>("/selene/cmd_vel", 1);
        status_ = create_publisher<Text>("/selene/safety_status", 5);
        slip_ = create_publisher<Bool>("/selene/slip_status", 5);
        diag_ = create_publisher<Diagnostics>("/diagnostics", 5);
        request_sub_ = create_subscription<Cmd>("/selene/request", 1, [this](Cmd::ConstSharedPtr x) {
            guard_.command(stamp(*x), wall(), planar_request(*x));
        });
        battery_sub_ = create_subscription<Battery>("/selene/battery_state", sensors, [this](Battery::ConstSharedPtr x) {
            guard_.charge(stamp(*x), wall(), charge_fraction(*x));
        });
        scan_sub_ = create_subscription<Scan>("/selene/scan", sensors, [this](Scan::ConstSharedPtr x) {
            guard_.scan(stamp(*x), wall(), nearest_return(*x));
        });
        imu_sub_ = create_subscription<Imu>("/selene/imu", sensors, [this](Imu::ConstSharedPtr x) {
            auto t=stamp(*x); pending_[t].imu=x; combine(t);
        });
        joint_sub_ = create_subscription<Joint>("/selene/joint_states", sensors, [this](Joint::ConstSharedPtr x) {
            auto t=stamp(*x); pending_[t].joint=x; combine(t);
        });
        estop_ = create_service<Stop>("/selene/estop", [this](Stop::Request::SharedPtr request,
                                                             Stop::Response::SharedPtr response) {
            guard_.latch(request->data, now().nanoseconds()); send(); response->success=true;
            response->message = request->data ? "latched" : "released, awaiting fresh request";
        });
        // Wall timer keeps publishing zero during a frozen simulation clock.
        timer_ = create_wall_timer(50ms, [this](){send();});
    }
};
int main(int argc, char** argv) {
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<Supervisor>());
    rclcpp::shutdown();
}
