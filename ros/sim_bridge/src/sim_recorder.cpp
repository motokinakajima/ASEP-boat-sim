#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "msgs/msg/motor_pwm.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float64.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>

// Writes one CSV per boat: where it really was, where it thought it was, and what it decided.
// Also tells the run script when all of the boat's nodes are up, and ends the launch when time is up,
// or earlier, at the time that the run script writes into the file stop_at (see scripts/settled.py).
// timing_*.json says whether the nodes kept up with the simulation: messages are dropped when they did not.
class SimRecorder : public rclcpp::Node {
public:
    SimRecorder() : Node("sim_recorder") {
        const auto id = std::to_string(this->declare_parameter("my_id", 1));
        const auto dir = this->declare_parameter("out_dir", std::string("."));
        period_ = 1.0 / this->declare_parameter("record_hz", 10.0);
        stop_at_s_ = this->declare_parameter("stop_at_s", 0.0);
        expected_nodes_ = this->declare_parameter("expected_nodes", std::vector<std::string>{});
        ready_path_ = dir + "/ready_" + id;
        recording_path_ = dir + "/recording_" + id;
        timing_path_ = dir + "/timing_" + id + ".json";
        stop_path_ = dir + "/stop_at";

        csv_.open(dir + "/boat" + id + ".csv");
        csv_ << "t,x,y,yaw,v,w,est_x,est_y,scalar,desired_x,desired_y,avoid_x,avoid_y,cohesion_x,cohesion_y,descent_x,descent_y,pwm_port,pwm_starboard\n";

        const auto latest = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
        estimate_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("state/odom", latest,
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) { estimate_ = *msg; ++estimate_count_; });
        scalar_sub_ = this->create_subscription<std_msgs::msg::Float64>("scalar", latest,
            [this](const std_msgs::msg::Float64::SharedPtr msg) { scalar_ = msg->data; });
        pwm_sub_ = this->create_subscription<msgs::msg::MotorPwm>("cmd/motor_pwm", latest,
            [this](const msgs::msg::MotorPwm::SharedPtr msg) { pwm_ = *msg; ++pwm_count_; });

        const std::array<const char*, 4> topics = {"cmd/desired_vel", "debug/avoidance", "debug/cohesion", "debug/descent"};
        for (size_t i = 0; i < topics.size(); ++i) {
            vector_subs_[i] = this->create_subscription<geometry_msgs::msg::Vector3Stamped>(topics[i], latest,
                [this, i](const geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
                    vectors_[i] = msg->vector;
                    if (i == 0) ++desired_count_;
                });
        }
        truth_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("sim/truth", rclcpp::QoS(10),
            std::bind(&SimRecorder::truth_callback, this, std::placeholders::_1));

        ready_timer_ = this->create_wall_timer(std::chrono::milliseconds(200), std::bind(&SimRecorder::check_ready, this));
    }

private:
    double period_, stop_at_s_, next_ = 0.0, next_look_ = 0.0;
    std::string ready_path_, recording_path_, timing_path_, stop_path_;
    std::vector<std::string> expected_nodes_;
    std::ofstream csv_;

    int pwm_count_ = 0, desired_count_ = 0, estimate_count_ = 0, truth_count_ = 0;
    double first_t_ = 0.0, estimate_age_sum_ = 0.0;

    nav_msgs::msg::Odometry estimate_;
    double scalar_ = std::nan("");
    msgs::msg::MotorPwm pwm_;
    std::array<geometry_msgs::msg::Vector3, 4> vectors_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr truth_sub_, estimate_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr scalar_sub_;
    rclcpp::Subscription<msgs::msg::MotorPwm>::SharedPtr pwm_sub_;
    std::array<rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr, 4> vector_subs_;
    rclcpp::TimerBase::SharedPtr ready_timer_;

    void check_ready() {
        const auto names = this->get_node_names();
        for (const auto& expected : expected_nodes_) {
            const bool found = std::any_of(names.begin(), names.end(), [&](const std::string& n) { return n == "/" + expected; });
            if (!found) return;
        }
        std::ofstream(ready_path_) << "ready\n";
        ready_timer_->cancel();
    }

    void truth_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        const double t = rclcpp::Time(msg->header.stamp).seconds();
        if (t < 5.0) {              // the EKF is still starting
            pwm_count_ = desired_count_ = estimate_count_ = 0;
            first_t_ = t;
        } else {
            ++truth_count_;
            estimate_age_sum_ += t - rclcpp::Time(estimate_.header.stamp).seconds();
        }
        if (next_ == 0.0) std::ofstream(recording_path_) << "recording\n";
        if (t + 1e-9 >= next_) {
            while (next_ <= t + 1e-9) next_ += period_;
            const auto& p = msg->pose.pose.position;
            const auto& q = msg->pose.pose.orientation;
            const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            csv_ << t << ',' << p.x << ',' << p.y << ',' << yaw << ','
                 << msg->twist.twist.linear.x << ',' << msg->twist.twist.angular.z << ','
                 << estimate_.pose.pose.position.x << ',' << estimate_.pose.pose.position.y << ',' << scalar_;
            for (const auto& v : vectors_) csv_ << ',' << v.x << ',' << v.y;
            csv_ << ',' << pwm_.pwm_port << ',' << pwm_.pwm_starboard << '\n';
        }
        if (t >= next_look_) {
            next_look_ = t + 1.0;
            double earlier;
            if (std::ifstream(stop_path_) >> earlier && (stop_at_s_ <= 0.0 || earlier < stop_at_s_)) stop_at_s_ = earlier;
        }
        if (stop_at_s_ > 0.0 && t >= stop_at_s_) {
            csv_.close();
            const double span = t - first_t_;
            std::ofstream(timing_path_) << "{\"pwm_hz\": " << pwm_count_ / span
                                        << ", \"desired_hz\": " << desired_count_ / span
                                        << ", \"estimate_hz\": " << estimate_count_ / span
                                        << ", \"estimate_age_ms\": " << 1000.0 * estimate_age_sum_ / truth_count_ << "}\n";
            rclcpp::shutdown();
        }
    }
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimRecorder>());
    rclcpp::shutdown();
    return 0;
}
