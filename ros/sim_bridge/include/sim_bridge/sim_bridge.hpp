#pragma once

#include "rclcpp/rclcpp.hpp"
#include <GeographicLib/LocalCartesian.hpp>
#include <boat_defs/boat_defs.h>
#include <wirelink/wirelink.h>

#include "sim_bridge/gaussian_field.hpp"
#include "sim_bridge/link_check.hpp"
#include "sim_bridge/noise.hpp"

#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "msgs/msg/command_frame.hpp"
#include "msgs/msg/config.hpp"
#include "msgs/msg/mode.hpp"
#include "msgs/msg/motor_pwm.hpp"
#include "msgs/msg/peer_table.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/float64.hpp"

#include <array>
#include <deque>
#include <optional>
#include <random>
#include <string>
#include <vector>

// Takes the place of mcu_bridge + the ESP32 + the sensors.
//
//   Gazebo -> sim/truth ------> [ sensors with their errors ] --> imu/data, gps/fix, gps/vel, raw_scalar
//   cmd/motor_pwm ------------> [ gate, ESC, thrusters ] -------> sim/thrust_port, sim/thrust_starboard -> Gazebo
//   gps/filtered -> /lora ----> [ slots, loss, delay ] ---------> mcu/peer_table
//
// There are no timers here. Everything is driven by sim/truth, the way the Pi is driven by the ESP32.
class SimBridge : public rclcpp::Node {
public:
    SimBridge();

private:
    // ---- settings (config/default.yaml explains each one) ----
    const uint8_t my_id_ = this->declare_parameter("my_id", 1);
    const int seed_ = this->declare_parameter("seed", 1);
    const double arm_at_s_ = this->declare_parameter("arm_at_s", 10.0);

    const double origin_lat_ = this->declare_parameter("origin_lat", 43.194761);
    const double origin_lon_ = this->declare_parameter("origin_lon", -71.578504);

    const double max_thrust_n_ = this->declare_parameter("thruster.max_n", 19.6);
    const double deadband_ = this->declare_parameter("thruster.deadband", 0.0);
    const double power_ = this->declare_parameter("thruster.power", 1.0);
    const double reverse_ = this->declare_parameter("thruster.reverse", 1.0);
    const double port_gain_ = this->declare_parameter("thruster.port_gain", 1.0);
    const double starboard_gain_ = this->declare_parameter("thruster.starboard_gain", 1.0);

    const double yaw_white_rad_ = this->declare_parameter("imu.yaw_white_deg", 0.0) * M_PI / 180.0;
    const double yaw_offset_rad_ = this->declare_parameter("imu.yaw_offset_deg", 0.0) * M_PI / 180.0;
    const double gyro_white_ = this->declare_parameter("imu.gyro_white_radps", 0.0);

    const double gps_delay_s_ = this->declare_parameter("gps.delay_s", 0.0);
    const double gps_white_m_ = this->declare_parameter("gps.white_m", 0.0);
    const double gps_vel_white_ = this->declare_parameter("gps.vel_white_mps", 0.0);
    const double gps_hdop_ = this->declare_parameter("gps.hdop", 1.0);
    const double gps_drift_tau_s_ = this->declare_parameter("gps.drift_tau_s", 60.0);
    const double gps_own_drift_m_ = this->declare_parameter("gps.own_drift_m", 0.0);
    const double gps_common_drift_m_ = this->declare_parameter("gps.common_drift_m", 0.0);

    const double lora_period_s_ = this->declare_parameter("lora.period_s", 0.1);
    const double lora_delay_s_ = this->declare_parameter("lora.delay_s", 0.0);
    const double lora_loss_ = this->declare_parameter("lora.loss", 0.0);
    const bool lora_ground_station_ = this->declare_parameter("lora.ground_station", true);

    const double probe_period_s_ = this->declare_parameter("probe.period_s", 0.0);
    sim_bridge::GaussianField field_;

    // A recorded manual drive, played back through mode_manager instead of starting the autonomy.
    const std::vector<double> replay_t_ = this->declare_parameter("replay.t", std::vector<double>{});
    const std::vector<double> replay_lin_ = this->declare_parameter("replay.lin", std::vector<double>{});
    const std::vector<double> replay_ang_ = this->declare_parameter("replay.ang", std::vector<double>{});

    const std::string out_dir_ = this->declare_parameter("out_dir", std::string("."));
    sim_bridge::LinkCheck links_{my_id_, this->declare_parameter("links.push_turns_radps", 0.0), lora_period_s_};
    std::string links_report_;

    // ---- state ----
    struct Truth { double t = 0.0, x = 0.0, y = 0.0, yaw = 0.0, v_east = 0.0, v_north = 0.0, w = 0.0; };
    Truth truth_;
    double measured_yaw_ = 0.0;
    int truth_count_ = 0;
    double started_at_ = -1.0;          // when the start commands were sent first, or -1
    bool in_mode_ = false;              // mode_manager has taken the start command
    size_t replay_next_ = 0;

    GeographicLib::LocalCartesian local_proj_;

    std::mt19937 own_rng_;      // different on every boat
    std::mt19937 common_rng_;   // the same on every boat: the part of the GPS error they share
    sim_bridge::Drift own_drift_x_, own_drift_y_, common_drift_x_, common_drift_y_;
    std::deque<Truth> gps_past_;    // the GPS answers a little late, so remember where the boat was

    boat::mode::GateState gate_state_ = boat::mode::GateState::TRIPPED;
    boat::mode::GateState last_gate_enable_ = boat::mode::GateState::ENABLED;

    sim_bridge::Schedule imu_schedule_{0.02};      // 50 Hz, imu_every in the firmware
    sim_bridge::Schedule gps_schedule_{0.2};       // 5 Hz, gps_every in the firmware
    sim_bridge::Schedule probe_schedule_;
    sim_bridge::Schedule lora_tx_schedule_;
    sim_bridge::Schedule ground_station_schedule_;
    sim_bridge::Schedule start_schedule_{0.5};

    std::optional<sensor_msgs::msg::NavSatFix> self_entry_;
    struct InFlight { double arrives_at; uint8_t from; std::optional<msgs::msg::Peer> peer; };   // no peer: the ground station
    std::deque<InFlight> in_flight_;
    std::array<std::optional<msgs::msg::Peer>, boat::ids::NUM_IDS> peer_map_;

    // ---- from Gazebo and from the boat's own nodes ----
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr truth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr lora_sub_;
    rclcpp::Subscription<msgs::msg::MotorPwm>::SharedPtr motor_pwm_sub_;
    rclcpp::Subscription<msgs::msg::Config>::SharedPtr config_sub_;
    rclcpp::Subscription<msgs::msg::Mode>::SharedPtr mode_sub_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr filtered_sub_;

    // ---- same topics as mcu_bridge ----
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_fix_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr gps_vel_pub_;
    rclcpp::Publisher<msgs::msg::PeerTable>::SharedPtr peer_table_pub_;
    rclcpp::Publisher<msgs::msg::CommandFrame>::SharedPtr command_frame_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr raw_scalar_pub_;

    // ---- to Gazebo ----
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr thrust_port_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr thrust_starboard_pub_;
    rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr lora_pub_;
    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;

    void truth_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void motor_pwm_callback(const msgs::msg::MotorPwm::SharedPtr msg);
    void config_callback(const msgs::msg::Config::SharedPtr msg);
    void lora_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg);

    void check_links();
    void publish_imu();
    void publish_gps();
    void publish_probe();
    void publish_peer_table();

    void lora_transmit();
    void lora_receive();

    bool running() const { return in_mode_ && gate_state_ == boat::mode::GateState::ENABLED; }
    boat::mode::Mode start_mode() const { return replay_t_.empty() ? boat::mode::Mode::AUTONOMOUS : boat::mode::Mode::MANUAL; }
    void send_start_commands();
    void send_replay_commands();
    template <class T> void send_command(T command);

    double pwm_to_thrust(uint16_t pwm, double gain) const;
    rclcpp::Time stamp() const { return rclcpp::Time(static_cast<int64_t>(truth_.t * 1e9), RCL_ROS_TIME); }
};
