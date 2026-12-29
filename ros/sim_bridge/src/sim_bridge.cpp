#include "sim_bridge/sim_bridge.hpp"

#include <filesystem>
#include <fstream>

using std::placeholders::_1;

SimBridge::SimBridge() : Node("sim_bridge"),
    local_proj_(origin_lat_, origin_lon_, 0.0),
    own_rng_(static_cast<uint32_t>(seed_) * 10u + my_id_),
    common_rng_(static_cast<uint32_t>(seed_) * 10u),
    own_drift_x_(gps_own_drift_m_, gps_drift_tau_s_), own_drift_y_(gps_own_drift_m_, gps_drift_tau_s_),
    common_drift_x_(gps_common_drift_m_, gps_drift_tau_s_), common_drift_y_(gps_common_drift_m_, gps_drift_tau_s_),
    probe_schedule_(probe_period_s_),
    lora_tx_schedule_(lora_period_s_, my_id_ * lora_period_s_ / boat::ids::NUM_IDS),
    ground_station_schedule_(lora_ground_station_ ? lora_period_s_ : 0.0) {

    field_.x = this->declare_parameter("field_x", std::vector<double>{});
    field_.y = this->declare_parameter("field_y", std::vector<double>{});
    field_.amp = this->declare_parameter("field_amp", std::vector<double>{});
    field_.sigma = this->declare_parameter("field_sigma", std::vector<double>{});

    const auto latest = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    const auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    const auto gazebo = rclcpp::QoS(rclcpp::KeepLast(10));

    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu/data", latest);
    gps_fix_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("gps/fix", latest);
    gps_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>("gps/vel", latest);
    peer_table_pub_ = this->create_publisher<msgs::msg::PeerTable>("mcu/peer_table", latest);
    command_frame_pub_ = this->create_publisher<msgs::msg::CommandFrame>("mcu/command_frame", rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    raw_scalar_pub_ = this->create_publisher<std_msgs::msg::Float64>("raw_scalar", latest);

    thrust_port_pub_ = this->create_publisher<std_msgs::msg::Float64>("sim/thrust_port", gazebo);
    thrust_starboard_pub_ = this->create_publisher<std_msgs::msg::Float64>("sim/thrust_starboard", gazebo);
    lora_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("/lora", gazebo);
    clock_pub_ = this->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());

    motor_pwm_sub_ = this->create_subscription<msgs::msg::MotorPwm>("cmd/motor_pwm", latest, std::bind(&SimBridge::motor_pwm_callback, this, _1));
    // mode_manager says "open the gate" in a single message, and 0.1 s later it says "no" again. On a busy PC both can
    // arrive before we look, so keep more than the last one.
    config_sub_ = this->create_subscription<msgs::msg::Config>("config", rclcpp::QoS(rclcpp::KeepLast(100)).transient_local().reliable(),
        std::bind(&SimBridge::config_callback, this, _1));
    mode_sub_ = this->create_subscription<msgs::msg::Mode>("mode", latched, [this](const msgs::msg::Mode::SharedPtr msg) {
        in_mode_ = msg->armed == static_cast<uint8_t>(boat::mode::ArmedState::ARMED) && msg->mode == static_cast<uint8_t>(start_mode());
    });
    filtered_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>("gps/filtered", latest,
        [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) { self_entry_ = *msg; });
    lora_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>("/lora", gazebo, std::bind(&SimBridge::lora_callback, this, _1));
    truth_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("sim/truth", gazebo, std::bind(&SimBridge::truth_callback, this, _1));
}

// The one loop of this node: called every time Gazebo reports where the boat really is.
void SimBridge::truth_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    // Gazebo gets the speed from the change in position, and the first few reports see a jump from (0, 0).
    if (++truth_count_ <= 5) return;

    const auto& q = msg->pose.pose.orientation;
    truth_.t = rclcpp::Time(msg->header.stamp).seconds();
    truth_.x = msg->pose.pose.position.x;
    truth_.y = msg->pose.pose.position.y;
    truth_.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double c = std::cos(truth_.yaw), s = std::sin(truth_.yaw);
    truth_.v_east = c * msg->twist.twist.linear.x - s * msg->twist.twist.linear.y;
    truth_.v_north = s * msg->twist.twist.linear.x + c * msg->twist.twist.linear.y;
    truth_.w = msg->twist.twist.angular.z;

    rosgraph_msgs::msg::Clock clock_msg;
    clock_msg.clock = msg->header.stamp;
    clock_pub_->publish(clock_msg);

    const double t = truth_.t;
    check_links();
    gps_past_.push_back(truth_);
    while (gps_past_.size() > 1 && gps_past_[1].t <= t - gps_delay_s_ + 1e-9) gps_past_.pop_front();

    if (imu_schedule_.due(t)) publish_imu();
    if (gps_schedule_.due(t)) publish_gps();
    if (probe_schedule_.due(t)) publish_probe();
    if (lora_tx_schedule_.due(t)) lora_transmit();
    lora_receive();
    // Like the person at the ground station: press again until the boat has really started.
    if (t >= arm_at_s_ && !running() && start_schedule_.due(t)) send_start_commands();
    if (started_at_ >= 0.0) send_replay_commands();
}

// ---- links to Gazebo --------------------------------------------------------

// run_one.py waits for this file, and gives up on the run as soon as it names a problem.
void SimBridge::check_links() {
    if (links_.pushing()) {
        const auto thrust = links_.step(truth_.t, truth_.w);
        std_msgs::msg::Float64 port, starboard;
        port.data = thrust.port;
        starboard.data = thrust.starboard;
        thrust_port_pub_->publish(port);
        thrust_starboard_pub_->publish(starboard);
    }
    std::string problem = links_.problem(truth_.t);
    if (started_at_ >= 0.0 && !running() && truth_.t > started_at_ + 5.0) problem = "it does not take the start command";
    const std::string report = !problem.empty() ? "boat" + std::to_string(my_id_) + ": " + problem : links_.passed() ? "ok" : "";
    if (report == links_report_) return;
    links_report_ = report;
    const std::string path = out_dir_ + "/links_" + std::to_string(my_id_);
    std::ofstream(path + ".part") << report;
    std::filesystem::rename(path + ".part", path);      // so that nobody reads half a line
}

// ---- sensors ----------------------------------------------------------------

void SimBridge::publish_imu() {
    measured_yaw_ = truth_.yaw + yaw_offset_rad_ + sim_bridge::white(yaw_white_rad_, own_rng_);

    sensor_msgs::msg::Imu msg;
    msg.header.stamp = stamp();
    msg.header.frame_id = "base_link";
    msg.orientation.w = std::cos(measured_yaw_ / 2.0);
    msg.orientation.z = std::sin(measured_yaw_ / 2.0);
    msg.angular_velocity.z = truth_.w + sim_bridge::white(gyro_white_, own_rng_);

    // same covariances as mcu_bridge
    msg.orientation_covariance[0] = msg.orientation_covariance[4] = msg.orientation_covariance[8] = 0.0076;
    msg.angular_velocity_covariance[0] = msg.angular_velocity_covariance[4] = msg.angular_velocity_covariance[8] = 1e-4;
    msg.linear_acceleration_covariance[0] = -1;
    imu_pub_->publish(msg);
}

void SimBridge::publish_gps() {
    constexpr double DT = 0.2;
    const Truth& seen = gps_past_.front();
    const double x = seen.x + own_drift_x_.step(DT, own_rng_) + common_drift_x_.step(DT, common_rng_) + sim_bridge::white(gps_white_m_, own_rng_);
    const double y = seen.y + own_drift_y_.step(DT, own_rng_) + common_drift_y_.step(DT, common_rng_) + sim_bridge::white(gps_white_m_, own_rng_);

    double lat, lon, h;
    local_proj_.Reverse(x, y, 0.0, lat, lon, h);

    sensor_msgs::msg::NavSatFix fix_msg;
    fix_msg.header.stamp = stamp();
    fix_msg.header.frame_id = "base_link";
    fix_msg.latitude = boat::units::e7_to_deg(boat::units::deg_to_e7(lat));   // the wire carries 1e-7 deg
    fix_msg.longitude = boat::units::e7_to_deg(boat::units::deg_to_e7(lon));
    fix_msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    fix_msg.status.service = 1; // GPS

    // same covariances as mcu_bridge
    constexpr double UERE_M = 4.0;
    const double var = gps_hdop_ * UERE_M * gps_hdop_ * UERE_M;
    fix_msg.position_covariance = {var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, 4.0 * var};
    fix_msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_APPROXIMATED;
    gps_fix_pub_->publish(fix_msg);

    const double v_east = seen.v_east + sim_bridge::white(gps_vel_white_, own_rng_);
    const double v_north = seen.v_north + sim_bridge::white(gps_vel_white_, own_rng_);
    const double cy = std::cos(measured_yaw_), sy = std::sin(measured_yaw_);

    geometry_msgs::msg::TwistWithCovarianceStamped vel_msg;
    vel_msg.header.stamp = stamp();
    vel_msg.header.frame_id = "base_link";
    vel_msg.twist.twist.linear.x = cy * v_east + sy * v_north;
    vel_msg.twist.twist.linear.y = -sy * v_east + cy * v_north;
    vel_msg.twist.covariance[0] = 0.04;
    vel_msg.twist.covariance[7] = 0.04;
    gps_vel_pub_->publish(vel_msg);
}

// A probe reads the water where the boat really is, not where the EKF thinks it is.
void SimBridge::publish_probe() {
    std_msgs::msg::Float64 msg;
    msg.data = field_.at(truth_.x, truth_.y);
    raw_scalar_pub_->publish(msg);
}

// ---- motors -----------------------------------------------------------------

void SimBridge::motor_pwm_callback(const msgs::msg::MotorPwm::SharedPtr msg) {
    if (links_.pushing()) return;
    std_msgs::msg::Float64 port, starboard;
    port.data = pwm_to_thrust(msg->pwm_port, port_gain_);
    starboard.data = pwm_to_thrust(msg->pwm_starboard, starboard_gain_);
    thrust_port_pub_->publish(port);
    thrust_starboard_pub_->publish(starboard);
}

double SimBridge::pwm_to_thrust(uint16_t pwm, double gain) const {
    if (gate_state_ != boat::mode::GateState::ENABLED) return 0.0;
    const double half_range = boat::esc::PWM_MAX_US - boat::esc::PWM_NEUTRAL_US;
    const double u = std::clamp((static_cast<double>(pwm) - boat::esc::PWM_NEUTRAL_US) / half_range, -1.0, 1.0);
    if (std::abs(u) <= deadband_) return 0.0;
    const double strength = std::pow((std::abs(u) - deadband_) / (1.0 - deadband_), power_);
    return gain * max_thrust_n_ * (u > 0.0 ? strength : -reverse_ * strength);
}

// Same rule as update_gate_state() in the firmware: the gate opens on a 0 -> 1 change.
void SimBridge::config_callback(const msgs::msg::Config::SharedPtr msg) {
    const auto enable = static_cast<boat::mode::GateState>(msg->gate_enable);
    if (last_gate_enable_ == boat::mode::GateState::TRIPPED && enable == boat::mode::GateState::ENABLED) {
        gate_state_ = boat::mode::GateState::ENABLED;
    }
    last_gate_enable_ = enable;
}

// ---- ground station ---------------------------------------------------------

template <class T>
void SimBridge::send_command(T command) {
    wirelink::Frame frame;
    if (!wirelink::codec::pack(command, frame)) return;
    msgs::msg::CommandFrame msg;
    msg.header.stamp = stamp();
    msg.type = frame.type;
    msg.payload.assign(frame.payload.data.begin(), frame.payload.data.begin() + frame.len);
    command_frame_pub_->publish(msg);
}

void SimBridge::send_start_commands() {
    wirelink::msg::lora::Reenable reenable;
    reenable.rx_id = my_id_;
    send_command(reenable);

    wirelink::msg::lora::SetMode set_mode;
    set_mode.rx_id = my_id_;
    set_mode.mode = static_cast<uint8_t>(start_mode());
    set_mode.armed = static_cast<uint8_t>(boat::mode::ArmedState::ARMED);
    send_command(set_mode);
    if (started_at_ < 0.0) started_at_ = truth_.t;
}

// The stick movements of a recorded drive. mode_manager holds the last one until the next arrives.
void SimBridge::send_replay_commands() {
    for (; replay_next_ < replay_t_.size() && arm_at_s_ + replay_t_[replay_next_] <= truth_.t; ++replay_next_) {
        wirelink::msg::lora::Command command;
        command.rx_id = my_id_;
        command.lin_vel = static_cast<int16_t>(std::lround(replay_lin_[replay_next_] * 1000.0));
        command.ang_vel = static_cast<int16_t>(std::lround(replay_ang_[replay_next_] * 1000.0));
        send_command(command);
    }
}

// ---- LoRa -------------------------------------------------------------------
// Not the radio itself, only what the boats can notice: how often a position arrives,
// how late it is, and how many are lost. "/lora" in Gazebo stands for the air.

void SimBridge::lora_transmit() {
    if (!self_entry_) return;
    sensor_msgs::msg::NavSatFix msg;
    msg.header.stamp = stamp();
    msg.header.frame_id = std::to_string(my_id_);
    msg.latitude = boat::units::e7_to_deg(static_cast<int32_t>(self_entry_->latitude * 1e7));
    msg.longitude = boat::units::e7_to_deg(static_cast<int32_t>(self_entry_->longitude * 1e7));
    lora_pub_->publish(msg);
}

void SimBridge::lora_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
    const int from = std::atoi(msg->header.frame_id.c_str());
    if (from == my_id_ || !boat::ids::is_valid_boat_id(from)) return;
    links_.heard(static_cast<uint8_t>(from), truth_.t);
    if (std::uniform_real_distribution<double>(0.0, 1.0)(own_rng_) < lora_loss_) return;

    msgs::msg::Peer peer;
    peer.lat = msg->latitude;
    peer.lon = msg->longitude;
    in_flight_.push_back({truth_.t + lora_delay_s_, static_cast<uint8_t>(from), peer});
    lora_receive();
}

// The firmware sends the whole table to the Pi after every packet it hears, the ground station's included.
void SimBridge::lora_receive() {
    if (ground_station_schedule_.due(truth_.t)
        && std::uniform_real_distribution<double>(0.0, 1.0)(own_rng_) >= lora_loss_) {
        in_flight_.push_back({truth_.t + lora_delay_s_, 0, std::nullopt});
    }
    while (!in_flight_.empty() && in_flight_.front().arrives_at <= truth_.t + 1e-9) {
        if (in_flight_.front().peer) peer_map_[in_flight_.front().from] = in_flight_.front().peer;
        in_flight_.pop_front();
        publish_peer_table();
    }
}

void SimBridge::publish_peer_table() {
    msgs::msg::PeerTable msg;
    msg.header.stamp = stamp();
    for (const auto& peer : peer_map_) {
        if (peer) msg.peers.push_back(*peer);
    }
    peer_table_pub_->publish(msg);
}

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SimBridge>());
    rclcpp::shutdown();
    return 0;
}
