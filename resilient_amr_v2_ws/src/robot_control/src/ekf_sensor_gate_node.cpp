// Adaptive C++17 EKF Sensor Fusion Gate Node (v2).
//
// Sits between the monitored sensor bus (/sensors/odom, /sensors/imu) and
// robot_localization ekf_node (/ekf_in/odom, /ekf_in/imu).
// Dynamically inflates covariance or gates out corrupted sensor sources based
// on /health/status so wheel slip, encoder spikes, or IMU failures do not
// corrupt the fused odom -> base_footprint state estimate.

#include <chrono>
#include <memory>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/health_status.hpp"
#include "robot_interfaces/msg/sensor_health.hpp"
#include "sensor_msgs/msg/imu.hpp"

using namespace std::chrono_literals;

class EkfSensorGateNode : public rclcpp::Node {
public:
  EkfSensorGateNode() : Node("ekf_sensor_gate_node") {
    this->declare_parameter<double>("slip_odom_lin_cov_scale", 40.0);
    this->declare_parameter<double>("slip_odom_yaw_cov_scale", 200.0);
    this->declare_parameter<double>("noisy_imu_yaw_cov", 10.0);

    slip_lin_scale_ = this->get_parameter("slip_odom_lin_cov_scale").as_double();
    slip_yaw_scale_ = this->get_parameter("slip_odom_yaw_cov_scale").as_double();
    noisy_imu_cov_ = this->get_parameter("noisy_imu_yaw_cov").as_double();

    pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/ekf_in/odom", 10);
    pub_imu_ = this->create_publisher<sensor_msgs::msg::Imu>("/ekf_in/imu", 10);
    pub_diag_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/sensors/odom", rclcpp::SensorDataQoS(),
      std::bind(&EkfSensorGateNode::on_odom, this, std::placeholders::_1));
    sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/sensors/imu", rclcpp::SensorDataQoS(),
      std::bind(&EkfSensorGateNode::on_imu, this, std::placeholders::_1));
    sub_health_ = this->create_subscription<robot_interfaces::msg::HealthStatus>(
      "/health/status", 10,
      std::bind(&EkfSensorGateNode::on_health, this, std::placeholders::_1));

    diag_timer_ = rclcpp::create_timer(
      this, this->get_clock(), 1000ms,
      std::bind(&EkfSensorGateNode::publish_diagnostics, this));

    RCLCPP_INFO(this->get_logger(), "EkfSensorGateNode (C++ v2) ready");
  }

private:
  void on_health(const robot_interfaces::msg::HealthStatus::SharedPtr msg) {
    for (const auto & s : msg->subsystems) {
      if (s.name == "wheel_odom") {
        odom_cond_ = s.condition;
      } else if (s.name == "imu") {
        imu_cond_ = s.condition;
      }
    }
  }

  void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg) {
    using SH = robot_interfaces::msg::SensorHealth;
    if (odom_cond_ == SH::CONDITION_INVALID || odom_cond_ == SH::CONDITION_STALE) {
      // Clamp corrupted encoder spikes to zero velocity with elevated covariance
      // rather than starving EKF completely (prevents TF jump / AMCL divergence).
      auto out = *msg;
      out.header.stamp = this->get_clock()->now();
      out.twist.twist.linear.x = 0.0;
      out.twist.twist.linear.y = 0.0;
      out.twist.twist.angular.z = 0.0;
      out.twist.covariance[0] = 2.0;
      out.twist.covariance[7] = 2.0;
      out.twist.covariance[35] = 4.0;
      odom_mode_ = "CLAMPED_ZERO_SAFE";
      ++odom_gated_count_;
      pub_odom_->publish(out);
      return;
    }

    if (odom_cond_ == SH::CONDITION_PLAUSIBLE_UNRELIABLE) {
      auto out = *msg;
      out.twist.covariance[0] = std::max(out.twist.covariance[0], 0.01) * slip_lin_scale_;
      out.twist.covariance[7] = std::max(out.twist.covariance[7], 0.01) * slip_lin_scale_;
      out.twist.covariance[35] = std::max(out.twist.covariance[35], 0.02) * slip_yaw_scale_;
      odom_mode_ = "COV_INFLATED_SLIP";
      pub_odom_->publish(out);
      return;
    }

    odom_mode_ = "PASSTHROUGH";
    pub_odom_->publish(*msg);
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    using SH = robot_interfaces::msg::SensorHealth;
    if (
      imu_cond_ == SH::CONDITION_INVALID ||
      imu_cond_ == SH::CONDITION_STALE ||
      imu_cond_ == SH::CONDITION_STOPPED)
    {
      imu_mode_ = "GATED_OFF";
      ++imu_gated_count_;
      return;
    }

    if (imu_cond_ == SH::CONDITION_PLAUSIBLE_UNRELIABLE) {
      auto out = *msg;
      out.angular_velocity_covariance[8] = std::max(
        out.angular_velocity_covariance[8], noisy_imu_cov_);
      imu_mode_ = "COV_INFLATED_NOISY";
      pub_imu_->publish(out);
      return;
    }

    imu_mode_ = "PASSTHROUGH";
    pub_imu_->publish(*msg);
  }

  void publish_diagnostics() {
    const auto now = this->get_clock()->now();
    if (now.nanoseconds() == 0) {
      return;
    }

    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now;

    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "EKF Sensor Fusion Gate (C++)";
    st.hardware_id = "resilient_amr_v2";
    const bool degraded = (odom_mode_ != "PASSTHROUGH" || imu_mode_ != "PASSTHROUGH");
    st.level = degraded
      ? diagnostic_msgs::msg::DiagnosticStatus::WARN
      : diagnostic_msgs::msg::DiagnosticStatus::OK;
    st.message = "odom=" + odom_mode_ + ", imu=" + imu_mode_;

    auto kv = [](const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = k;
      item.value = v;
      return item;
    };
    st.values.push_back(kv("odom_gate_mode", odom_mode_));
    st.values.push_back(kv("imu_gate_mode", imu_mode_));
    st.values.push_back(kv("odom_gated_msgs", std::to_string(odom_gated_count_)));
    st.values.push_back(kv("imu_gated_msgs", std::to_string(imu_gated_count_)));

    arr.status.push_back(st);
    pub_diag_->publish(arr);
  }

  double slip_lin_scale_{40.0};
  double slip_yaw_scale_{200.0};
  double noisy_imu_cov_{10.0};

  uint8_t odom_cond_{robot_interfaces::msg::SensorHealth::CONDITION_OK};
  uint8_t imu_cond_{robot_interfaces::msg::SensorHealth::CONDITION_OK};
  std::string odom_mode_{"PASSTHROUGH"};
  std::string imu_mode_{"PASSTHROUGH"};
  uint64_t odom_gated_count_{0};
  uint64_t imu_gated_count_{0};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_imu_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_diag_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<robot_interfaces::msg::HealthStatus>::SharedPtr sub_health_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EkfSensorGateNode>());
  rclcpp::shutdown();
  return 0;
}
