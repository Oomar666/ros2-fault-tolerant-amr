// Always-on C++ Safety Supervisor, Velocity Limiter, and Lifecycle Verifier.
//
// Safety architecture principles:
// 1. This node is NOT lifecycle-managed so it stays continuously active even if
//    autonomy or mission lifecycle nodes crash or fail transitions.
// 2. Clamps /cmd_vel_nav -> /cmd_vel_safe according to /recovery/directive and
//    owns /e_stop_lock (priority 255 in twist_mux).
// 3. Implements an independent watchdog on /health/status: if health telemetry
//    times out, E-stop engages automatically.
// 4. Supervises lifecycle transitions of operational nodes (e.g. mission_manager)
//    using non-blocking async service calls, verifies transition outcomes, and
//    maintains safe E-stop latch if a lifecycle transition fails or times out.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces/msg/health_status.hpp"
#include "robot_interfaces/msg/recovery_directive.hpp"
#include "std_msgs/msg/bool.hpp"

using namespace std::chrono_literals;

class SafetySupervisorNode : public rclcpp::Node {
public:
  SafetySupervisorNode() : Node("safety_supervisor_node") {
    this->declare_parameter<double>("nominal_max_linear_vel", 0.50);
    this->declare_parameter<double>("nominal_max_angular_vel", 1.20);
    this->declare_parameter<double>("health_watchdog_timeout_sec", 2.5);
    this->declare_parameter<double>("lifecycle_timeout_sec", 3.0);
    this->declare_parameter<std::string>("supervised_lifecycle_node", "mission_manager_node");
    this->declare_parameter<bool>("enable_lifecycle_supervision", true);

    nominal_max_lin_ = this->get_parameter("nominal_max_linear_vel").as_double();
    nominal_max_ang_ = this->get_parameter("nominal_max_angular_vel").as_double();
    health_timeout_sec_ = this->get_parameter("health_watchdog_timeout_sec").as_double();
    lifecycle_timeout_sec_ = this->get_parameter("lifecycle_timeout_sec").as_double();
    supervised_node_ = this->get_parameter("supervised_lifecycle_node").as_string();
    supervise_lifecycle_ = this->get_parameter("enable_lifecycle_supervision").as_bool();

    current_max_lin_ = nominal_max_lin_;
    current_max_ang_ = nominal_max_ang_;

    pub_cmd_safe_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_safe", 10);
    pub_estop_ = this->create_publisher<std_msgs::msg::Bool>("/e_stop_lock", 10);
    pub_diag_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    sub_cmd_nav_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_nav", 10,
      std::bind(&SafetySupervisorNode::on_cmd_vel, this, std::placeholders::_1));
    sub_health_ = this->create_subscription<robot_interfaces::msg::HealthStatus>(
      "/health/status", 10,
      std::bind(&SafetySupervisorNode::on_health, this, std::placeholders::_1));
    sub_directive_ = this->create_subscription<robot_interfaces::msg::RecoveryDirective>(
      "/recovery/directive", 10,
      std::bind(&SafetySupervisorNode::on_directive, this, std::placeholders::_1));

    if (supervise_lifecycle_ && !supervised_node_.empty()) {
      change_state_cli_ = this->create_client<lifecycle_msgs::srv::ChangeState>(
        "/" + supervised_node_ + "/change_state");
      get_state_cli_ = this->create_client<lifecycle_msgs::srv::GetState>(
        "/" + supervised_node_ + "/get_state");
    }

    // 20 Hz safety enforcement & watchdog loop
    safety_timer_ = this->create_wall_timer(
      50ms, std::bind(&SafetySupervisorNode::safety_tick, this));
    // 1 Hz diagnostics & lifecycle verification loop
    diag_timer_ = this->create_wall_timer(
      1000ms, std::bind(&SafetySupervisorNode::diagnostics_tick, this));

    RCLCPP_INFO(
      this->get_logger(),
      "SafetySupervisorNode (C++) active | max_lin=%.2f m/s max_ang=%.2f rad/s supervised=%s",
      nominal_max_lin_, nominal_max_ang_, supervised_node_.c_str());
  }

private:
  double now_sec() {
    return static_cast<double>(this->get_clock()->now().nanoseconds()) * 1e-9;
  }

  void on_health(const robot_interfaces::msg::HealthStatus::SharedPtr msg) {
    last_health_sec_ = now_sec();
    health_seen_ = true;
    last_health_state_ = msg->operational_state;
    health_stop_recommended_ = msg->safety_stop_recommended;

    // Fail-safe fallback if recovery_manager has not yet published a directive
    if (!directive_seen_) {
      if (msg->operational_state == robot_interfaces::msg::HealthStatus::STATE_CRITICAL) {
        estop_engaged_ = true;
        allow_navigation_ = false;
        current_max_lin_ = 0.0;
        current_max_ang_ = 0.0;
      } else if (msg->operational_state == robot_interfaces::msg::HealthStatus::STATE_DEGRADED) {
        estop_engaged_ = false;
        allow_navigation_ = true;
        current_max_lin_ = nominal_max_lin_ * 0.5;
        current_max_ang_ = nominal_max_ang_ * 0.6;
      } else {
        estop_engaged_ = false;
        allow_navigation_ = true;
        current_max_lin_ = nominal_max_lin_;
        current_max_ang_ = nominal_max_ang_;
      }
    }
  }

  void on_directive(const robot_interfaces::msg::RecoveryDirective::SharedPtr msg) {
    directive_seen_ = true;
    last_directive_sec_ = now_sec();
    last_recovery_mode_ = msg->recovery_mode;
    last_policy_ = msg->active_policy;

    current_max_lin_ = std::clamp(
      static_cast<double>(msg->max_linear_vel), 0.0, nominal_max_lin_);
    current_max_ang_ = std::clamp(
      static_cast<double>(msg->max_angular_vel), 0.0, nominal_max_ang_);
    allow_navigation_ = msg->allow_navigation;

    const bool want_estop =
      msg->estop_engage ||
      msg->recovery_mode == robot_interfaces::msg::RecoveryDirective::MODE_SAFE_STOP ||
      msg->recovery_mode == robot_interfaces::msg::RecoveryDirective::MODE_MISSION_ABORT;

    if (want_estop && !estop_engaged_) {
      RCLCPP_WARN(
        this->get_logger(), "ENGAGING E-STOP LOCK | mode=%s policy=%s",
        msg->mode_name.c_str(), msg->active_policy.c_str());
    }
    estop_engaged_ = want_estop;

    // Trigger non-blocking lifecycle supervision when entering abort/safe-stop vs nominal
    if (supervise_lifecycle_ && change_state_cli_) {
      if (want_estop && desired_lifecycle_active_) {
        desired_lifecycle_active_ = false;
        request_lifecycle_transition(
          lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE, "DEACTIVATE");
      } else if (
        !want_estop &&
        msg->recovery_mode == robot_interfaces::msg::RecoveryDirective::MODE_NOMINAL &&
        !desired_lifecycle_active_)
      {
        desired_lifecycle_active_ = true;
        request_lifecycle_transition(
          lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE, "ACTIVATE");
      }
    }
  }

  void on_cmd_vel(const geometry_msgs::msg::Twist::SharedPtr msg) {
    geometry_msgs::msg::Twist out;
    const bool block = effective_estop() || !allow_navigation_;
    if (block) {
      out.linear.x = 0.0;
      out.linear.y = 0.0;
      out.angular.z = 0.0;
    } else {
      const double min_lin = -std::min(0.20, current_max_lin_);
      out.linear.x = std::clamp(msg->linear.x, min_lin, current_max_lin_);
      out.linear.y = 0.0;
      out.angular.z = std::clamp(msg->angular.z, -current_max_ang_, current_max_ang_);
    }
    pub_cmd_safe_->publish(out);
  }

  bool effective_estop() const {
    return estop_engaged_ || watchdog_tripped_ || lifecycle_fault_estop_;
  }

  void safety_tick() {
    const double t = now_sec();
    if (t <= 0.0) {
      return;
    }

    // Independent dead-man watchdog on health_monitor_node
    if (health_seen_ && (t - last_health_sec_) > health_timeout_sec_) {
      if (!watchdog_tripped_) {
        RCLCPP_ERROR(
          this->get_logger(),
          "HEALTH MONITOR WATCHDOG TIMEOUT (%.2fs) -> Engaging fail-safe E-stop!",
          t - last_health_sec_);
      }
      watchdog_tripped_ = true;
    } else {
      watchdog_tripped_ = false;
    }

    // Check pending lifecycle transition timeout
    if (transition_in_flight_ && (t - transition_start_sec_) > lifecycle_timeout_sec_) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Lifecycle transition '%s' on %s TIMED OUT (>%.1fs) -> Holding fail-safe E-stop!",
        pending_transition_label_.c_str(), supervised_node_.c_str(), lifecycle_timeout_sec_);
      transition_in_flight_ = false;
      last_transition_ok_ = false;
      last_transition_detail_ = "TIMEOUT on " + pending_transition_label_;
      if (!desired_lifecycle_active_) {
        lifecycle_fault_estop_ = true;
      }
    }

    // Continuously publish E-stop lock state to twist_mux
    std_msgs::msg::Bool lock_msg;
    lock_msg.data = effective_estop();
    pub_estop_->publish(lock_msg);

    if (lock_msg.data) {
      geometry_msgs::msg::Twist zero;
      pub_cmd_safe_->publish(zero);
    }
  }

  void request_lifecycle_transition(uint8_t transition_id, const std::string & label) {
    if (!change_state_cli_->service_is_ready()) {
      RCLCPP_WARN(
        this->get_logger(),
        "Supervised lifecycle service /%s/change_state unavailable for %s",
        supervised_node_.c_str(), label.c_str());
      last_transition_ok_ = false;
      last_transition_detail_ = "SERVICE_UNAVAILABLE for " + label;
      if (transition_id == lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE) {
        lifecycle_fault_estop_ = true;
      }
      return;
    }

    auto req = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
    req->transition.id = transition_id;
    transition_in_flight_ = true;
    transition_start_sec_ = now_sec();
    pending_transition_label_ = label;

    change_state_cli_->async_send_request(
      req,
      [this, label, transition_id](
        rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedFuture future)
      {
        transition_in_flight_ = false;
        try {
          const auto resp = future.get();
          if (resp->success) {
            RCLCPP_INFO(
              this->get_logger(), "Verified lifecycle transition %s succeeded on %s",
              label.c_str(), supervised_node_.c_str());
            last_transition_ok_ = true;
            last_transition_detail_ = "OK (" + label + ")";
            if (transition_id == lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE) {
              lifecycle_fault_estop_ = false;
            }
          } else {
            RCLCPP_ERROR(
              this->get_logger(),
              "Lifecycle transition %s FAILED on %s -> Retaining safety E-stop!",
              label.c_str(), supervised_node_.c_str());
            last_transition_ok_ = false;
            last_transition_detail_ = "REJECTED (" + label + ")";
            lifecycle_fault_estop_ = true;
          }
        } catch (const std::exception & ex) {
          RCLCPP_ERROR(
            this->get_logger(), "Exception during lifecycle transition %s: %s",
            label.c_str(), ex.what());
          last_transition_ok_ = false;
          last_transition_detail_ = std::string("EXCEPTION: ") + ex.what();
          lifecycle_fault_estop_ = true;
        }
      });
  }

  void diagnostics_tick() {
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = this->get_clock()->now();

    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "Safety Supervisor (C++)";
    st.hardware_id = "resilient_amr_v1";

    if (watchdog_tripped_ || lifecycle_fault_estop_) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      st.message = watchdog_tripped_
        ? "FAIL-SAFE E-STOP: health monitor watchdog timeout"
        : ("FAIL-SAFE E-STOP: lifecycle transition failure (" + last_transition_detail_ + ")");
    } else if (estop_engaged_) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      st.message = "E-STOP ENGAGED (" + last_policy_ + ")";
    } else if (current_max_lin_ < nominal_max_lin_ - 1e-3) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      st.message = "DEGRADED VELOCITY CLAMP ACTIVE";
    } else {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      st.message = "Nominal safety gating";
    }

    auto kv = [](const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue item;
      item.key = k;
      item.value = v;
      return item;
    };
    st.values.push_back(kv("estop_lock", effective_estop() ? "true" : "false"));
    st.values.push_back(kv("max_linear_vel", std::to_string(current_max_lin_)));
    st.values.push_back(kv("max_angular_vel", std::to_string(current_max_ang_)));
    st.values.push_back(kv("watchdog_tripped", watchdog_tripped_ ? "true" : "false"));
    st.values.push_back(kv("lifecycle_transition", last_transition_detail_));

    arr.status.push_back(st);
    pub_diag_->publish(arr);
  }

  // Parameters
  double nominal_max_lin_{0.50};
  double nominal_max_ang_{1.20};
  double health_timeout_sec_{2.5};
  double lifecycle_timeout_sec_{3.0};
  std::string supervised_node_{"mission_manager_node"};
  bool supervise_lifecycle_{true};

  // Runtime state
  bool health_seen_{false};
  double last_health_sec_{0.0};
  uint8_t last_health_state_{robot_interfaces::msg::HealthStatus::STATE_HEALTHY};
  bool health_stop_recommended_{false};

  bool directive_seen_{false};
  double last_directive_sec_{0.0};
  uint8_t last_recovery_mode_{robot_interfaces::msg::RecoveryDirective::MODE_NOMINAL};
  std::string last_policy_{"nominal"};

  double current_max_lin_{0.50};
  double current_max_ang_{1.20};
  bool allow_navigation_{true};
  bool estop_engaged_{false};
  bool watchdog_tripped_{false};

  // Lifecycle supervision state
  bool desired_lifecycle_active_{true};
  bool transition_in_flight_{false};
  double transition_start_sec_{0.0};
  std::string pending_transition_label_;
  bool last_transition_ok_{true};
  std::string last_transition_detail_{"OK (initial)"};
  bool lifecycle_fault_estop_{false};

  // ROS interfaces
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_safe_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_estop_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_diag_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_nav_;
  rclcpp::Subscription<robot_interfaces::msg::HealthStatus>::SharedPtr sub_health_;
  rclcpp::Subscription<robot_interfaces::msg::RecoveryDirective>::SharedPtr sub_directive_;
  rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedPtr change_state_cli_;
  rclcpp::Client<lifecycle_msgs::srv::GetState>::SharedPtr get_state_cli_;
  rclcpp::TimerBase::SharedPtr safety_timer_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetySupervisorNode>());
  rclcpp::shutdown();
  return 0;
}
