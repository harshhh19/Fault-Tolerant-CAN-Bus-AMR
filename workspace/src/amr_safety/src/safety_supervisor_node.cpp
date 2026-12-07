#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

namespace amr_safety
{

class SafetySupervisorNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit SafetySupervisorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp_lifecycle::LifecycleNode("amr_safety_supervisor", options)
  {
    declare_parameter<bool>("use_sim", true);
    declare_parameter<double>("lidar_timeout_sec", 0.5);
    declare_parameter<double>("odom_timeout_sec", 0.5);
    declare_parameter<double>("can_diag_timeout_sec", 1.0);
    declare_parameter<double>("max_odom_cov_xx", 0.5);
    declare_parameter<double>("wheel_slip_vel_diff_thresh", 0.35);
    declare_parameter<double>("startup_grace_sec", 5.0);
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    use_sim_ = get_parameter("use_sim").as_bool();
    lidar_timeout_sec_ = get_parameter("lidar_timeout_sec").as_double();
    odom_timeout_sec_ = get_parameter("odom_timeout_sec").as_double();
    can_diag_timeout_sec_ = get_parameter("can_diag_timeout_sec").as_double();
    max_odom_cov_xx_ = get_parameter("max_odom_cov_xx").as_double();
    slip_thresh_ = get_parameter("wheel_slip_vel_diff_thresh").as_double();
    startup_grace_sec_ = get_parameter("startup_grace_sec").as_double();

    estop_pub_ = create_publisher<std_msgs::msg::Bool>("/safety/estop", 10);
    cmd_safety_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel_safety", 10);
    cmd_idle_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel_idle", 10);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::LaserScan::SharedPtr) {
        last_scan_time_ = now();
        scan_seen_ = true;
      });

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/filtered", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        last_odom_time_ = now();
        odom_seen_ = true;
        // odom-frame EKF fuses velocities, so pose covariance grows unboundedly over time;
        // monitor twist linear.x variance instead to detect filter/sensor divergence.
        last_odom_cov_xx_ = msg->twist.covariance[0];
      });

    wheel_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/diff_drive_controller/odom", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        last_wheel_wz_ = msg->twist.twist.angular.z;
        wheel_odom_seen_ = true;
      });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
        last_imu_wz_ = msg->angular_velocity.z;
        imu_seen_ = true;
      });

    diag_sub_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10,
      [this](const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
        for (const auto & st : msg->status) {
          if (st.name.find("amr_hardware") != std::string::npos) {
            last_can_diag_time_ = now();
            can_diag_seen_ = true;
            can_diag_error_ = (st.level >= diagnostic_msgs::msg::DiagnosticStatus::ERROR);
            can_diag_msg_ = st.message;
          }
        }
      });

    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/safety/reset",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        fault_latched_ = false;
        fault_reason_.clear();
        slip_consec_count_ = 0;
        res->success = true;
        res->message = "Safety fault latch cleared.";
        RCLCPP_INFO(get_logger(), "Safety fault latch cleared by /safety/reset");
      });

    RCLCPP_INFO(get_logger(), "Configured SafetySupervisorNode (use_sim=%s)",
      use_sim_ ? "true" : "false");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    estop_pub_->on_activate();
    cmd_safety_pub_->on_activate();
    cmd_idle_pub_->on_activate();
    diag_pub_->on_activate();

    activate_time_ = now();
    last_scan_time_ = activate_time_;
    last_odom_time_ = activate_time_;
    last_can_diag_time_ = activate_time_;

    timer_ = create_wall_timer(100ms, std::bind(&SafetySupervisorNode::evaluate_health, this));
    RCLCPP_INFO(get_logger(), "Activated SafetySupervisorNode");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    timer_.reset();
    estop_pub_->on_deactivate();
    cmd_safety_pub_->on_deactivate();
    cmd_idle_pub_->on_deactivate();
    diag_pub_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

private:
  void latch_fault(const std::string & reason)
  {
    if (!fault_latched_) {
      fault_latched_ = true;
      fault_reason_ = reason;
      RCLCPP_ERROR(get_logger(), "SAFETY FAULT LATCHED: %s -> Engaging E-STOP!", reason.c_str());
    }
  }

  void evaluate_health()
  {
    const rclcpp::Time t = now();
    const double since_start = (t - activate_time_).seconds();
    const bool past_grace = since_start > startup_grace_sec_;

    // 1. LiDAR timeout check (active once seen, or after grace in sim)
    if ((scan_seen_ || (use_sim_ && past_grace)) &&
      (t - last_scan_time_).seconds() > lidar_timeout_sec_)
    {
      latch_fault("LiDAR /scan timeout (> " + std::to_string(lidar_timeout_sec_) + " s)");
    }

    // 2. EKF Odometry timeout & twist covariance divergence check
    if ((odom_seen_ || past_grace) && (t - last_odom_time_).seconds() > odom_timeout_sec_) {
      latch_fault("EKF /odometry/filtered timeout");
    } else if (odom_seen_ &&
      (!std::isfinite(last_odom_cov_xx_) || last_odom_cov_xx_ > max_odom_cov_xx_))
    {
      latch_fault("EKF twist covariance exceeded threshold");
    }

    // 3. Wheel slip detection: compare wheel odom yaw-rate vs IMU yaw-rate
    if (wheel_odom_seen_ && imu_seen_) {
      const double yaw_rate_diff = std::abs(last_wheel_wz_ - last_imu_wz_);
      if (yaw_rate_diff > slip_thresh_) {
        slip_consec_count_++;
        if (slip_consec_count_ >= 4) {  // > 400 ms sustained slip
          latch_fault("Wheel slip detected (|odom_wz - imu_wz| = " +
            std::to_string(yaw_rate_diff) + " rad/s)");
        }
      } else {
        slip_consec_count_ = 0;
      }
    }

    // 4. CAN Bus diagnostics check (real / vcan0 hardware mode)
    if (!use_sim_) {
      if (can_diag_seen_ && can_diag_error_) {
        latch_fault("CAN bus fault: " + can_diag_msg_);
      } else if (past_grace && (t - last_can_diag_time_).seconds() > can_diag_timeout_sec_) {
        latch_fault("CAN diagnostics heartbeat lost");
      }
    }

    // Publish E-STOP lock & zero velocity if fault latched
    std_msgs::msg::Bool estop_msg;
    estop_msg.data = fault_latched_;
    estop_pub_->publish(estop_msg);

    geometry_msgs::msg::TwistStamped zero_twist;
    zero_twist.header.stamp = t;
    zero_twist.header.frame_id = "base_footprint";
    if (fault_latched_) {
      cmd_safety_pub_->publish(zero_twist);
    } else {
      // 10 Hz lowest-priority keepalive so diff_drive_controller never sees stale stamps when idle
      cmd_idle_pub_->publish(zero_twist);
    }

    // Publish supervisor diagnostics
    diagnostic_msgs::msg::DiagnosticArray diag_arr;
    diag_arr.header.stamp = t;
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "amr_safety: Supervisor";
    st.hardware_id = "amr_supervisor";
    if (fault_latched_) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      st.message = fault_reason_;
    } else {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      st.message = "Nominal (all sensors & bus healthy)";
    }
    diag_arr.status.push_back(st);
    diag_pub_->publish(diag_arr);
  }

  bool use_sim_{true};
  double lidar_timeout_sec_{0.5};
  double odom_timeout_sec_{0.5};
  double can_diag_timeout_sec_{1.0};
  double max_odom_cov_xx_{0.5};
  double slip_thresh_{0.35};
  double startup_grace_sec_{5.0};

  bool scan_seen_{false};
  bool odom_seen_{false};
  bool wheel_odom_seen_{false};
  bool imu_seen_{false};
  bool can_diag_seen_{false};
  bool can_diag_error_{false};
  std::string can_diag_msg_;

  double last_odom_cov_xx_{0.0};
  double last_wheel_wz_{0.0};
  double last_imu_wz_{0.0};
  int slip_consec_count_{0};

  bool fault_latched_{false};
  std::string fault_reason_;

  rclcpp::Time activate_time_;
  rclcpp::Time last_scan_time_;
  rclcpp::Time last_odom_time_;
  rclcpp::Time last_can_diag_time_;

  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_safety_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_idle_pub_;
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace amr_safety

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<amr_safety::SafetySupervisorNode>();
  // Auto-transition lifecycle node to ACTIVE on startup
  if (node->configure().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    node->activate();
  }
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
