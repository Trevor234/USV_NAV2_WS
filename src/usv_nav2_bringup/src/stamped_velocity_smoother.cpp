#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "nav2_msgs/msg/speed_limit.hpp"
#include "nav2_velocity_smoother/velocity_smoother.hpp"
#include "std_msgs/msg/header.hpp"

namespace usv_nav2_bringup
{
class StampedVelocitySmoother final : public nav2_velocity_smoother::VelocitySmoother
{
public:
  StampedVelocitySmoother()
  : stop_on_input_timeout_(declare_parameter("stop_on_input_timeout", false)),
    allow_speed_limit_override_(declare_parameter("allow_speed_limit_override", false)),
    max_override_vx_(declare_parameter("max_override_vx", 0.0)),
    speed_limit_topic_(declare_parameter<std::string>("speed_limit_topic", "speed_limit")),
    hold_reverse_enabled_(declare_parameter("hold_reverse_enabled", false)),
    hold_reverse_min_vx_(declare_parameter("hold_reverse_min_vx", 0.0)),
    hold_reverse_max_accel_(declare_parameter("hold_reverse_max_accel", 0.15)),
    hold_reverse_max_decel_(declare_parameter("hold_reverse_max_decel", -0.25)),
    hold_reverse_permit_timeout_s_(declare_parameter("hold_reverse_permit_timeout_s", 0.5)),
    hold_reverse_permit_topic_(declare_parameter<std::string>(
        "hold_reverse_permit_topic", "/usv/mission/hold_reverse_permit")) {}

private:
  using CallbackReturn = nav2_util::CallbackReturn;

  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    const auto status = VelocitySmoother::on_activate(state);
    if (status == CallbackReturn::SUCCESS) {
      if (!max_velocities_.empty()) {
        default_max_vx_ = max_velocities_[0];
      }
      if (!min_velocities_.empty()) {
        default_min_vx_ = min_velocities_[0];
      }
      if (!max_accels_.empty()) {
        default_max_accel_vx_ = max_accels_[0];
      }
      if (!max_decels_.empty()) {
        default_max_decel_vx_ = max_decels_[0];
      }
      has_reverse_permit_ = false;
      if (allow_speed_limit_override_) {
        speed_limit_sub_ = create_subscription<nav2_msgs::msg::SpeedLimit>(
          speed_limit_topic_, rclcpp::QoS(10),
          [this](const nav2_msgs::msg::SpeedLimit & msg) {
            onSpeedLimit(msg);
          });
      }
      if (hold_reverse_enabled_ && std::isfinite(hold_reverse_min_vx_) &&
        hold_reverse_min_vx_ < 0.0 && std::isfinite(hold_reverse_permit_timeout_s_) &&
        hold_reverse_permit_timeout_s_ > 0.0)
      {
        reverse_permit_sub_ = create_subscription<std_msgs::msg::Header>(
          hold_reverse_permit_topic_, rclcpp::QoS(1),
          [this](const std_msgs::msg::Header & msg) {
            if (msg.stamp.sec > 0 || (msg.stamp.sec == 0 && msg.stamp.nanosec > 0)) {
              last_reverse_permit_time_ = now();
              has_reverse_permit_ = true;
            }
          });
      }
      installTimer();
      // Nav2 replaces its timer when smoothing_frequency changes.
      frequency_callback_ = add_post_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> & parameters) {
          if (std::any_of(parameters.begin(), parameters.end(), [](const auto & param) {
              return param.get_name() == "smoothing_frequency";
            }))
          {
            installTimer();
          }
        });
    }
    return status;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    speed_limit_sub_.reset();
    reverse_permit_sub_.reset();
    has_reverse_permit_ = false;
    if (!max_velocities_.empty() && default_max_vx_ > 0.0) {
      max_velocities_[0] = default_max_vx_;
    }
    if (!min_velocities_.empty()) {
      min_velocities_[0] = default_min_vx_;
    }
    if (!max_accels_.empty() && default_max_accel_vx_ > 0.0) {
      max_accels_[0] = default_max_accel_vx_;
    }
    if (!max_decels_.empty() && default_max_decel_vx_ < 0.0) {
      max_decels_[0] = default_max_decel_vx_;
    }
    if (frequency_callback_) {
      remove_post_set_parameters_callback(frequency_callback_.get());
      frequency_callback_.reset();
    }
    return VelocitySmoother::on_deactivate(state);
  }

  void onSpeedLimit(const nav2_msgs::msg::SpeedLimit & msg)
  {
    if (max_velocities_.empty() || !std::isfinite(msg.speed_limit) || msg.speed_limit < 0.0) {
      return;
    }
    if (msg.speed_limit == 0.0) {
      max_velocities_[0] = default_max_vx_;
      return;
    }
    const double ceiling = std::max(default_max_vx_, max_override_vx_);
    const double requested = msg.percentage ?
      (msg.speed_limit * default_max_vx_ / 100.0) : msg.speed_limit;
    const double lower = std::max(0.0, default_min_vx_);
    max_velocities_[0] = std::clamp(requested, lower, ceiling);
  }

  void updateHoldReverseGate()
  {
    if (min_velocities_.empty() || max_accels_.empty() || max_decels_.empty()) {
      return;
    }
    bool permit_fresh = false;
    if (hold_reverse_enabled_ && has_reverse_permit_ && hold_reverse_min_vx_ < 0.0) {
      const double age_s = (now() - last_reverse_permit_time_).seconds();
      permit_fresh = std::isfinite(age_s) && age_s >= 0.0 && age_s < hold_reverse_permit_timeout_s_;
    }
    if (permit_fresh) {
      min_velocities_[0] = std::min(default_min_vx_, hold_reverse_min_vx_);
      const bool reversing_motion =
        (command_ && command_->twist.linear.x < -1e-4) ||
        last_cmd_.twist.linear.x < -1e-4;
      if (reversing_motion && hold_reverse_max_accel_ > 0.0 && hold_reverse_max_decel_ < 0.0) {
        max_accels_[0] = hold_reverse_max_accel_;
        max_decels_[0] = hold_reverse_max_decel_;
      } else {
        max_accels_[0] = default_max_accel_vx_;
        max_decels_[0] = default_max_decel_vx_;
      }
    } else {
      min_velocities_[0] = default_min_vx_;
      max_accels_[0] = default_max_accel_vx_;
      max_decels_[0] = default_max_decel_vx_;
      // Immediately zero any trailing negative velocity on permit revocation so smoother
      // does not coast negative commands into fcu_bridge after permit expiry.
      if (last_cmd_.twist.linear.x < default_min_vx_) {
        last_cmd_.twist.linear.x = default_min_vx_;
      }
    }
  }

  void installTimer()
  {
    timer_->cancel();
    const auto period = std::chrono::milliseconds(static_cast<int>(1000.0 / smoothing_frequency_));
    timer_ = create_wall_timer(period, [this]() {
        updateHoldReverseGate();
        if (!command_) {
          return;
        }
        const auto age = now() - last_command_time_;
        if (command_->header.frame_id != "base_link" ||
          (stop_on_input_timeout_ && (age.nanoseconds() < 0 || age >= velocity_timeout_)))
        {
          command_.reset();
          last_cmd_ = geometry_msgs::msg::TwistStamped{};
          stopped_ = true;
          return;
        }
        smootherTimer();
        // Jazzy 1.3.14 clears command_->header during timeout deceleration.
        // Preserve the validated frame for subsequent timer iterations.
        command_->header.frame_id = "base_link";
      });
  }

  const bool stop_on_input_timeout_;
  const bool allow_speed_limit_override_;
  const double max_override_vx_;
  const std::string speed_limit_topic_;
  const bool hold_reverse_enabled_;
  const double hold_reverse_min_vx_;
  const double hold_reverse_max_accel_;
  const double hold_reverse_max_decel_;
  const double hold_reverse_permit_timeout_s_;
  const std::string hold_reverse_permit_topic_;
  double default_max_vx_{0.8};
  double default_min_vx_{0.0};
  double default_max_accel_vx_{0.45};
  double default_max_decel_vx_{-0.55};
  bool has_reverse_permit_{false};
  rclcpp::Time last_reverse_permit_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_limit_sub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr reverse_permit_sub_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr frequency_callback_;
};
}  // namespace usv_nav2_bringup

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto smoother = std::make_shared<usv_nav2_bringup::StampedVelocitySmoother>();
  rclcpp::spin(smoother->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
