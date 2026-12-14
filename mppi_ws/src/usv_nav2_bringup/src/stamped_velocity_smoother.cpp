#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "nav2_msgs/msg/speed_limit.hpp"
#include "nav2_velocity_smoother/velocity_smoother.hpp"

namespace usv_nav2_bringup
{
class StampedVelocitySmoother final : public nav2_velocity_smoother::VelocitySmoother
{
public:
  StampedVelocitySmoother()
  : stop_on_input_timeout_(declare_parameter("stop_on_input_timeout", false)),
    allow_speed_limit_override_(declare_parameter("allow_speed_limit_override", false)),
    max_override_vx_(declare_parameter("max_override_vx", 0.0)),
    speed_limit_topic_(declare_parameter<std::string>("speed_limit_topic", "speed_limit")) {}

private:
  using CallbackReturn = nav2_util::CallbackReturn;

  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    const auto status = VelocitySmoother::on_activate(state);
    if (status == CallbackReturn::SUCCESS) {
      if (!max_velocities_.empty()) {
        default_max_vx_ = max_velocities_[0];
      }
      if (allow_speed_limit_override_) {
        speed_limit_sub_ = create_subscription<nav2_msgs::msg::SpeedLimit>(
          speed_limit_topic_, rclcpp::QoS(10),
          [this](const nav2_msgs::msg::SpeedLimit & msg) {
            onSpeedLimit(msg);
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
    if (!max_velocities_.empty() && default_max_vx_ > 0.0) {
      max_velocities_[0] = default_max_vx_;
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
    const double lower = min_velocities_.empty() ? 0.0 : std::max(0.0, min_velocities_[0]);
    max_velocities_[0] = std::clamp(requested, lower, ceiling);
  }

  void installTimer()
  {
    timer_->cancel();
    const auto period = std::chrono::milliseconds(static_cast<int>(1000.0 / smoothing_frequency_));
    timer_ = create_wall_timer(period, [this]() {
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
  double default_max_vx_{0.8};
  rclcpp::Subscription<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_limit_sub_;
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
