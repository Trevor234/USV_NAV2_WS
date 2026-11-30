#include <algorithm>
#include <chrono>
#include <memory>
#include <vector>

#include "nav2_velocity_smoother/velocity_smoother.hpp"

namespace usv_nav2_bringup
{
class StampedVelocitySmoother final : public nav2_velocity_smoother::VelocitySmoother
{
public:
  StampedVelocitySmoother()
  : stop_on_input_timeout_(declare_parameter("stop_on_input_timeout", false)) {}

private:
  using CallbackReturn = nav2_util::CallbackReturn;

  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    const auto status = VelocitySmoother::on_activate(state);
    if (status == CallbackReturn::SUCCESS) {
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
    if (frequency_callback_) {
      remove_post_set_parameters_callback(frequency_callback_.get());
      frequency_callback_.reset();
    }
    return VelocitySmoother::on_deactivate(state);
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
