#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "usv_perception/hull_mask.hpp"

namespace usv_perception
{
class HullMaskNode : public rclcpp::Node
{
  using Cloud = sensor_msgs::msg::PointCloud2;

public:
  HullMaskNode()
  : Node("hull_mask_node"),
    frame_(readOnly<std::string>("sensor_frame", "lidar_link")),
    mask_(readOnly<std::vector<double>>("lidar_xyz", {}),
      readOnly<std::vector<double>>("lidar_rpy", {}), readOnly<std::vector<double>>("boxes", {}))
  {
    const auto input = readOnly<std::string>("input_topic", "/lidar/points");
    const auto output = readOnly<std::string>("output_topic", "/lidar/points_masked");
    if (frame_.empty() || input.empty() || output.empty()) {
      throw std::invalid_argument("sensor_frame, input_topic and output_topic must be nonempty");
    }
    const auto topics = get_node_topics_interface();
    if (topics->resolve_topic_name(input) == topics->resolve_topic_name(output)) {
      throw std::invalid_argument("Hull mask input and output resolve to the same topic");
    }
    publisher_ = create_publisher<Cloud>(output, rclcpp::QoS(2).reliable());
    subscription_ = create_subscription<Cloud>(
      input, rclcpp::SensorDataQoS().keep_last(2), [this](const Cloud & cloud) {
        if (cloud.header.frame_id != frame_) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "Hull mask expected '%s', received '%s'",
            frame_.c_str(), cloud.header.frame_id.c_str());
          return;
        }
        try {
          mask_.filter(cloud, output_);
        } catch (const std::invalid_argument & e) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Dropped cloud: %s", e.what());
          return;
        }
        publisher_->publish(output_);
      });
  }

private:
  template<class T>
  T readOnly(const std::string & name, const T & value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }

  const std::string frame_;
  const HullMask mask_;
  Cloud output_;
  rclcpp::Publisher<Cloud>::SharedPtr publisher_;
  rclcpp::Subscription<Cloud>::SharedPtr subscription_;
};
}  // namespace usv_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<usv_perception::HullMaskNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("hull_mask_node"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
