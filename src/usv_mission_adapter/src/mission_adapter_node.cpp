#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <type_traits>

#include "geographic_msgs/msg/geo_point_stamped.hpp"
#include "mavros_msgs/msg/waypoint_list.hpp"
#include "mavros_msgs/srv/waypoint_pull.hpp"
#include "nav2_msgs/action/navigate_through_poses.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"
#include "usv_mission_adapter/mission.hpp"

namespace usv_mission_adapter
{
using namespace std::chrono_literals;
using Through = nav2_msgs::action::NavigateThroughPoses;
using Single = nav2_msgs::action::NavigateToPose;
using Pull = mavros_msgs::srv::WaypointPull;
using Clock = std::chrono::steady_clock;

class MissionAdapterNode : public rclcpp::Node
{
public:
  MissionAdapterNode()
  : Node("mission_adapter"), mission_(declare_parameter("skip_home", true))
  {
    const auto durability = declare_parameter<std::string>("waypoint_qos", "transient_local");
    auto wp_qos = rclcpp::QoS(1).reliable();
    if (durability == "transient_local") {
      wp_qos.transient_local();
    } else if (durability != "volatile") {
      throw std::invalid_argument("waypoint_qos must be transient_local or volatile");
    }
    const auto single_action = declare_parameter<std::string>(
      "single_waypoint_action", "navigate_through_poses");
    if (single_action != "navigate_through_poses" && single_action != "navigate_to_pose") {
      throw std::invalid_argument("Invalid single_waypoint_action");
    }
    use_single_ = single_action == "navigate_to_pose";
    through_ = rclcpp_action::create_client<Through>(this, "navigate_through_poses");
    single_ = rclcpp_action::create_client<Single>(this, "navigate_to_pose");
    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      "/usv/mission/waypoints_local", rclcpp::QoS(1).transient_local());
    status_pub_ = create_publisher<std_msgs::msg::String>(
      "/usv/mission_adapter/status", rclcpp::QoS(1).transient_local());
    waypoints_ = create_subscription<mavros_msgs::msg::WaypointList>(
      "/mavros/mission/waypoints", wp_qos,
      [this](const mavros_msgs::msg::WaypointList & message) {
        std::vector<Waypoint> waypoints;
        waypoints.reserve(message.waypoints.size());
        for (const auto & waypoint : message.waypoints) {
          waypoints.push_back({{waypoint.x_lat, waypoint.y_long}, waypoint.command, waypoint.frame});
        }
        if (mission_.setWaypoints(waypoints)) {
          publishPath();
          advance();
        }
      });
    origin_ = create_subscription<geographic_msgs::msg::GeoPointStamped>(
      "/mavros/global_position/gp_origin", rclcpp::QoS(1).transient_local(),
      [this](const geographic_msgs::msg::GeoPointStamped & message) {
        if (mission_.setOrigin({message.position.latitude, message.position.longitude})) {
          publishPath();
          advance();
        }
      });

    const auto interval = declare_parameter("pull_interval_s", 2.0);
    if (!std::isfinite(interval) || interval < 0.05 || interval > 3600.0) {
      throw std::invalid_argument("Invalid pull_interval_s");
    }
    if (declare_parameter("auto_pull", true)) {
      pull_ = create_client<Pull>("/mavros/mission/pull");
      pull_timer_ = create_wall_timer(std::chrono::duration<double>(interval), [this]() {pull();});
    }
    advance_timer_ = create_wall_timer(100ms, [this]() {advance();});
    publishPath();
    publishStatus();
  }

private:
  void pull()
  {
    if (pull_request_) {
      if (Clock::now() < pull_deadline_) {
        return;
      }
      pull_->remove_pending_request(*pull_request_);
      pull_request_.reset();
    }
    if (pull_->service_is_ready()) {
      auto request = pull_->async_send_request(
        std::make_shared<Pull::Request>(), [this](rclcpp::Client<Pull>::SharedFuture) {
          pull_request_.reset();
        });
      pull_request_ = request.request_id;
      pull_deadline_ = Clock::now() + 30s;
    }
  }

  void publishPath()
  {
    path_.header.stamp = now();
    path_.header.frame_id = "map";
    path_.poses.clear();
    path_.poses.reserve(mission_.poses().size());
    for (const auto & pose : mission_.poses()) {
      geometry_msgs::msg::PoseStamped waypoint;
      waypoint.header = path_.header;
      waypoint.pose.position.x = pose.east;
      waypoint.pose.position.y = pose.north;
      waypoint.pose.orientation.z = std::sin(pose.yaw / 2.0);
      waypoint.pose.orientation.w = std::cos(pose.yaw / 2.0);
      path_.poses.push_back(waypoint);
    }
    path_pub_->publish(path_);
  }

  template<typename ActionT>
  void send(
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    const typename ActionT::Goal & goal)
  {
    using Handle = rclcpp_action::ClientGoalHandle<ActionT>;
    typename rclcpp_action::Client<ActionT>::SendGoalOptions options;
    mission_.sent();
    goal_revision_ = mission_.revision();
    ++goals_sent_;
    action_status_ = "SENDING";
    options.goal_response_callback = [this](typename Handle::SharedPtr handle) {
        if (handle) {
          if constexpr (std::is_same_v<ActionT, Through>) {
            through_goal_ = handle;
          } else {
            single_goal_ = handle;
          }
          mission_.accepted();
          ++goals_accepted_;
          action_status_ = "NAVIGATING";
        } else {
          mission_.finished();
          action_status_ = "REJECTED";
          // Action discovery can precede Nav2 lifecycle activation.
          next_send_attempt_ = Clock::now() + 500ms;
        }
        publishStatus();
      };
    options.result_callback = [this](const typename Handle::WrappedResult & result) {
        through_goal_.reset();
        single_goal_.reset();
        mission_.finished();
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            action_status_ = "SUCCEEDED";
            break;
          case rclcpp_action::ResultCode::CANCELED:
            ++goals_canceled_;
            action_status_ = "CANCELED";
            break;
          default:
            action_status_ = "ABORTED";
        }
        publishStatus();
      };
    client->async_send_goal(goal, options);
  }

  template<typename ActionT>
  void cancel(
    const typename rclcpp_action::Client<ActionT>::SharedPtr & client,
    const typename rclcpp_action::ClientGoalHandle<ActionT>::SharedPtr & goal)
  {
    if (!client->action_server_is_ready() || Clock::now() < next_cancel_attempt_) {
      return;
    }
    mission_.cancelRequested();
    action_status_ = "CANCELING";
    const auto revision = goal_revision_;
    using Reply = typename rclcpp_action::Client<ActionT>::CancelResponse;
    try {
      client->async_cancel_goal(goal, [this, revision](typename Reply::SharedPtr reply) {
          if (revision == goal_revision_ && reply->return_code != Reply::ERROR_NONE) {
            mission_.cancelFailed();
          }
        });
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // A terminal result can already be queued in the executor.
      mission_.cancelFailed();
    }
    next_cancel_attempt_ = Clock::now() + 250ms;
  }

  template<typename ActionT>
  bool cancelAll(const typename rclcpp_action::Client<ActionT>::SharedPtr & client)
  {
    if (!client->action_server_is_ready()) {
      return false;
    }
    using Reply = typename rclcpp_action::Client<ActionT>::CancelResponse;
    ++clear_requests_in_flight_;
    client->async_cancel_all_goals([this](typename Reply::SharedPtr) {
        // The action client can hold a request mutex while dispatching this callback.
        // Let the advance timer issue any subsequent action requests.
        --clear_requests_in_flight_;
      });
    return true;
  }

  void advance()
  {
    const auto action = mission_.nextAction();
    if (action == Action::Clear) {
      const bool through = cancelAll<Through>(through_);
      const bool single = cancelAll<Single>(single_);
      if (through || single) {
        ++clears_sent_;
        mission_.cleared();
      }
    } else if (clear_requests_in_flight_ == 0) {
      if (action == Action::Cancel) {
        if (through_goal_) {cancel<Through>(through_, through_goal_);}
        if (single_goal_) {cancel<Single>(single_, single_goal_);}
      } else if (action == Action::Send && Clock::now() >= next_send_attempt_) {
        action_status_ = "WAITING_NAV2";
        const auto stamp = now();
        if (use_single_ && path_.poses.size() == 1) {
          if (single_->action_server_is_ready()) {
            Single::Goal goal;
            goal.pose = path_.poses.front();
            goal.pose.header.stamp = stamp;
            send<Single>(single_, goal);
          }
        } else if (through_->action_server_is_ready()) {
          Through::Goal goal;
          goal.poses = path_.poses;
          for (auto & pose : goal.poses) {pose.header.stamp = stamp;}
          send<Through>(through_, goal);
        }
      }
    }
    publishStatus();
  }

  void publishStatus()
  {
    auto state = action_status_;
    switch (mission_.state()) {
      case PlanState::WaitingMission: state = "WAITING_MISSION"; break;
      case PlanState::WaitingOrigin: state = "WAITING_ORIGIN"; break;
      case PlanState::Empty: state = "CLEARED"; break;
      case PlanState::Ready: break;
    }
    std_msgs::msg::String message;
    message.data = std::string("{\"state\":\"") + state +
      "\",\"revision\":" + std::to_string(mission_.revision()) +
      ",\"waypoint_count\":" + std::to_string(path_.poses.size()) +
      ",\"goal_revision\":" + std::to_string(goal_revision_) +
      ",\"goals_sent\":" + std::to_string(goals_sent_) +
      ",\"goals_accepted\":" + std::to_string(goals_accepted_) +
      ",\"goals_canceled\":" + std::to_string(goals_canceled_) +
      ",\"clears_sent\":" + std::to_string(clears_sent_) + "}";
    status_pub_->publish(message);
  }

  Mission mission_;
  bool use_single_{};
  nav_msgs::msg::Path path_;
  const char * action_status_{"WAITING_NAV2"};
  uint64_t goal_revision_{}, goals_sent_{}, goals_accepted_{}, goals_canceled_{}, clears_sent_{};
  unsigned clear_requests_in_flight_{};
  std::optional<int64_t> pull_request_;
  Clock::time_point pull_deadline_{}, next_cancel_attempt_{}, next_send_attempt_{};
  rclcpp::Subscription<mavros_msgs::msg::WaypointList>::SharedPtr waypoints_;
  rclcpp::Subscription<geographic_msgs::msg::GeoPointStamped>::SharedPtr origin_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Client<Pull>::SharedPtr pull_;
  rclcpp_action::Client<Through>::SharedPtr through_;
  rclcpp_action::Client<Single>::SharedPtr single_;
  rclcpp_action::ClientGoalHandle<Through>::SharedPtr through_goal_;
  rclcpp_action::ClientGoalHandle<Single>::SharedPtr single_goal_;
  rclcpp::TimerBase::SharedPtr pull_timer_, advance_timer_;
};
}  // namespace usv_mission_adapter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<usv_mission_adapter::MissionAdapterNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("usv_mission_adapter"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
