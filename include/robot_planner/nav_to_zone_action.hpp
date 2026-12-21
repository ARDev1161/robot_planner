// PlanSys2 action that drives to the centre of the zone named by one of its arguments
// (move ?r ?from ?to, patrol_move ?r ?current ?next) through Nav2's navigate_to_pose.
// Zone centres come from mapannotator's zone JSON (`zones_topic`, `zone_name_format`).
#pragma once

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

#include "robot_planner/zones.hpp"

namespace robot_planner
{

class NavToZoneAction : public plansys2::ActionExecutorClient
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;

  NavToZoneAction(const std::string & action_name, std::size_t target_arg)
  : plansys2::ActionExecutorClient(action_name, std::chrono::milliseconds(250)),
    action_name_(action_name), target_arg_(target_arg)
  {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    name_format_ = declare_parameter<std::string>("zone_name_format", "zone_{id}");
    server_timeout_s_ = declare_parameter<double>("nav2_server_timeout_s", 10.0);
    const auto zones_topic = declare_parameter<std::string>("zones_topic", "/mapannotator/rc_agent_zones");
    const auto nav2_action = declare_parameter<std::string>("nav2_action", "navigate_to_pose");
    nav2_client_ = rclcpp_action::create_client<NavigateToPose>(this, nav2_action);
    zones_sub_ = create_subscription<std_msgs::msg::String>(
      zones_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        try {
          zones_ = parseZonesJson(msg->data, name_format_);
        } catch (const std::exception & e) {
          RCLCPP_WARN(get_logger(), "bad zones JSON: %s", e.what());
        }
      });
  }

  CallbackReturnT on_activate(const rclcpp_lifecycle::State & state) override
  {
    goal_sent_ = false;
    done_ = false;
    progress_ = 0.0F;
    started_ = now();
    return ActionExecutorClient::on_activate(state);
  }

private:
  void do_work() override
  {
    if (done_ || goal_sent_) {
      if (!done_) {
        progress_ = std::min(0.95F, progress_ + 0.01F);
        send_feedback(progress_, "driving to " + target_);
      }
      return;
    }
    const auto & args = get_arguments();
    if (args.size() <= target_arg_) {
      fail("missing target argument");
      return;
    }
    target_ = args[target_arg_];
    const auto zone = zoneByName(zones_, target_);
    if (!zone) {
      fail("zone " + target_ + " is not on the map");
      return;
    }
    if (!nav2_client_->action_server_is_ready()) {
      if ((now() - started_).seconds() > server_timeout_s_) {
        fail("navigate_to_pose is not available");
      }
      return;  // retry on the next tick
    }
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = map_frame_;
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = zone->cx;
    goal.pose.pose.position.y = zone->cy;
    goal.pose.pose.orientation.w = 1.0;
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    options.result_callback = [this](const auto & result) {
        if (done_) {
          return;
        }
        done_ = true;
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          finish(true, 1.0, "reached " + target_);
        } else {
          finish(false, progress_, "Nav2 did not reach " + target_);
        }
      };
    nav2_client_->async_send_goal(goal, options);
    goal_sent_ = true;
    RCLCPP_INFO(get_logger(), "%s: Nav2 goal %s at (%.2f, %.2f)", action_name_.c_str(), target_.c_str(),
      zone->cx, zone->cy);
  }

  void fail(const std::string & why)
  {
    RCLCPP_ERROR(get_logger(), "%s: %s", action_name_.c_str(), why.c_str());
    done_ = true;
    finish(false, 0.0, why);
  }

  std::string action_name_;
  std::size_t target_arg_;
  std::string map_frame_, name_format_, target_;
  double server_timeout_s_ = 10.0;
  std::vector<Zone> zones_;
  bool goal_sent_ = false;
  bool done_ = false;
  float progress_ = 0.0F;
  rclcpp::Time started_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav2_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr zones_sub_;
};

// main() of an action node: configure, then let PlanSys2 activate it per action.
inline int runNavToZoneAction(int argc, char ** argv, const std::string & action, std::size_t target_arg)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<NavToZoneAction>(action, target_arg);
  node->set_parameter(rclcpp::Parameter("action_name", action));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}

}  // namespace robot_planner
