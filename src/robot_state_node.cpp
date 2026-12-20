// robot_state: the robot's own facts as a PDDL fragment for pddl_aggregator.
//
// Finds the zone the robot stands in (TF map_frame -> base_frame, zone polygons from
// mapannotator) and publishes "(:objects <robot> - robot ...) (:init (at <robot> zone_N))"
// on `output_topic` (latched), on change and every `period_s`.
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "robot_planner/zones.hpp"

namespace robot_planner
{

class RobotStateNode : public rclcpp::Node
{
public:
  RobotStateNode()
  : Node("robot_state"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    robot_name_ = declare_parameter<std::string>("robot_name", "robot");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    name_format_ = declare_parameter<std::string>("zone_name_format", "zone_{id}");
    max_distance_ = declare_parameter<double>("max_zone_distance_m", 1.0);
    const auto zones_topic = declare_parameter<std::string>("zones_topic", "/mapannotator/rc_agent_zones");
    const auto output_topic = declare_parameter<std::string>("output_topic", "/pddl/robot_state");
    const auto period = declare_parameter<double>("period_s", 1.0);

    pub_ = create_publisher<std_msgs::msg::String>(output_topic, rclcpp::QoS(1).reliable().transient_local());
    zones_sub_ = create_subscription<std_msgs::msg::String>(
      zones_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        try {
          zones_ = parseZonesJson(msg->data, name_format_);
        } catch (const std::exception & e) {
          RCLCPP_WARN(get_logger(), "bad zones JSON: %s", e.what());
        }
        update(true);
      });
    timer_ = create_wall_timer(std::chrono::duration<double>(period), [this]() {update(false);});
  }

private:
  void update(bool force)
  {
    std::optional<std::string> zone;
    try {
      const auto t = tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
      if (const auto z = zoneAt(zones_, t.transform.translation.x, t.transform.translation.y, max_distance_)) {
        zone = z->name;
      }
    } catch (const tf2::TransformException & e) {
      RCLCPP_DEBUG(get_logger(), "no %s -> %s: %s", map_frame_.c_str(), base_frame_.c_str(), e.what());
    }
    std::string text = "(:objects " + robot_name_ + " - robot) (:init";
    if (zone) {
      text += " (at " + robot_name_ + " " + *zone + ")";
    }
    text += ")";
    if (zone != last_zone_) {
      RCLCPP_INFO(get_logger(), "robot zone: %s", zone ? zone->c_str() : "(unknown)");
      last_zone_ = zone;
      force = true;
    }
    if (force || text != last_text_) {
      std_msgs::msg::String msg;
      msg.data = text;
      pub_->publish(msg);
      last_text_ = text;
    }
  }

  std::string robot_name_, map_frame_, base_frame_, name_format_, last_text_;
  double max_distance_ = 1.0;
  std::vector<Zone> zones_;
  std::optional<std::string> last_zone_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr zones_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace robot_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robot_planner::RobotStateNode>());
  rclcpp::shutdown();
  return 0;
}
