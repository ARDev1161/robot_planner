#include "semantic_transport/wire.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <set>

namespace semantic_transport {
class MapNode final : public rclcpp::Node {
public:
  MapNode():Node("semantic_map") {
    const auto revision=declare_parameter<int64_t>("map_revision",1);
    if(revision<=0)throw std::invalid_argument("map revision must be positive");
    epoch_={declare_parameter<std::string>("map_id",""),
      static_cast<std::uint64_t>(revision),
      declare_parameter<std::string>("frame","map")};
    const auto allowed=declare_parameter<std::vector<std::string>>(
      "allowed_sources",std::vector<std::string>{});
    sources_.insert(allowed.begin(),allowed.end());
    if(sources_.empty()||sources_.size()>8||sources_.count("")||epoch_.revision==0)
      throw std::invalid_argument("configure 1–8 named sources and a valid map epoch");
    Limits limits; limits.sources=sources_.size();
    store_=std::make_unique<Store>(epoch_,limits);
    auto qos=rclcpp::QoS(1).reliable().transient_local();
    output_=create_publisher<std_msgs::msg::String>("/semantic_map/snapshot",qos);
    planning_output_=create_publisher<std_msgs::msg::String>("/semantic_map/planning_snapshot",qos);
    // Producers own complete batches; subscription depth is bounded.
    input_=create_subscription<std_msgs::msg::String>("/semantic_map/batch",rclcpp::QoS(16).reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        try {
          if(fault_) return;
          auto batch=decode_batch(m->data);
          if(!sources_.count(batch.source)) throw std::invalid_argument("source not configured");
          auto result=store_->replace(std::move(batch),now().nanoseconds());
          if(result==Result::accepted) publish();
          else RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,
            "semantic batch rejected (code %d)",static_cast<int>(result));
        } catch(const std::exception &e) {
          RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"invalid batch: %s",e.what());
        }
      });
    epoch_sub_=create_subscription<std_msgs::msg::String>("/semantic_map/epoch",qos,
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        try {
          auto next=decode_epoch(m->data);
          if(store_->advance_map(next)) {epoch_=std::move(next); publish();}
        } catch(const std::exception &e) {
          RCLCPP_WARN(get_logger(),"invalid epoch: %s",e.what());
        }
      });
    snapshot_service_=create_service<std_srvs::srv::Trigger>("/semantic_map/get_planning_snapshot",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        const auto t=now().nanoseconds();
        if(fault_) {response->success=false;response->message="semantic map unavailable";return;}
        try {
          response->message=encode_snapshot(store_->planning_snapshot(t));
          response->success=true;
        } catch(const std::exception &e) {
          invalidate(t,e.what());
          response->success=false;
          response->message="semantic map unavailable";
        }
      });
    timer_=create_wall_timer(std::chrono::milliseconds(100),[this](){publish();});
  }
private:
  void publish() {
    const auto t=now().nanoseconds();
    try {
      if(fault_)return;
      // Watermark/expiry check does not traverse or copy point clouds.
      auto keys=store_->active_keys(t);
      if(published_ && last_revision_==epoch_.revision && keys==last_keys_) return;
      auto s=store_->snapshot(t);
      std_msgs::msg::String msg,planning;msg.data=encode_snapshot(s);
      planning.data=encode_snapshot(store_->planning_snapshot(t));
      output_->publish(msg);planning_output_->publish(planning);last_keys_=std::move(keys);last_revision_=s.map.revision;published_=true;
    } catch(const std::exception &e) {
      // A clock reset or serialization failure must not keep advertising a stale world.
      invalidate(t,e.what());
    }
  }
  void invalidate(Time t,const char* error) {
    fault_=true;
    RCLCPP_ERROR(get_logger(),"semantic map stopped; restart with a fresh clock session: %s",error);
    std_msgs::msg::String msg;msg.data=encode_snapshot({epoch_,std::max<Time>(0,t),{}});
    output_->publish(msg);planning_output_->publish(msg);
  }
  MapEpoch epoch_;
  std::set<std::string> sources_;
  std::unique_ptr<Store> store_;
  std::vector<std::pair<std::string,std::uint64_t>> last_keys_;
  std::uint64_t last_revision_=0;
  bool fault_=false,published_=false;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr output_,planning_output_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr input_,epoch_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr snapshot_service_;
};
}  // namespace semantic_transport

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<semantic_transport::MapNode>());
  rclcpp::shutdown();
}
