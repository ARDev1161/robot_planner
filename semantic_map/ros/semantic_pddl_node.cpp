#include "semantic_transport/wire.hpp"
#include "semantic_transport/pddl_projection.hpp"
#include "robot_planner/fragment_lease.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <limits>
#include <set>

namespace semantic_transport {
namespace {
using Json=nlohmann::json;
struct Context {
  MapEpoch map;
  Time stamp,ttl;
  robot_planner::nl::ObjectList objects;
};
bool same_session(const MapEpoch &a,const MapEpoch &b) {
  return a.id==b.id&&a.frame==b.frame;
}
std::uint64_t nonnegative(const Json &j) {
  if(j.is_number_unsigned())return j.get<std::uint64_t>();
  if(j.is_number_integer()&&j.get<int64_t>()>=0)return j.get<std::uint64_t>();
  throw std::invalid_argument("nonnegative integer required");
}
Time ns(const Json &j) {
  auto x=nonnegative(j);
  if(x>static_cast<std::uint64_t>(std::numeric_limits<Time>::max()))throw std::invalid_argument("timestamp overflow");
  return static_cast<Time>(x);
}
Context context(const std::string &text) {
  if(text.size()>batch_wire_limit)throw std::invalid_argument("oversize planning context");
  auto j=Json::parse(text);
  const auto m=j.at("map");
  if(j.at("schema")!=1||!j.at("objects").is_array()||j.at("objects").size()>8192)
    throw std::invalid_argument("invalid planning context");
  Context result{{m.at("id"),nonnegative(m.at("revision")),m.at("frame")},ns(j.at("stamp_ns")),ns(j.at("ttl_ns")),{}};
  if(result.map.id.empty()||result.map.frame.empty()||!result.map.revision||
     result.ttl<=0||result.ttl>60'000'000'000LL||result.stamp>std::numeric_limits<Time>::max()-result.ttl)throw std::invalid_argument("invalid planning context epoch/TTL");
  for(const auto &p:j.at("objects")) {
    if(!p.is_array()||p.size()!=2)throw std::invalid_argument("expected object/type pair");
    result.objects.emplace_back(p[0].get<std::string>(),p[1].get<std::string>());
  }
  return result;
}
Kind kind(const std::string &s) {
  if(s=="person")return Kind::person;
  if(s=="robot")return Kind::robot;
  if(s=="object")return Kind::object;
  if(s=="sound_source")return Kind::sound_source;
  if(s=="other")return Kind::other;
  throw std::invalid_argument("invalid class kind");
}
ProjectionConfig config(const std::string &file) {
  std::ifstream in(file);if(!in)throw std::invalid_argument("projection config not readable");
  auto j=Json::parse(in);ProjectionConfig cfg;
  cfg.min_confidence=j.at("min_confidence").get<double>();
  if(!j.at("classes").is_array()||!j.at("relations").is_array())throw std::invalid_argument("invalid config");
  for(auto &r:j.at("classes"))cfg.classes.push_back({r.at("source"),kind(r.at("kind")),r.at("label"),r.at("pddl_type")});
  for(auto &r:j.at("relations"))cfg.relations.push_back({r.at("source"),r.at("predicate"),r.at("pddl_predicate"),r.at("single_target")});
  // Validate mapping before accepting input.
  project_pddl({{"config",1,"map"},0,{}},{"config",1,"map"},cfg,{});
  return cfg;
}
std::string fragment(const robot_planner::Fragment &f) {
  std::ostringstream s;s<<"(:objects";
  for(const auto &o:f.objects)s<<" "<<o.first<<" - "<<o.second;
  s<<") (:init";
  for(const auto &fact:f.facts)s<<" "<<robot_planner::factToString(fact);
  s<<")";return s.str();
}
}  // namespace

class ProjectionNode final: public rclcpp::Node {
public:
  ProjectionNode():Node("semantic_pddl"),cfg_(config(declare_parameter<std::string>("config_file",""))) {
    std::set<std::string> sources;
    for(const auto &r:cfg_.classes)sources.insert(r.source);
    for(const auto &r:cfg_.relations)sources.insert(r.source);
    projection_sources_.assign(sources.begin(),sources.end());
    auto qos=rclcpp::QoS(1).reliable().transient_local();
    output_=create_publisher<std_msgs::msg::String>("/pddl/semantic_map",qos);
    const auto lease_topic=declare_parameter<std::string>("lease_output_topic","");
    versioned_lease_=declare_parameter<bool>("versioned_lease",false);
    if(versioned_lease_&&(lease_topic.empty()||projection_sources_.empty()))
      throw std::invalid_argument("versioned lease requires a leased topic and projection sources");
    if(!lease_topic.empty()) {
      if(lease_topic=="/pddl/semantic_map")throw std::invalid_argument("leased topic must differ from raw topic");
      lease_output_=create_publisher<std_msgs::msg::String>(lease_topic,qos);
    }
    input_=create_subscription<std_msgs::msg::String>(declare_parameter<std::string>("snapshot_topic","/semantic_map/planning_snapshot"),qos,
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        try {
          auto s=decode_snapshot(m->data);
          if(snapshot_&&(!same_session(snapshot_->map,s.map)||s.map.revision<snapshot_->map.revision||
              s.at<snapshot_->at))throw std::invalid_argument("old snapshot or different clock session");
          snapshot_=std::move(s);publish();
        }catch(const std::exception &e){RCLCPP_WARN(get_logger(),"snapshot rejected: %s",e.what());}
      });
    ctx_sub_=create_subscription<std_msgs::msg::String>("/semantic_map/planning_context",qos,
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        try {
          auto c=context(m->data);
          if(c.stamp>now().nanoseconds()|| (ctx_&&(!same_session(ctx_->map,c.map)||
              c.map.revision<ctx_->map.revision||c.stamp<ctx_->stamp)))throw std::invalid_argument("old/context session mismatch");
          ctx_=std::move(c);publish();
        }catch(const std::exception &e){RCLCPP_WARN(get_logger(),"context rejected: %s",e.what());}
      });
    timer_=create_wall_timer(std::chrono::milliseconds(100),[this](){publish();});
  }
private:
  void publish() {
    auto t=now().nanoseconds();
    robot_planner::Fragment f{"semantic_map",{},{}};
    std::optional<robot_planner::ProjectionBinding> binding;
    auto lease_duration=robot_planner::fragment_lease_max_ns;
    if(t<last_observed_time_)lease_fault_=true;
    last_observed_time_=t;
    try {
      if(ctx_&&snapshot_&&t>=ctx_->stamp&&t-ctx_->stamp<ctx_->ttl&&t>=snapshot_->at) {
        Snapshot active{snapshot_->map,t,{}};
        lease_duration=std::min(lease_duration,ctx_->ttl-(t-ctx_->stamp));
        for(const auto &b:snapshot_->batches)if(t>=b->stamp&&t-b->stamp<b->ttl) {
          active.batches.push_back(b);
          lease_duration=std::min(lease_duration,b->ttl-(t-b->stamp));
        }
        auto projected=project_pddl(active,ctx_->map,cfg_,ctx_->objects);
        f=std::move(projected.fragment);
        if(versioned_lease_&&projected.current&&!projection_sources_.empty()) {
          robot_planner::ProjectionBinding proof{active.map.id,active.map.frame,active.map.revision,
            ctx_->stamp,ctx_->stamp+ctx_->ttl,projection_sources_,{}};
          for(const auto &b:active.batches)
            if(std::binary_search(projection_sources_.begin(),projection_sources_.end(),b->source))
              proof.source_versions.emplace_back(b->source,b->sequence,b->stamp,b->ttl);
          std::sort(proof.source_versions.begin(),proof.source_versions.end());
          binding=std::move(proof);
        }
      }
    }catch(const std::exception &e){
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"projection rejected: %s",e.what());
    }
    std_msgs::msg::String msg;msg.data=fragment(f);
    const bool changed=msg.data!=last_;
    if(changed) {output_->publish(msg);last_=msg.data;}
    if(lease_output_&&!lease_fault_&&t>=0&&lease_duration>0&&
       t<=std::numeric_limits<Time>::max()-lease_duration&&t>last_lease_stamp_) {
      const auto until=t+lease_duration;
      const auto provenance=binding?robot_planner::projectionBindingJson(*binding).dump():std::string{};
      if(changed||provenance!=last_binding_||last_lease_stamp_<0||t-last_lease_stamp_>=250'000'000||until<last_lease_until_) {
        try {
          std_msgs::msg::String lease;
          lease.data=robot_planner::encodeFragmentLease(msg.data,t,until,binding);
          if(lease.data.size()<=robot_planner::fragment_lease_wire_limit) {
            lease_output_->publish(lease);
            last_lease_stamp_=t;last_lease_until_=until;last_binding_=provenance;
          }
        } catch(const std::exception &e) {
          RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"projection binding rejected: %s",e.what());
        }
      }
    }
  }
  ProjectionConfig cfg_;
  std::optional<Context> ctx_;
  std::optional<Snapshot> snapshot_;
  std::string last_,last_binding_;
  std::vector<std::string> projection_sources_;
  Time last_lease_stamp_=-1,last_lease_until_=0,last_observed_time_=-1;
  bool lease_fault_=false,versioned_lease_=false;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr output_,lease_output_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr input_,ctx_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace semantic_transport

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<semantic_transport::ProjectionNode>());
  rclcpp::shutdown();
}


