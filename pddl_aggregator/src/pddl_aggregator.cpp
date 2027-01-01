// pddl_aggregator: builds the planning problem from PDDL fragments of several sources.
//
// Every topic in `fragment_topics` carries a PDDL problem or bare "(:objects ...) (:init ...)"
// sections (std_msgs/String, published latched/transient_local): the map from mapannotator,
// the robot's own state, people...
// Object types are mapped onto domain types (`type_map`, e.g. "zone:location"); objects and
// facts the domain does not accept are dropped (logged), goals in fragments are ignored.
// The result is published on `problem_pddl_topic`, written to `problem_output_file`, served
// by /pddl/get_problem and, with `sync_problem_expert`, kept in PlanSys2's problem expert:
// the aggregator adds and removes only the instances and facts it added itself, so facts set
// by executed actions (e.g. visited) are left alone.
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <nlohmann/json.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <plansys2_msgs/srv/affect_param.hpp>
#include <plansys2_problem_expert/ProblemExpertClient.hpp>

#include <algorithm>
#include <chrono>
#include <fstream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>
#include <type_traits>

#include "robot_planner/fragment_lease.hpp"
#include "robot_planner/nl/text.hpp"
#include "robot_planner/problem_merge.hpp"

namespace robot_planner
{

using json = nlohmann::json;

// Jazzy PlanSys2 releases exist with both client constructor interfaces.
// Keep the legacy behavior where available; newer clients share this node.
template<class Client,class Node>
std::shared_ptr<Client> makeProblemExpertClient(Node &node) {
  if constexpr(std::is_default_constructible_v<Client>) return std::make_shared<Client>();
  else return std::make_shared<Client>(node.shared_from_this());
}


static std::string readFile(const std::string & path)
{
  std::ifstream in(path);
  std::ostringstream oss;
  oss << in.rdbuf();
  return oss.str();
}

// Legacy entity lists: [{"name": ..., "location": ...}] -> objects of `type` + (predicate name location).
static Fragment entitiesFragment(const std::string & source, const std::string & payload,
                                 const std::string & type, const std::string & predicate,
                                 rclcpp::Logger logger)
{
  Fragment f{source, {}, {}};
  try {
    for (const auto & e : json::parse(payload)) {
      if (!e.is_object() || !e.contains("name") || !e["name"].is_string()) {
        continue;
      }
      const auto name = nl::toLower(e["name"].get<std::string>());
      f.objects.emplace_back(name, type);
      if (!predicate.empty() && e.contains("location") && e["location"].is_string()) {
        f.facts.push_back({predicate, name, nl::toLower(e["location"].get<std::string>())});
      }
    }
  } catch (const std::exception & ex) {
    RCLCPP_WARN(logger, "%s: bad entities JSON: %s", source.c_str(), ex.what());
  }
  return f;
}

class PddlProblemAggregator : public rclcpp::Node
{
public:
  PddlProblemAggregator()
  : Node("pddl_aggregator")
  {
    domain_file_ = declare_parameter<std::string>("domain_file", "pddl/domain.pddl");
    auto fragment_topics = declare_parameter<std::vector<std::string>>(
      "fragment_topics", std::vector<std::string>{"/pddl/map", "/pddl/robot_state"});
    // Kept for older configurations: an extra fragment topic.
    const auto map_pddl_topic = declare_parameter<std::string>("map_pddl_topic", "");
    if (!map_pddl_topic.empty() &&
      std::find(fragment_topics.begin(), fragment_topics.end(), map_pddl_topic) == fragment_topics.end())
    {
      fragment_topics.push_back(map_pddl_topic);
    }
    type_map_ = parseTypeMap(declare_parameter<std::vector<std::string>>(
        "type_map", std::vector<std::string>{"zone:location", "room:location"}));
    problem_output_file_ = declare_parameter<std::string>("problem_output_file", "/tmp/problem.pddl");
    const auto publish_topic = declare_parameter<std::string>("problem_pddl_topic", "/pddl/problem");
    problem_name_ = declare_parameter<std::string>("problem_name", "");
    domain_name_ = declare_parameter<std::string>("domain_name", "");
    sync_ = declare_parameter<bool>("sync_problem_expert", true);

    if (!domain_file_.empty() && domain_file_.front() != '/') {
      try {
        domain_file_ = ament_index_cpp::get_package_share_directory("robot_planner") + "/" + domain_file_;
      } catch (const std::exception &) {
      }
    }
    domain_text_ = readFile(domain_file_);
    if (domain_text_.empty()) {
      throw std::runtime_error("cannot read domain file " + domain_file_);
    }
    domain_ = nl::parseDomain(domain_text_);
    if (domain_name_.empty()) {
      const auto pos = nl::toLower(domain_text_).find("(domain");
      std::istringstream in(pos == std::string::npos ? std::string("domain") : domain_text_.substr(pos + 7));
      in >> domain_name_;
      while (!domain_name_.empty() && domain_name_.back() == ')') {
        domain_name_.pop_back();
      }
    }
    if (problem_name_.empty()) {
      problem_name_ = "world";
    }

    for (const auto & topic : fragment_topics) {
      // Fragment sources publish latched (transient_local): a late aggregator still gets them.
      subs_.push_back(create_subscription<std_msgs::msg::String>(
          topic, rclcpp::QoS(1).reliable().transient_local(),
          [this, topic](std_msgs::msg::String::ConstSharedPtr msg) {
            fragments_[topic] = Fragment::fromPddl(topic, msg->data);
            refresh();
          }));
    }
    const auto leased_topics=declare_parameter<std::vector<std::string>>(
      "leased_fragment_topics",std::vector<std::string>{});
    for(const auto &topic:leased_topics) {
      if(topic.empty()||std::find(fragment_topics.begin(),fragment_topics.end(),topic)!=fragment_topics.end()||
         !lease_clocks_.emplace(topic,FragmentLeaseClock{}).second)
        throw std::invalid_argument("invalid or duplicate leased fragment topic");
      subs_.push_back(create_subscription<std_msgs::msg::String>(
        topic,rclcpp::QoS(1).reliable().transient_local(),
        [this,topic](std_msgs::msg::String::ConstSharedPtr msg) {
          try {
            auto lease=decodeFragmentLease(msg->data);
            expireLeases();
            const auto previous=leased_payloads_.find(topic);
            const bool unchanged=previous!=leased_payloads_.end()&&previous->second==lease.fragment;
            // A heartbeat must not parse an unchanged fragment or re-merge a large static map.
            if(unchanged) {
              if(!lease_clocks_.at(topic).accept(lease.issued,lease.until,now().nanoseconds(),steadyNow()))
                throw std::invalid_argument("stale, replayed or invalid fragment lease");
              rememberProjection(topic,lease);
              return;
            }
            auto fragment=Fragment::fromPddl(topic,lease.fragment);
            if(!lease_clocks_.at(topic).accept(lease.issued,lease.until,now().nanoseconds(),steadyNow()))
              throw std::invalid_argument("stale, replayed or invalid fragment lease");
            projection_bindings_.erase(topic);
            leased_payloads_[topic]=std::move(lease.fragment);
            fragments_[topic]=std::move(fragment);
            refresh();
            rememberProjection(topic,lease);
          } catch(const std::exception &e) {
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"fragment lease rejected: %s",e.what());
          }
        }));
    }
    if(!lease_clocks_.empty())lease_timer_=create_wall_timer(
      std::chrono::milliseconds(100),[this](){expireLeases();});
    struct Legacy { const char * param; const char * type; const char * predicate_param; const char * predicate; };
    for (const auto & l : {Legacy{"people_topic", "person", "people_predicate", "person_at"},
        Legacy{"objects_topic", "object", "objects_predicate", ""},
        Legacy{"robots_topic", "robot", "robots_predicate", "at"}})
    {
      const auto topic = declare_parameter<std::string>(l.param, "");
      const auto predicate = declare_parameter<std::string>(l.predicate_param, l.predicate);
      if (topic.empty()) {
        continue;
      }
      if(lease_clocks_.count(topic))throw std::invalid_argument("legacy topic collides with leased fragment");
      const std::string type = l.type;
      subs_.push_back(create_subscription<std_msgs::msg::String>(
          topic, 10, [this, topic, type, predicate](std_msgs::msg::String::ConstSharedPtr msg) {
            fragments_[topic] = entitiesFragment(topic, msg->data, type, predicate, get_logger());
            refresh();
          }));
    }

    if (!publish_topic.empty()) {
      problem_pub_ = create_publisher<std_msgs::msg::String>(
        publish_topic, rclcpp::QoS(1).reliable().transient_local());
    }
    for (const char * name : {"get_domain_pddl", "/pddl/get_domain"}) {
      services_.push_back(create_service<std_srvs::srv::Trigger>(name,
          [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
          std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
            res->success = true;
            res->message = domain_text_;
          }));
    }
    for (const char * name : {"get_problem_pddl", "/pddl/get_problem"}) {
      services_.push_back(create_service<std_srvs::srv::Trigger>(name,
          [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
          std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
            expireLeases();
            res->success = !merged_.pddl.empty();
            res->message = res->success ? merged_.pddl : "Problem PDDL not available yet.";
          }));
    }
    services_.push_back(create_service<std_srvs::srv::Trigger>("/pddl/get_world",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          expireLeases();
          res->success=!merged_.pddl.empty();
          if(!res->success) {res->message="Problem PDDL not available yet.";return;}
          // Domain, problem and lease metadata are read in the same callback.
          res->message=json{{"schema",1},{"domain",domain_text_},{"problem",merged_.pddl},
            {"projection_bindings",projection_bindings_}}.dump();
        }));
    if (sync_) {
      sync_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {syncProblemExpert();});
    }
    RCLCPP_INFO(get_logger(), "domain %s, %zu fragment topics", domain_name_.c_str(), fragment_topics.size());
  }

private:
  static std::int64_t steadyNow() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  void rememberProjection(const std::string &topic,const FragmentLease &lease) {
    if(lease.projection)projection_bindings_[topic]={{"issued_ns",lease.issued},
      {"valid_until_ns",lease.until},{"projection",projectionBindingJson(*lease.projection)}};
    else projection_bindings_.erase(topic);
  }
  bool pruneLeases() {
    if(lease_clocks_.empty())return false;
    const auto t=now().nanoseconds(),steady=steadyNow();
    bool changed=false;
    for(auto &[topic,clock]:lease_clocks_) {
      if(!clock.active(t,steady)) {
        changed=fragments_.erase(topic)>0||changed;
        leased_payloads_.erase(topic);
        projection_bindings_.erase(topic);
      }
    }
    return changed;
  }
  void expireLeases() {
    if(pruneLeases())refresh();
  }
  void refresh()
  {
    pruneLeases();
    std::vector<Fragment> parts;
    for (const auto & [topic, f] : fragments_) {
      parts.push_back(f);
    }
    auto merged = mergeFragments(domain_, parts, type_map_, domain_name_, problem_name_);
    if (merged.pddl == merged_.pddl) {
      return;
    }
    std::set<std::string> dropped(merged.dropped.begin(), merged.dropped.end());
    for (const auto & d : dropped) {
      if (!reported_.count(d)) {
        RCLCPP_INFO(get_logger(), "dropped %s", d.c_str());
      }
    }
    reported_ = dropped;
    merged_ = std::move(merged);
    dirty_ = true;
    if (!problem_output_file_.empty()) {
      std::ofstream(problem_output_file_) << merged_.pddl;
    }
    if (problem_pub_) {
      std_msgs::msg::String msg;
      msg.data = merged_.pddl;
      problem_pub_->publish(msg);
    }
    RCLCPP_INFO(get_logger(), "problem: %zu objects, %zu facts", merged_.objects.size(), merged_.facts.size());
  }

  void syncProblemExpert()
  {
    expireLeases();
    if (!dirty_) {
      return;
    }
    // ProblemExpertClient waits for its services forever; only use it when they are up.
    if (!probe_) {
      probe_ = create_client<plansys2_msgs::srv::AffectParam>("problem_expert/add_problem_instance");
    }
    if (!probe_->service_is_ready()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 30000, "waiting for the PlanSys2 problem expert");
      return;
    }
    if (!problem_expert_) {
      problem_expert_ = makeProblemExpertClient<plansys2::ProblemExpertClient>(*this);
    }
    std::map<std::string, std::string> objects(merged_.objects.begin(), merged_.objects.end());
    std::set<std::string> facts;
    for (const auto & f : merged_.facts) {
      facts.insert(factToString(f));
    }
    try {
      bool ok = true;
      for (const auto & [name, type] : objects) {
        if (!added_objects_.count(name)) {
          if (problem_expert_->addInstance(plansys2::Instance(name, type))) {
            added_objects_[name] = type;
          } else {
            ok = false;
          }
        }
      }
      for (const auto & f : facts) {
        if (!added_facts_.count(f)) {
          const plansys2::Predicate p(f);
          if (problem_expert_->addPredicate(p) || problem_expert_->existPredicate(p)) {
            added_facts_.insert(f);
          } else {
            ok = false;
          }
        }
      }
      for (auto it = added_facts_.begin(); it != added_facts_.end(); ) {
        if (!facts.count(*it)) {
          problem_expert_->removePredicate(plansys2::Predicate(*it));  // may already be gone (action effect)
          it = added_facts_.erase(it);
        } else {
          ++it;
        }
      }
      for (auto it = added_objects_.begin(); it != added_objects_.end(); ) {
        if (!objects.count(it->first)) {
          problem_expert_->removeInstance(plansys2::Instance(it->first, it->second));
          it = added_objects_.erase(it);
        } else {
          ++it;
        }
      }
      dirty_ = !ok;  // retry what PlanSys2 did not take
      if (!ok) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
          "problem expert rejected some instances or facts; retrying");
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "problem expert not reachable: %s", e.what());
    }
  }

  std::string domain_file_, domain_text_, domain_name_, problem_name_, problem_output_file_;
  nl::Domain domain_;
  std::map<std::string, std::string> type_map_;
  std::map<std::string, Fragment> fragments_;
  std::map<std::string, FragmentLeaseClock> lease_clocks_;
  std::map<std::string, std::string> leased_payloads_;
  std::map<std::string, json> projection_bindings_;
  MergedProblem merged_;
  std::set<std::string> reported_;
  bool sync_ = true;
  bool dirty_ = false;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_expert_;
  rclcpp::Client<plansys2_msgs::srv::AffectParam>::SharedPtr probe_;
  std::map<std::string, std::string> added_objects_;
  std::set<std::string> added_facts_;

  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> subs_;
  std::vector<rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr> services_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr problem_pub_;
  rclcpp::TimerBase::SharedPtr sync_timer_, lease_timer_;
};

}  // namespace robot_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robot_planner::PddlProblemAggregator>());
  rclcpp::shutdown();
  return 0;
}


