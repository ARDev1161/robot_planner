// One-shot live service translation probe. No publisher, no execution.
// The request is supplied by a separate trusted resolver, not by the model.
#include "semantic_transport/service_translation.hpp"
#include "semantic_transport/wire.hpp"
#include "robot_planner/nl/llama_chat_client.hpp"
#include "robot_planner/nl/gbnf.hpp"
#include "robot_planner/fragment_lease.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>

namespace {
using namespace semantic_transport;
namespace nl=robot_planner::nl;
using Json=nlohmann::json;
using Trigger=std_srvs::srv::Trigger;

Json read_json(const char* path) {
  std::ifstream in(path,std::ios::binary);
  if(!in)throw std::invalid_argument("cannot read request/profile");
  std::string text;char buf[4096];
  while(in.read(buf,sizeof(buf))||in.gcount()) {
    if(text.size()+static_cast<std::size_t>(in.gcount())>batch_wire_limit)
      throw std::invalid_argument("oversize request/profile");
    text.append(buf,static_cast<std::size_t>(in.gcount()));
  }
  if(!in.eof())throw std::invalid_argument("request/profile read failed");
  return Json::parse(text);
}
std::uint64_t natural(const Json& j) {
  if(j.is_number_unsigned())return j.get<std::uint64_t>();
  if(j.is_number_integer()&&j.get<std::int64_t>()>=0)return j.get<std::uint64_t>();
  throw std::invalid_argument("nonnegative integer required");
}
Time time_ns(const Json& j) {
  auto v=natural(j);
  if(v>static_cast<std::uint64_t>(std::numeric_limits<Time>::max()))
    throw std::invalid_argument("timestamp overflow");
  return static_cast<Time>(v);
}
Kind kind(const std::string& s) {
  if(s=="person")return Kind::person;
  if(s=="robot")return Kind::robot;
  if(s=="object")return Kind::object;
  if(s=="other")return Kind::other;
  if(s=="sound_source")return Kind::sound_source;
  throw std::invalid_argument("unknown class");
}
GroupConfig parse_group(const Json& j) {
  GroupConfig c{j.at("source"),j.at("label"),j.at("membership_predicate"),{},j.at("min_confidence")};
  for(const auto& r:j.at("member_classes"))
    c.member_classes.push_back({r.at("source"),kind(r.at("kind")),r.at("label"),r.at("pddl_type")});
  return c;
}
ServiceTranslationPolicy parse_policy(const Json& j) {
  ServiceTranslationPolicy policy{j.at("context_type"),j.at("recipient_type"),{},{}};
  for(const auto& service:j.at("services"))
    policy.services.push_back({{service.at("group_predicate"),service.at("individual_predicate")},
      service.at("group_description"),service.at("individual_description")});
  for(const auto& rule:j.at("goal_exposure"))
    policy.exposure.push_back({rule.at("predicate"),rule.at("required_facts").get<std::vector<nl::Fact>>()});
  return policy;
}
Json epoch(const MapEpoch& m) {return {{"id",m.id},{"revision",m.revision},{"frame",m.frame}};}
using Versions=std::vector<std::tuple<std::string,std::uint64_t,Time,Time>>;
Versions versions(const Snapshot& snapshot,const std::set<std::string>& relevant) {
  Versions out;
  for(const auto& b:snapshot.batches)
    if(relevant.count(b->source))out.emplace_back(b->source,b->sequence,b->stamp,b->ttl);
  std::sort(out.begin(),out.end());
  return out;
}
struct ReadWorld {
  ServiceWorld world;
  std::string domain,problem;
  Json projection_binding=nullptr;
};
class LiveReader {
public:
  LiveReader(rclcpp::Node::SharedPtr node,std::set<std::string> relevant,std::string required_topic,
             std::vector<std::string> required_sources)
  : node_(std::move(node)),relevant_(std::move(relevant)),required_topic_(std::move(required_topic)),
    required_sources_(std::move(required_sources)) {
    if(required_topic_.empty()!=required_sources_.empty())
      throw std::invalid_argument("versioned projection topic and required sources must be configured together");
    snapshot_=node_->create_client<Trigger>("/semantic_map/get_planning_snapshot");
    if(required_topic_.empty()) {
      domain_=node_->create_client<Trigger>("/pddl/get_domain");
      problem_=node_->create_client<Trigger>("/pddl/get_problem");
    } else {
      world_=node_->create_client<Trigger>("/pddl/get_world");
    }
  }
  ReadWorld read() {
    const auto before=decode_snapshot(call(snapshot_));
    std::string domain,problem;
    Json metadata=nullptr;
    if(world_) {
      const auto aggregate=Json::parse(call(world_));
      if(aggregate.at("schema")!=1)throw std::invalid_argument("unsupported aggregate world schema");
      domain=aggregate.at("domain");problem=aggregate.at("problem");
      const auto &bindings=aggregate.at("projection_bindings");
      if(!bindings.contains(required_topic_))
        throw std::invalid_argument("versioned semantic projection missing or expired");
      metadata=bindings.at(required_topic_);
    } else {
      domain=call(domain_);problem=call(problem_);
    }
    auto after=decode_snapshot(call(snapshot_));
    if(epoch(before.map)!=epoch(after.map)||after.at<before.at||
       versions(before,relevant_)!=versions(after,relevant_))
      throw std::invalid_argument("map or request sources changed during aggregate read");
    const auto now=node_->now().nanoseconds();
    if(world_) {
      const auto issued=robot_planner::leaseTime(metadata.at("issued_ns"));
      const auto until=robot_planner::leaseTime(metadata.at("valid_until_ns"));
      const auto binding=robot_planner::parseProjectionBinding(metadata.at("projection"),issued,until);
      if(issued>now||now>=until||binding.map_id!=after.map.id||binding.frame!=after.map.frame||
         binding.map_revision!=after.map.revision)
        throw std::invalid_argument("semantic projection lease or map epoch not current");
      const std::set<std::string> sources(binding.sources.begin(),binding.sources.end());
      for(const auto &name:required_sources_) {
        if(!sources.count(name)||std::none_of(binding.source_versions.begin(),binding.source_versions.end(),
             [&](const auto &v){return std::get<0>(v)==name;}))
          throw std::invalid_argument("required projection source absent");
      }
      if(binding.source_versions!=versions(before,sources)||binding.source_versions!=versions(after,sources))
        throw std::invalid_argument("aggregate projection source versions differ from live map");
    }
    const auto part=nl::parseProblemPart(problem);
    auto parsed=nl::parseDomain(domain);
    if(part.objects.empty()||parsed.predicates.empty())
      throw std::invalid_argument("invalid or empty live aggregate");
    return {{std::move(parsed),part.objects,part.facts,std::move(after),now},
      std::move(domain),std::move(problem),std::move(metadata)};
  }
private:
  std::string call(const rclcpp::Client<Trigger>::SharedPtr& client) {
    if(!client->wait_for_service(std::chrono::seconds(5)))
      throw std::runtime_error(std::string("authoritative service unavailable: ")+client->get_service_name());
    auto future=client->async_send_request(std::make_shared<Trigger::Request>());
    if(rclcpp::spin_until_future_complete(node_,future,std::chrono::seconds(2))!=rclcpp::FutureReturnCode::SUCCESS) {
      client->remove_pending_request(future);
      throw std::runtime_error(std::string("authoritative service timeout: ")+client->get_service_name());
    }
    auto answer=future.get();
    if(!answer->success||answer->message.empty()||answer->message.size()>snapshot_wire_limit)
      throw std::runtime_error("authoritative service refused or invalid result");
    return answer->message;
  }
  rclcpp::Node::SharedPtr node_;
  std::set<std::string> relevant_;
  std::string required_topic_;
  std::vector<std::string> required_sources_;
  rclcpp::Client<Trigger>::SharedPtr snapshot_,domain_,problem_,world_;
};

ServiceRequest admit(const Json& req,const GroupConfig& cfg,const ServiceWorld& world) {
  if(req.at("schema")!=1||req.at("map")!=epoch(world.snapshot.map))
    throw std::invalid_argument("resolver map epoch differs");
  const auto issued=time_ns(req.at("issued_ns"));
  if(issued>world.now||world.now-issued>30'000'000'000LL)
    throw std::invalid_argument("stale resolver request");
  ServiceRequest admitted;
  if(req.at("scope")=="group") {
    std::optional<std::size_t> count;
    if(req.contains("expected_members")&&!req.at("expected_members").is_null()) {
      const auto n=natural(req.at("expected_members"));
      if(n>cfg.max_members)throw std::invalid_argument("invalid recipient count");
      count=static_cast<std::size_t>(n);
    }
    admitted=admit_service_group(group_context(world.snapshot,cfg),req.at("target"),req.at("alias"),count);
  } else if(req.at("scope")=="individual") {
    if(req.contains("expected_members")||req.contains("alias"))
      throw std::invalid_argument("group-only fields on individual request");
    admitted=admit_service_individual(world.snapshot,cfg.member_classes,cfg.minimum_confidence,req.at("target"));
  } else throw std::invalid_argument("unresolved recipient scope");
  if(req.at("source_versions")!=Json(admitted.binding.source_versions))
    throw std::invalid_argument("resolver binding is no longer current");
  validate_service_request(admitted,world.snapshot,world.now);
  return admitted;
}
} // namespace

int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  Json output={{"executable",false},{"recipient_goal",nullptr}};
  int code=0;
  const bool curl_ok=curl_global_init(CURL_GLOBAL_DEFAULT)==CURLE_OK;
  try {
    if(argc!=3||!curl_ok)throw std::invalid_argument("usage: semantic_service_probe PROFILE.json REQUEST.json");
    const auto config=read_json(argv[1]),req=read_json(argv[2]);
    const auto cfg=parse_group(config.at("group"));
    const auto policy=parse_policy(config.at("translation"));
    std::set<std::string> relevant;
    for(const auto& c:cfg.member_classes)relevant.insert(c.source);
    if(req.at("scope")=="group")relevant.insert(cfg.group_source);
    auto node=std::make_shared<rclcpp::Node>("semantic_service_probe");
    LiveReader reader(node,relevant,config.value("required_projection_topic",std::string{}),
      config.value("required_projection_sources",std::vector<std::string>{}));
    auto initial=reader.read();
    auto request=admit(req,cfg,initial.world);
    const auto& llm=config.at("llm");
    const auto context=natural(llm.at("context_tokens"));
    if(context==0||context>static_cast<std::uint64_t>(std::numeric_limits<int>::max()))
      throw std::invalid_argument("explicit bounded model context required");
    nl::LlamaChatClient client(llm.at("url"),llm.at("timeout"),static_cast<int>(context),
      llm.value("extra",Json::object()),llm.value("qwen_no_think",false));
    ReadWorld latest=initial;
    auto generate=[&](const auto& messages,const auto& grammar,int n){
      return client.generate(messages,nl::normalize_gbnf_rule_names(grammar),n);
    };
    auto refresh=[&](){latest=reader.read();return latest.world;};
    const auto spec=nl::NlSpec::fromJson(config.value("nl_spec",Json::object()));
    const auto outcome=translate_service_request(generate,request,policy,initial.world,refresh,
      spec,req.value("speaker",std::string{}),req.at("text"),config.value("language",std::string("en")));
    output["translation"]=outcome.translation.toJson();
    output["rejection"]=outcome.rejection;
    if(outcome.recipient_goal) {
      output["recipient_goal"]=*outcome.recipient_goal;
      output["domain"]=latest.domain;output["problem"]=latest.problem;
      output["map"]=epoch(latest.world.snapshot.map);
      output["source_versions"]=request.binding.source_versions;
      output["admitted_recipients"]=request.binding.groups.begin()->second;
      output["snapshot_ns"]=latest.world.snapshot.at;
      if(!latest.projection_binding.is_null())output["projection_binding"]=latest.projection_binding;
      output["valid_until_ns"]=request.binding.valid_until;
    }
  } catch(const std::exception& e) {
    output["rejection"]=e.what();code=1;
  }
  std::cout<<output.dump()<<'\n';
  if(curl_ok)curl_global_cleanup();
  rclcpp::shutdown();
  return code;
}

