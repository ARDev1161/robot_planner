#include "semantic_transport/group_context.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <regex>
#include <set>
#include <stdexcept>

namespace semantic_transport {
namespace {
bool symbol(const std::string &s) {
  return !s.empty()&&s.size()<=256&&s.front()>='a'&&s.front()<='z'&&
    std::all_of(s.begin(),s.end(),[](char c){return (c>='a'&&c<='z')||(c>='0'&&c<='9')||c=='_'||c=='-';});
}
bool same(const MapEpoch&a,const MapEpoch&b){return a.id==b.id&&a.frame==b.frame&&a.revision==b.revision;}
bool qualify(double c,double minimum){return std::isfinite(c)&&c>=minimum&&c<=1.;}
GroupContext binding(const Snapshot& snapshot,const std::vector<std::string>& relevant) {
  GroupContext out{snapshot.map,snapshot.at,std::numeric_limits<Time>::max(),{},{},relevant};
  if(snapshot.at<0||snapshot.map.id.empty()||snapshot.map.frame.empty()||!snapshot.map.revision)
    throw std::invalid_argument("invalid group context epoch/clock");
  std::set<std::string> sources;
  for(const auto& b:snapshot.batches) {
    if(!b||!sources.insert(b->source).second||!same(b->map,snapshot.map)||
       b->stamp<0||b->ttl<=0||b->stamp>std::numeric_limits<Time>::max()-b->ttl||
       snapshot.at<b->stamp||snapshot.at-b->stamp>=b->ttl)
      throw std::invalid_argument("stale or mismatched group context batch");
    if(std::binary_search(relevant.begin(),relevant.end(),b->source)) {
      out.source_versions.emplace_back(b->source,b->sequence,b->stamp,b->ttl);
      out.valid_until=std::min(out.valid_until,b->stamp+b->ttl);
    }
  }
  std::sort(out.source_versions.begin(),out.source_versions.end());
  return out;
}
void verify_binding(const GroupContext& admitted,const Snapshot& current,Time now) {
  if(admitted.relevant_sources.empty()||!std::is_sorted(admitted.relevant_sources.begin(),admitted.relevant_sources.end())||
     std::adjacent_find(admitted.relevant_sources.begin(),admitted.relevant_sources.end())!=admitted.relevant_sources.end())
    throw std::invalid_argument("invalid group context dependency binding");
  auto actual=binding(current,admitted.relevant_sources);
  if(!same(admitted.map,actual.map)||actual.source_versions!=admitted.source_versions||
     now<actual.stamp||now<admitted.stamp||now>=admitted.valid_until)
    throw std::invalid_argument("group context no longer current");
}
std::pair<std::string,std::string> single_goal(const std::string& raw) {
  if(raw.size()>1024)throw std::invalid_argument("oversize group goal");
  static const std::regex form(R"(\s*\(\s*and\s+\(\s*([a-z][a-z0-9_-]*)\s+([a-z][a-z0-9_-]*)\s*\)\s*\)\s*)");
  std::smatch match;
  if(!std::regex_match(raw,match,form))
    throw std::invalid_argument("unsupported scoped goal");
  return {match[1].str(),match[2].str()};
}

std::string expand_members(const std::string& predicate,const std::vector<std::string>& members) {
  std::string result="(and";
  for(const auto& member:members) {
    if(!symbol(member))throw std::invalid_argument("invalid member identity");
    result+=" ("+predicate+" "+member+")";
  }
  return result+")";
}

}
GroupContext group_context(const Snapshot& snapshot,const GroupConfig& config) {
  constexpr auto group_type="context_group";
  if(config.group_source.empty()||config.group_label.empty()||config.membership_predicate.empty()||
     config.member_classes.empty()||config.max_members==0||!qualify(config.minimum_confidence,0.))
    throw std::invalid_argument("invalid group configuration");
  std::set<std::string> relevant{config.group_source};
  for(const auto &rule:config.member_classes) {
    if(rule.source.empty())throw std::invalid_argument("empty group member source");
    relevant.insert(rule.source);
  }
  auto out=binding(snapshot,{relevant.begin(),relevant.end()});
  ProjectionConfig projection;
  projection.min_confidence=config.minimum_confidence;
  projection.classes=config.member_classes;
  for(const auto& c:projection.classes) if(c.pddl_type==group_type)
    throw std::invalid_argument("member class collides with group type");
  projection.classes.push_back({config.group_source,config.group_kind,config.group_label,group_type});
  auto eligible=project_pddl(snapshot,snapshot.map,projection,{});
  if(!eligible.current)return out;
  std::map<std::string,std::string> types;
  for(const auto& object:eligible.fragment.objects)types.emplace(object.first,object.second);
  std::map<std::string,std::set<std::string>> members;
  std::set<std::string> invalid;
  for(const auto& b:snapshot.batches) if(b->source==config.group_source)
    for(const auto& r:b->relations) if(r.predicate==config.membership_predicate) {
      auto g=types.find(r.subject),m=types.find(r.target);
      if(g==types.end()||g->second!=group_type)continue;
      if(m==types.end()||m->second==group_type||!qualify(r.confidence,config.minimum_confidence)) {
        invalid.insert(r.subject);continue;
      }
      if(!members[r.subject].insert(r.target).second)invalid.insert(r.subject);
    }
  for(const auto& [group,roster]:members)
    if(!roster.empty()&&roster.size()<=config.max_members&&!invalid.count(group))out.groups.emplace(group,std::vector<std::string>(roster.begin(),roster.end()));
  return out;
}
GroupContext admit_group_request(const GroupContext& available,
    const std::string& group_id,const std::string& translation_alias,
    std::optional<std::size_t> expected_members) {
  if(!symbol(group_id)||!symbol(translation_alias)||translation_alias=="and"||translation_alias=="none")
    throw std::invalid_argument("invalid request group identity");
  const auto found=available.groups.find(group_id);
  if(found==available.groups.end()||found->second.empty())
    throw std::invalid_argument("request group not resolved");
  if(expected_members&&*expected_members!=found->second.size())
    throw std::invalid_argument("request count conflicts with resolved group");
  auto admitted=available;
  admitted.groups.clear();
  admitted.groups.emplace(translation_alias,found->second);
  return admitted;
}
std::string lower_group_goal(const std::string& raw,const GroupMacro& macro,
                             const GroupContext& admitted,const Snapshot& current,Time now) {
  if(!symbol(macro.macro_predicate)||!symbol(macro.member_predicate)||macro.macro_predicate==macro.member_predicate)
    throw std::invalid_argument("invalid group macro configuration");
  verify_binding(admitted,current,now);
  const auto [predicate,target]=single_goal(raw);
  if(predicate!=macro.macro_predicate)
    throw std::invalid_argument("unsupported group goal");
  auto group=admitted.groups.find(target);
  if(group==admitted.groups.end()||group->second.empty())throw std::invalid_argument("unknown/empty group");
  return expand_members(macro.member_predicate,group->second);
}

ServiceRequest admit_service_group(const GroupContext& available,
    const std::string& group_id,const std::string& translation_alias,
    std::optional<std::size_t> expected_members) {
  return {RecipientScope::group,
    admit_group_request(available,group_id,translation_alias,expected_members),group_id};
}
ServiceRequest admit_service_individual(const Snapshot& snapshot,
    const std::vector<ClassRule>& member_classes,double minimum_confidence,
    const std::string& resolved_id) {
  if(!symbol(resolved_id)||member_classes.empty()||!qualify(minimum_confidence,0.))
    throw std::invalid_argument("invalid individual request");
  std::set<std::string> sources;
  for(const auto& rule:member_classes) {
    if(rule.source.empty())throw std::invalid_argument("empty individual member source");
    sources.insert(rule.source);
  }
  auto admitted=binding(snapshot,{sources.begin(),sources.end()});
  ProjectionConfig projection;
  projection.min_confidence=minimum_confidence;
  projection.classes=member_classes;
  const auto eligible=project_pddl(snapshot,snapshot.map,projection,{});
  if(!eligible.current||std::none_of(eligible.fragment.objects.begin(),eligible.fragment.objects.end(),
    [&](const auto& object){return object.first==resolved_id;}))
    throw std::invalid_argument("individual request target not resolved");
  admitted.groups.emplace(resolved_id,std::vector<std::string>{resolved_id});
  return {RecipientScope::individual,std::move(admitted),resolved_id};
}
void validate_service_request(const ServiceRequest& request,const Snapshot& current,Time now) {
  verify_binding(request.binding,current,now);
  if(request.binding.source_versions.empty()||request.binding.groups.size()!=1)
    throw std::invalid_argument("request must bind exactly one sourced recipient scope");
  const auto& [id,roster]=*request.binding.groups.begin();
  if(!symbol(id)||roster.empty())
    throw std::invalid_argument("missing request recipient");
  std::set<std::string> members;
  for(const auto& member:roster)
    if(!symbol(member)||!members.insert(member).second)
      throw std::invalid_argument("invalid or duplicate request recipient");
  if(request.scope==RecipientScope::individual&&(roster.size()!=1||roster.front()!=id))
    throw std::invalid_argument("individual binding is not a single target");
  if(request.scope!=RecipientScope::group&&request.scope!=RecipientScope::individual)
    throw std::invalid_argument("invalid request scope");
}
ServiceRequest rebind_equivalent_service_request(const ServiceRequest& original,
    const GroupConfig& config,const Snapshot& current,Time now) {
  if(!symbol(original.resolved_target)||original.binding.groups.size()!=1||
     !same(original.binding.map,current.map)||current.at<original.binding.stamp||now<current.at)
    throw std::invalid_argument("cannot rebind original service recipient");
  const auto& [alias,roster]=*original.binding.groups.begin();
  if(roster.empty())throw std::invalid_argument("missing original roster");
  ServiceRequest refreshed;
  if(original.scope==RecipientScope::group)
    refreshed=admit_service_group(group_context(current,config),original.resolved_target,alias,roster.size());
  else if(original.scope==RecipientScope::individual)
    refreshed=admit_service_individual(current,config.member_classes,config.minimum_confidence,original.resolved_target);
  else throw std::invalid_argument("invalid service scope");
  validate_service_request(refreshed,current,now);
  if(refreshed.binding.groups!=original.binding.groups||
     refreshed.binding.relevant_sources!=original.binding.relevant_sources||
     refreshed.binding.source_versions.size()!=original.binding.source_versions.size())
    throw std::invalid_argument("recipient roster or identity dependencies changed");
  for(std::size_t i=0;i<original.binding.source_versions.size();++i) {
    const auto &[name,seq,stamp,ttl]=original.binding.source_versions[i];
    const auto &[next_name,next_seq,next_stamp,next_ttl]=refreshed.binding.source_versions[i];
    if(name!=next_name||next_seq<seq||next_stamp<stamp||
       (next_seq==seq&&(next_stamp!=stamp||next_ttl!=ttl)))
      throw std::invalid_argument("recipient source rewound or reused a version");
  }
  return refreshed;
}
std::string lower_service_goal(const std::string& raw,const std::vector<GroupMacro>& services,
    const ServiceRequest& request,const Snapshot& current,Time now) {
  validate_service_request(request,current,now);
  const auto [predicate,target]=single_goal(raw);
  const auto& [id,roster]=*request.binding.groups.begin();
  if(id!=target||roster.empty())
    throw std::invalid_argument("goal changes resolved recipient");
  std::set<std::string> predicates;
  const GroupMacro* selected=nullptr;
  for(const auto& service:services) {
    if(!symbol(service.macro_predicate)||!symbol(service.member_predicate)||
       !predicates.insert(service.macro_predicate).second||
       !predicates.insert(service.member_predicate).second)
      throw std::invalid_argument("ambiguous service policy");
    if((request.scope==RecipientScope::group&&predicate==service.macro_predicate)||
       (request.scope==RecipientScope::individual&&predicate==service.member_predicate))
      selected=&service;
  }
  if(!selected)
    throw std::invalid_argument("goal changes recipient scope or unsupported service");
  if(request.scope==RecipientScope::group)
    return expand_members(selected->member_predicate,roster);
  if(roster.size()!=1||roster.front()!=target)
    throw std::invalid_argument("individual binding is not a single target");
  return "(and ("+predicate+" "+target+"))";
}
}

