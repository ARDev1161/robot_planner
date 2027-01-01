#include "semantic_transport/service_translation.hpp"

#include <algorithm>
#include <stdexcept>

namespace semantic_transport {
namespace {
namespace nl=robot_planner::nl;

nl::TranslationView request_view(const ServiceRequest& request,const ServiceTranslationPolicy& policy,
                                 const ServiceWorld& world,const std::string& speaker) {
  validate_service_request(request,world.snapshot,world.now);
  if(policy.services.empty()||policy.recipient_type.empty()||
    (policy.recipient_type!="object"&&!world.executable.types.count(policy.recipient_type)))
    throw std::invalid_argument("invalid service translation policy");
  const auto& [target,roster]=*request.binding.groups.begin();
  const auto qualified_type=[&](const std::string& id) {
    auto it=std::find_if(world.objects.begin(),world.objects.end(),
      [&](const auto& object){return object.first==id;});
    return it!=world.objects.end()&&world.executable.isSubtype(it->second,policy.recipient_type);
  };
  for(const auto& id:roster)
    if(!qualified_type(id))throw std::invalid_argument("recipient absent or retyped in current PDDL");
  if(!speaker.empty()&&!qualified_type(speaker))
    throw std::invalid_argument("speaker absent or retyped in current PDDL");

  std::vector<nl::VirtualGoal> goals;
  std::set<std::string> service_predicates;
  for(const auto& service:policy.services) {
    goals.push_back({service.predicates.macro_predicate,service.group_description,{}});
    goals.push_back({service.predicates.member_predicate,service.individual_description,policy.recipient_type});
    service_predicates.insert(service.predicates.macro_predicate);
    service_predicates.insert(service.predicates.member_predicate);
  }
  for(const auto& rule:policy.exposure)
    if(!service_predicates.count(rule.predicate))
      throw std::invalid_argument("non-service goal in service policy");
  const auto aliases=request.scope==RecipientScope::group?std::vector<std::string>{target}:std::vector<std::string>{};
  auto view=nl::make_translation_view(world.executable,world.objects,policy.context_type,goals,aliases);
  if(request.scope==RecipientScope::group)view.roster=request.binding.groups;
  view.speaker=speaker;
  view=nl::restrict_translation_goals(std::move(view),policy.exposure,world.positive_facts);
  return view;
}

bool available_for_scope(const nl::TranslationView& view,const ServiceTranslationPolicy& policy,
                         RecipientScope scope) {
  for(const auto& service:policy.services) {
    const auto& predicate=scope==RecipientScope::group?
      service.predicates.macro_predicate:service.predicates.member_predicate;
    if(view.domain.achievable.count(predicate))return true;
  }
  return false;
}
} // namespace

ServiceTranslationOutcome translate_service_request(
    robot_planner::nl::GenerateFn generate,const ServiceRequest& request,
    const ServiceTranslationPolicy& policy,const ServiceWorld& initial,
    const ReadServiceWorld& read_current,robot_planner::nl::NlSpec spec,
    const std::string& speaker,const std::string& command,const std::string& language,
    const std::optional<ServiceEquivalencePolicy>& equivalent) {
  ServiceTranslationOutcome outcome;
  try {
    if(!generate||!read_current)throw std::invalid_argument("missing service runtime");
    if(equivalent&&(!equivalent->stable_identity_within_epoch||equivalent->max_elapsed_ns<=0||
        equivalent->max_elapsed_ns>60'000'000'000LL))
      throw std::invalid_argument("equivalent refresh requires explicit stable identity and bounded request age");
    // No external type remapping or persisted aliases are allowed in this
    // request-bound view. The real aggregate already provides domain types.
    if(!spec.type_map.empty())throw std::invalid_argument("service view requires authoritative domain types");
    auto view=request_view(request,policy,initial,speaker);
    if(!available_for_scope(view,policy,request.scope))
      throw std::invalid_argument("no available service for request scope");
    robot_planner::nl::Translator translator(std::move(generate),std::move(view),std::move(spec),"",language,1);
    outcome.translation=translator.translate(command);
    if(outcome.translation.kind!="goal")return outcome;
    // The refresh callback is mandatory on a positive candidate, not a
    // snapshot captured in advance. Never lower against the original world.
    auto current=read_current();
    if(current.now<initial.now||current.snapshot.at<initial.snapshot.at)
      throw std::invalid_argument("service world clock moved backward");
    auto admitted=request;
    if(equivalent) {
      if(current.now-initial.now>equivalent->max_elapsed_ns)
        throw std::invalid_argument("equivalent refresh request age exceeded");
      try {
        validate_service_request(admitted,current.snapshot,current.now);
      } catch(const std::invalid_argument&) {
        // Never reuse old observations/leases. This optional path is only
        // an independent re-resolution in an identical symbolic world.
        if(initial.domain_identity.empty()||initial.domain_identity!=current.domain_identity||
           std::set<nl::Fact>(initial.positive_facts.begin(),initial.positive_facts.end())!=
             std::set<nl::Fact>(current.positive_facts.begin(),current.positive_facts.end())||
           std::set<std::pair<std::string,std::string>>(initial.objects.begin(),initial.objects.end())!=
             std::set<std::pair<std::string,std::string>>(current.objects.begin(),current.objects.end()))
          throw std::invalid_argument("symbolic world changed; cannot refresh request");
        admitted=rebind_equivalent_service_request(request,equivalent->resolver,current.snapshot,current.now);
        outcome.semantic_refresh=admitted.binding.source_versions!=request.binding.source_versions;
      }
    }
    auto current_view=request_view(admitted,policy,current,speaker);
    const auto grammar=robot_planner::nl::buildGrammar(current_view.domain,current_view.objects,true,1);
    const std::map<std::string,std::string> objects(current_view.objects.begin(),current_view.objects.end());
    const auto validated=robot_planner::nl::validate_strict(outcome.translation.goal,current_view.domain,
      objects,grammar.goalPredicates);
    if(!validated.goal||*validated.goal=="NONE")
      throw std::invalid_argument("candidate no longer valid in current service vocabulary");
    std::vector<GroupMacro> macros;
    for(const auto& service:policy.services)macros.push_back(service.predicates);
    outcome.recipient_goal=lower_service_goal(*validated.goal,macros,admitted,current.snapshot,current.now);
    outcome.admitted_request=std::move(admitted);
  } catch(const std::exception& e) {
    outcome.rejection=e.what();
    outcome.translation.kind="invalid";
    outcome.translation.goal.clear();
    outcome.recipient_goal.reset();
    outcome.admitted_request.reset();
    outcome.semantic_refresh=false;
  }
  return outcome;
}
} // namespace semantic_transport

