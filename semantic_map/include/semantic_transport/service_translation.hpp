#pragma once

#include "semantic_transport/group_context.hpp"
#include "robot_planner/nl/translator.hpp"

namespace semantic_transport {

// These values must come from current authoritative services, not from the LLM
// or fallback files. Time is in the same clock/session as the semantic snapshot.
struct ServiceWorld {
  robot_planner::nl::Domain executable;
  robot_planner::nl::ObjectList objects;
  std::vector<robot_planner::nl::Fact> positive_facts;
  Snapshot snapshot;
  Time now;
};

struct ServiceDefinition {
  GroupMacro predicates;
  std::string group_description, individual_description;
};

struct ServiceTranslationPolicy {
  std::string context_type, recipient_type;
  std::vector<ServiceDefinition> services;
  std::vector<robot_planner::nl::GoalExposureRule> exposure;
};

struct ServiceTranslationOutcome {
  robot_planner::nl::Result translation;
  // Still an intermediate recipient goal. No publication or execution here.
  std::optional<std::string> recipient_goal;
  std::string rejection;
};

using ReadServiceWorld = std::function<ServiceWorld()>;
ServiceTranslationOutcome translate_service_request(
    robot_planner::nl::GenerateFn generate,const ServiceRequest& request,
    const ServiceTranslationPolicy& policy,const ServiceWorld& initial,
    const ReadServiceWorld& read_current,robot_planner::nl::NlSpec spec,
    const std::string& speaker,const std::string& command,const std::string& language);

} // namespace semantic_transport
