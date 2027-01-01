#pragma once
#include "semantic_transport/pddl_projection.hpp"
#include <tuple>
#include <optional>

namespace semantic_transport {
// Separate consumer-side goal context. No grouping, perception or inference
// is performed in either the canonical store or this adapter.
struct GroupConfig {
  std::string group_source, group_label, membership_predicate;
  std::vector<ClassRule> member_classes;
  double minimum_confidence{.8};
  Kind group_kind{Kind::other};
  std::size_t max_members{64};
};
struct GroupContext {
  MapEpoch map;
  Time stamp{},valid_until{};
  std::vector<std::tuple<std::string,std::uint64_t,Time,Time>> source_versions;
  std::map<std::string,std::vector<std::string>> groups;
  // The configured sources that can affect membership or eligible identities.
  std::vector<std::string> relevant_sources;
};
struct GroupMacro {
  std::string macro_predicate, member_predicate;
};
GroupContext group_context(const Snapshot& snapshot,const GroupConfig& config);
// Request resolver supplies the selected physical group id and, if the
// command explicitly specifies one, the expected cardinality. The
// translation alias is local to this request, not a world entity.
GroupContext admit_group_request(const GroupContext& available,
    const std::string& group_id,const std::string& translation_alias,
    std::optional<std::size_t> expected_members = std::nullopt);
// Lower a single configured group-goal macro only if the admitted map and
// source-version binding is still current. The actual PDDL validator and
// planner must then validate the expanded goal against the execution domain.
std::string lower_group_goal(const std::string& raw,const GroupMacro& macro,
                             const GroupContext& admitted,const Snapshot& current,Time now);
// A resolver independently selects a group or individual before inference.
// The model can select a configured service, never redirect the recipient.
enum class RecipientScope { group, individual };
struct ServiceRequest {
  RecipientScope scope;
  GroupContext binding;
  std::string resolved_target{}; // original physical group or individual, never model alias
};
ServiceRequest admit_service_group(const GroupContext& available,
    const std::string& group_id,const std::string& translation_alias,
    std::optional<std::size_t> expected_members = std::nullopt);
ServiceRequest admit_service_individual(const Snapshot& snapshot,
    const std::vector<ClassRule>& member_classes,double minimum_confidence,
    const std::string& resolved_id);
// Check one admitted request before using it as an inference context.
void validate_service_request(const ServiceRequest& request,const Snapshot& current,Time now);
// Re-resolve the original target from an independently current snapshot;
// this only checks identity/roster and source continuity. The caller must
// also prove stable identity semantics and equality of the symbolic world.
ServiceRequest rebind_equivalent_service_request(const ServiceRequest& original,
    const GroupConfig& config,const Snapshot& current,Time now);
std::string lower_service_goal(const std::string& raw,const std::vector<GroupMacro>& services,
    const ServiceRequest& request,const Snapshot& current,Time now);
}


