#pragma once

#include "semantic_transport/store.hpp"
#include "robot_planner/problem_merge.hpp"

namespace semantic_transport {

// Explicit consumer policy, independent of the observation store.
// A source may supply a label but only this allowlist can turn it into a type.
struct ClassRule {
  std::string source;
  Kind kind;
  std::string label;
  std::string pddl_type;
};
struct RelationRule {
  std::string source;
  std::string predicate;
  std::string pddl_predicate;
  bool single_target = false;
};
struct ProjectionConfig {
  std::vector<ClassRule> classes;
  std::vector<RelationRule> relations;
  double min_confidence = .8;
};
struct Projection {
  bool current = false;
  robot_planner::Fragment fragment{"semantic_map",{},{}};
  std::vector<std::string> dropped;
};

// external_objects are authoritative IDs declared by the map/capability fragments.
// No entity names are synthesized or guessed. Source relations must reference
// admitted IDs; the existing aggregator performs the final domain type check.
Projection project_pddl(const Snapshot &snapshot, const MapEpoch &expected,
    const ProjectionConfig &config, const robot_planner::nl::ObjectList &external_objects);

}  // namespace semantic_transport
