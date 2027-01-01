#pragma once

#include "robot_planner/nl/pddl.hpp"

#include <stdexcept>

namespace robot_planner::nl
{

// One request's explicitly admitted, translator-only vocabulary. The caller
// must still lower virtual goals and validate against the execution domain.
struct VirtualGoal
{
  std::string predicate;
  std::string description;
  // Empty uses the isolated context type; otherwise an existing executable type.
  std::string parameter_type{};
};

struct TranslationView
{
  Domain domain;
  ObjectList objects;
  std::map<std::string, std::vector<std::string>> roster{};
  std::string speaker{};
};

inline TranslationView make_translation_view(
  const Domain & executable, const ObjectList & objects,
  const std::string & context_type, const std::vector<VirtualGoal> & goals,
  const std::vector<std::string> & admitted_ids)
{
  const auto symbol = [](const std::string & s) {
      if (s.empty() || s.size() > 256 || s.front() < 'a' || s.front() > 'z') {
        return false;
      }
      for (char c : s) {
        if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-')) {
          return false;
        }
      }
      return true;
    };
  if (!symbol(context_type) || context_type == "object" ||
    executable.types.count(context_type) || !executable.translation_only_types.empty())
  {
    throw std::invalid_argument("invalid/colliding context type");
  }
  for (const auto & [name, params] : executable.predicates) {
    for (const auto & p : params) {
      if (p.type == context_type) {
        throw std::invalid_argument("context type used by executable predicate");
      }
    }
  }
  TranslationView view{executable, objects};
  view.domain.types.emplace(context_type, "object");
  view.domain.translation_only_types.insert(context_type);
  std::set<std::string> names;
  for (const auto & [id, type] : objects) {
    if (!symbol(id) || type == context_type || !names.insert(id).second) {
      throw std::invalid_argument("invalid/colliding executable object");
    }
  }
  for (const auto & goal : goals) {
    if (!symbol(goal.predicate) || goal.predicate == "and" || goal.predicate == "none" ||
      view.domain.predicates.count(goal.predicate) || names.count(goal.predicate))
    {
      throw std::invalid_argument("invalid/colliding virtual predicate");
    }
    const auto type = goal.parameter_type.empty() ? context_type : goal.parameter_type;
    if (type != context_type && type != "object" && !executable.types.count(type)) {
      throw std::invalid_argument("unknown virtual predicate parameter type");
    }
    view.domain.predicates.emplace(goal.predicate, std::vector<Param>{{"?target", type}});
    view.domain.achievable.insert(goal.predicate);
    view.domain.descriptions.emplace(goal.predicate, goal.description);
  }
  for (const auto & id : admitted_ids) {
    if (!symbol(id) || !names.insert(id).second || view.domain.predicates.count(id) || id == "and") {
      throw std::invalid_argument("invalid/colliding context identity");
    }
    view.objects.emplace_back(id, context_type);
  }
  return view;
}

// Capability profiles supply explicit goal rules, not action-name heuristics.
// Each rule is a conjunction of grounded positive facts. Multiple rules for
// one predicate are alternatives (e.g. either qualified manipulator).
struct GoalExposureRule
{
  std::string predicate;
  std::vector<Fact> required_facts;
};

inline TranslationView restrict_translation_goals(
  TranslationView view, const std::vector<GoalExposureRule> & rules,
  const std::vector<Fact> & current_positive_facts)
{
  const std::set<Fact> facts(current_positive_facts.begin(), current_positive_facts.end());
  std::set<std::string> allowed;
  for (const auto & rule : rules) {
    if (!view.domain.achievable.count(rule.predicate) || !view.domain.predicates.count(rule.predicate)) {
      throw std::invalid_argument("goal policy refers to a non-achievable predicate");
    }
    bool present = true;
    for (const auto & required : rule.required_facts) {
      if (required.empty()) {
        throw std::invalid_argument("empty capability fact");
      }
      present = present && facts.count(required) != 0;
    }
    if (present) {
      allowed.insert(rule.predicate);
    }
  }
  view.domain.achievable = std::move(allowed);
  return view;
}

// Existing validation normalizes duplicate atoms and retains the last of
// mutually exclusive goals. For new request-bound flows, never silently
// discard conflicting requirements.
inline Validation validate_strict(
  const std::string & goal, const Domain & domain,
  const std::map<std::string, std::string> & objects,
  const std::vector<std::string> & goal_predicates)
{
  auto result = validate(goal, domain, objects, goal_predicates);
  if (!result.notes.empty()) {
    result.goal.reset();
  }
  return result;
}
}  // namespace robot_planner::nl
