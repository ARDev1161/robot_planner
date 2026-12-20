// Merge PDDL problem fragments from several sources into one problem that the domain accepts.
//
// Each source (the map, the robot's own state, people, ...) contributes objects and
// :init facts. Object types are mapped onto domain types (e.g. zone -> location); objects
// whose type the domain does not know are dropped, and so is every fact whose predicate,
// arity or argument types do not match the domain. Goals in fragments are ignored: goals
// come from goal_gateway.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "robot_planner/nl/pddl.hpp"

namespace robot_planner
{

struct Fragment
{
  std::string source;               // e.g. the topic it came from
  nl::ObjectList objects;
  std::vector<nl::Fact> facts;

  static Fragment fromPddl(const std::string & source, const std::string & text);
};

struct MergedProblem
{
  nl::ObjectList objects;            // name, domain type
  std::vector<nl::Fact> facts;
  std::vector<std::string> dropped;  // why each object / fact was left out
  std::string pddl;                  // complete problem text, goal "(and)"
};

MergedProblem mergeFragments(const nl::Domain & domain, const std::vector<Fragment> & fragments,
                             const std::map<std::string, std::string> & type_map,
                             const std::string & domain_name, const std::string & problem_name);

// "zone:location" -> {"zone", "location"}; entries without ':' are ignored.
std::map<std::string, std::string> parseTypeMap(const std::vector<std::string> & entries);

std::string factToString(const nl::Fact & fact);

}  // namespace robot_planner
