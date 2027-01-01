// PDDL helpers for turning operator phrases into goals: domain/problem parsing, an EBNF
// grammar of every goal the domain allows, and validation of a generated goal.
#pragma once

#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace robot_planner::nl
{

// Objects in declaration order: (name, type).
using ObjectList = std::vector<std::pair<std::string, std::string>>;

struct Param
{
  std::string var;
  std::string type;
};

struct Domain
{
  std::map<std::string, std::string> types;                     // type -> parent
  std::map<std::string, std::vector<Param>> predicates;
  std::set<std::string> achievable;                             // in some positive action effect
  std::map<std::string, std::string> descriptions;              // comment lines above a predicate
  // Argument positions (1-based) that identify a single value: some action deletes
  // (p ..a.. x) and adds (p ..a.. y), so goals (p a x) and (p a y) cannot hold together.
  std::map<std::string, std::vector<std::size_t>> functional;
  std::vector<std::string> actions;                             // action names, in order

  // Only for translator-only views; never part of the executable domain.
  std::set<std::string> translation_only_types;

  bool isSubtype(std::string type, const std::string & parent) const;
};

Domain parseDomain(const std::string & text);
ObjectList parseProblemObjects(const std::string & text);

// Ground facts of a problem's :init, e.g. {"at", "robot", "zone_3"} (atoms lower-cased).
using Fact = std::vector<std::string>;
std::vector<Fact> parseProblemInit(const std::string & text);

// Objects and :init facts of a PDDL problem, or of bare "(:objects ...) (:init ...)"
// sections without the define wrapper.
struct ProblemPart
{
  ObjectList objects;
  std::vector<Fact> facts;
};
ProblemPart parseProblemPart(const std::string & text);

struct Grammar
{
  std::string ebnf;
  std::vector<std::string> goalPredicates;  // achievable predicates with all slots fillable
};

// Grammar of "(and (pred obj ...) ...)" or "NONE" over the given objects (names are used
// verbatim as grammar literals, so they should be ASCII).
Grammar buildGrammar(const Domain & domain, const ObjectList & objects, bool allowNone = true,
                     int maxAtoms = 6);

struct Validation
{
  std::optional<std::string> goal;   // normalized goal or "NONE"; empty when invalid
  std::vector<std::string> notes;    // errors when invalid, otherwise dropped conflicting atoms
};

// objects: lower-cased name -> type. Keeps the last of mutually exclusive atoms.
Validation validate(const std::string & goal, const Domain & domain,
                    const std::map<std::string, std::string> & objects,
                    const std::vector<std::string> & goalPredicates);

}  // namespace robot_planner::nl
