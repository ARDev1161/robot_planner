#include "robot_planner/problem_merge.hpp"

#include <algorithm>
#include <set>
#include <sstream>

#include "robot_planner/nl/text.hpp"

namespace robot_planner
{

Fragment Fragment::fromPddl(const std::string & source, const std::string & text)
{
  auto part = nl::parseProblemPart(text);
  return {source, std::move(part.objects), std::move(part.facts)};
}

std::map<std::string, std::string> parseTypeMap(const std::vector<std::string> & entries)
{
  std::map<std::string, std::string> out;
  for (const auto & e : entries) {
    const auto colon = e.find(':');
    if (colon != std::string::npos && colon > 0 && colon + 1 < e.size()) {
      out[nl::toLower(e.substr(0, colon))] = nl::toLower(e.substr(colon + 1));
    }
  }
  return out;
}

std::string factToString(const nl::Fact & fact)
{
  std::string s = "(";
  for (std::size_t i = 0; i < fact.size(); ++i) {
    s += (i ? " " : "") + fact[i];
  }
  return s + ")";
}

MergedProblem mergeFragments(const nl::Domain & domain, const std::vector<Fragment> & fragments,
                             const std::map<std::string, std::string> & type_map,
                             const std::string & domain_name, const std::string & problem_name)
{
  MergedProblem out;
  auto known_type = [&](const std::string & t) {
      return t == "object" || domain.types.count(t) > 0;
    };
  std::map<std::string, std::string> type_of;
  for (const auto & f : fragments) {
    for (const auto & [raw_name, raw_type] : f.objects) {
      const auto name = nl::toLower(raw_name);
      auto type = nl::toLower(raw_type);
      if (auto it = type_map.find(type); it != type_map.end()) {
        type = it->second;
      }
      if (!known_type(type)) {
        out.dropped.push_back(f.source + ": object " + name + " - " + raw_type + " (type not in domain)");
        continue;
      }
      if (auto it = type_of.find(name); it != type_of.end()) {
        if (it->second != type) {
          out.dropped.push_back(f.source + ": object " + name + " - " + type + " (already " + it->second + ")");
        }
        continue;
      }
      type_of[name] = type;
      out.objects.emplace_back(name, type);
    }
  }
  std::set<nl::Fact> seen;
  for (const auto & f : fragments) {
    for (const auto & fact : f.facts) {
      const auto it = domain.predicates.find(fact[0]);
      std::string why;
      if (it == domain.predicates.end()) {
        why = "predicate not in domain";
      } else if (it->second.size() + 1 != fact.size()) {
        why = "wrong arity";
      } else {
        for (std::size_t i = 1; i < fact.size() && why.empty(); ++i) {
          const auto obj = type_of.find(fact[i]);
          if (obj == type_of.end()) {
            why = "unknown object " + fact[i];
          } else if (!domain.isSubtype(obj->second, it->second[i - 1].type)) {
            why = fact[i] + " is not a " + it->second[i - 1].type;
          }
        }
      }
      if (!why.empty()) {
        out.dropped.push_back(f.source + ": " + factToString(fact) + " (" + why + ")");
      } else if (seen.insert(fact).second) {
        out.facts.push_back(fact);
      }
    }
  }
  std::ostringstream p;
  p << "(define (problem " << problem_name << ")\n  (:domain " << domain_name << ")\n  (:objects\n";
  for (const auto & [name, type] : out.objects) {
    p << "    " << name << " - " << type << "\n";
  }
  p << "  )\n  (:init\n";
  for (const auto & fact : out.facts) {
    p << "    " << factToString(fact) << "\n";
  }
  p << "  )\n  (:goal (and))\n)\n";
  out.pddl = p.str();
  return out;
}

}  // namespace robot_planner
