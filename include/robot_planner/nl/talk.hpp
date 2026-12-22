// Replies to operator phrases that are not tasks (no ROS dependency).
//
// Questions about the robot's state (charge, where it is, what it is doing, what it can do)
// are answered from facts, never by the model, so nothing is made up. Anything else
// (greetings, small talk) gets a short free reply from the LLM, which is told the same facts.
#pragma once

#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "robot_planner/nl/llm_types.hpp"
#include "robot_planner/nl/pddl.hpp"

namespace robot_planner::nl
{

struct RobotFacts
{
  bool battery_configured = false;          // a battery topic is set
  std::optional<double> battery_percent;    // 0..100, when a fresh reading exists
  std::optional<bool> charging;
  std::optional<std::string> place;         // name of the zone the robot is in
  std::string task;                         // last planner status, e.g. "planned: move"
  bool task_active = false;                 // a goal is in flight
  std::vector<std::string> abilities;       // human phrases, see describeActions
  std::vector<std::string> places;          // names of the places on the map
  std::vector<std::string> world;           // known facts of the planning problem, as phrases
  // Objects the phrase names (not the robot): name and the facts about it, as phrases.
  std::vector<std::pair<std::string, std::vector<std::string>>> mentioned;
  // Places among `mentioned` and the names of the places next to them (map connectivity).
  std::vector<std::pair<std::string, std::vector<std::string>>> neighbors;
};

// A problem fact as a phrase: (person_at maria zone_3) -> "Мария в зоне «кухня»".
// `name` gives the display name of an object; `overrides` maps a predicate to a phrase
// with {1}, {2}... for the arguments; unknown predicates read "pred(a, b)".
std::string renderFact(const Fact & fact, const std::function<std::string(const std::string &)> & name,
                       const std::map<std::string, std::string> & overrides, const std::string & language);

// Human phrases for domain actions ("move" -> "ездить по зонам карты"). Unknown actions are
// skipped unless `overrides` names them; an empty override text hides an action.
std::vector<std::string> describeActions(const std::vector<std::string> & actions,
                                         const std::map<std::string, std::string> & overrides,
                                         const std::string & language);

// Answer from facts when the phrase asks about charge, place, current task or abilities.
std::optional<std::string> factAnswer(const std::string & text, const RobotFacts & facts,
                                      const std::string & language);

// Chat for a short free reply (generated without a grammar).
std::vector<ChatMessage> talkPrompt(const std::string & text, const RobotFacts & facts,
                                    const std::string & language);

// Model output -> reply: no <think> block, no role tags, at most two sentences and
// max_bytes (cut at a UTF-8 character boundary).
std::string cleanReply(const std::string & raw, std::size_t max_bytes = 400);

}  // namespace robot_planner::nl
