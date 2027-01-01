// nl_prompt: the exact prompt nl_goal gives the model, for training data (no ROS, no LLM).
//
// Reads JSON lines on stdin, one world + command each:
//   {"domain": "<PDDL domain text>", "objects": [["id", "type", "display name", ["other", "names"]], ...],
//    "command": "Поезжай в кухню", "goal": "(and (robot_at bot1 loc2))" | null,
//    "language": "ru", "examples": false}
// and writes one JSON line per input:
//   {"ok": true, "messages": [{"role": "system", ...}, {"role": "user", ...},
//    {"role": "assistant", "content": "(and (at robot kukhnya))" | "NONE"}]}
// or {"ok": false, "why": "..."} when nl_goal could not express the goal (a predicate the
// grammar does not offer, an unknown object, a negative literal...).
// Object labels and names follow the translator: ASCII labels transliterated from the
// display names, the command annotated with [=label] for every object it names.
#include <iostream>
#include <memory>
#include <string>

#include <nlohmann/json.hpp>

#include "robot_planner/nl/pddl.hpp"
#include "robot_planner/nl/text.hpp"
#include "robot_planner/nl/translator.hpp"

using namespace robot_planner::nl;

int main()
{
  std::string line;
  while (std::getline(std::cin, line)) {
    if (line.empty()) {
      continue;
    }
    nlohmann::json out;
    try {
      const auto in = nlohmann::json::parse(line);
      ObjectList objects;
      std::map<std::string, std::vector<std::string>> names;
      for (const auto & o : in.at("objects")) {
        objects.emplace_back(o.at(0).get<std::string>(), o.at(1).get<std::string>());
        // Display name, then optional other names (operator synonyms such as "база").
        auto & n = names[toLower(o.at(0).get<std::string>())];
        n = {o.at(2).get<std::string>()};
        if (o.size() > 3) {
          for (const auto & extra : o.at(3)) {
            n.push_back(extra.get<std::string>());
          }
        }
      }
      NlSpec spec;  // no fixed examples: a fine-tuned model works zero-shot
      std::vector<ChatMessage> seen;
      std::string grammar;
      GenerateFn capture = [&](const std::vector<ChatMessage> & m, const std::string & g, int) {
          // A secondary clarification request is not the translation training prompt.
          if (seen.empty()) {
            seen = m;
            grammar = g;
          }
          return Generation{"NONE", 0.0};
        };
      const auto language = in.value("language", std::string("ru"));
      std::unique_ptr<Translator> tr;
      if (in.contains("translation_context")) {
        // Offline prompt export only; these are caller-provided admitted facts,
        // not an authorization to use them on a live robot.
        const auto & context = in.at("translation_context");
        std::vector<VirtualGoal> goals;
        for (const auto & g : context.at("goals")) {
          goals.push_back({g.at("predicate").get<std::string>(), g.at("description").get<std::string>(),
            g.value("parameter_type", std::string{})});
        }
        const auto roster = context.at("roster").get<std::map<std::string, std::vector<std::string>>>();
        std::vector<std::string> ids;
        for (const auto & [id, members] : roster) {
          ids.push_back(id);
        }
        auto view = make_translation_view(parseDomain(in.at("domain").get<std::string>()),
            objects, context.at("type").get<std::string>(), goals, ids);
        view.roster = roster;
        view.speaker = context.value("speaker", std::string{});
        if (context.contains("goal_exposure")) {
          std::vector<GoalExposureRule> rules;
          for (const auto & rule : context.at("goal_exposure")) {
            rules.push_back({rule.at("predicate").get<std::string>(),
              rule.at("required_facts").get<std::vector<Fact>>()});
          }
          view = restrict_translation_goals(std::move(view), rules,
              context.at("positive_facts").get<std::vector<Fact>>());
        }
        objects = view.objects;
        tr = std::make_unique<Translator>(capture, std::move(view), spec, "", language);
      } else {
        tr = std::make_unique<Translator>(capture, in.at("domain").get<std::string>(), objects, spec,
            "", language);
      }
      tr->setExtraNames(names);
      tr->setObjects(objects);
      const auto command = in.at("command").get<std::string>();
      tr->translate(command);  // builds the prompt exactly as at run time
      std::string answer = "NONE";
      if (in.contains("goal") && in.at("goal").is_string()) {
        const auto goal = in.at("goal").get<std::string>();
        if (goal.find("(not") != std::string::npos) {
          throw std::runtime_error("negative literal (the run-time grammar has no not)");
        }
        answer = tr->modelGoal(goal);  // throws when nl_goal could not produce it
      }
      out["ok"] = true;
      if (in.contains("translation_context") || in.value("include_grammar", false)) {
        out["grammar"] = grammar;
      }
      out["messages"] = nlohmann::json::array();
      for (const auto & m : seen) {
        out["messages"].push_back({{"role", m.role}, {"content", m.content}});
      }
      out["messages"].push_back({{"role", "assistant"}, {"content", answer}});
    } catch (const std::exception & e) {
      out = {{"ok", false}, {"why", e.what()}};
    }
    std::cout << out.dump() << "\n";
  }
  return 0;
}

