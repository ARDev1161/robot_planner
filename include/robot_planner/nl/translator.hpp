// Operator phrase -> PDDL goal, asking back about words it cannot ground.
//
// The LLM only fills in a goal; everything it may write comes from the domain and the
// current problem objects (buildGrammar). The code then checks that every object in the
// goal is actually named in the phrase, by its names or by words the operator taught
// earlier. If not, the robot asks what the unknown word means, maps the explanation to an
// existing object and remembers the word.
#pragma once

#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "robot_planner/nl/llm_types.hpp"
#include "robot_planner/nl/pddl.hpp"
#include "robot_planner/nl/translation_view.hpp"

namespace robot_planner::nl
{

using GenerateFn = std::function<Generation(const std::vector<ChatMessage> &, const std::string & grammar,
                                            int max_tokens)>;

// Deployment data (see config/nl_objects.json).
struct NlSpec
{
  ObjectList objects;                                       // fallback problem objects
  std::map<std::string, std::string> labels;                // object -> ASCII label for the model
  std::map<std::string, std::vector<std::string>> names;    // object -> words operators use
  std::map<std::string, std::string> type_map;              // problem type -> domain type
  std::vector<std::pair<std::string, std::string>> examples;  // (command, goal); $robot = robot object
  std::map<std::string, std::string> actions;               // action -> phrase for "what can you do"
  std::map<std::string, std::string> predicates;            // predicate -> phrase, {1} {2} = arguments

  static NlSpec fromJson(const nlohmann::json & j);
};

struct Result
{
  std::string kind;        // goal, none, ask, invalid, cancelled, learned, preview
  bool preview = false;    // "покажи pddl ...": show the goal, never execute it
  std::string cmd;
  std::string raw;         // model output
  std::string goal;        // PDDL goal (kind goal) or NONE
  std::string question;    // kind ask
  std::string word;        // kind ask: the unknown word
  std::string phrase;      // kind ask: word with its preposition
  std::string guess;       // kind ask: what the model proposed
  std::vector<std::string> notes;
  std::vector<std::string> unsupported;
  std::map<std::string, std::string> learned;   // word -> object, after an answer
  double seconds = 0.0;

  nlohmann::json toJson() const;
};

class Translator
{
public:
  Translator(GenerateFn llm, const std::string & domain_text, const ObjectList & objects, NlSpec spec,
             std::string synonyms_file = "", std::string language = "ru", int max_goal_atoms = 6);

  // A request-bound translation-only schema. The result is not an executable
  // goal until the caller validates the unchanged context and lowers virtual atoms.
  Translator(GenerateFn llm, TranslationView view, NlSpec spec,
             std::string synonyms_file = "", std::string language = "ru", int max_goal_atoms = 6);

  // Current problem objects; rebuilds the grammar when they change.
  void setObjects(const ObjectList & objects);
  // Names known from elsewhere (e.g. zone names set on the map), used together with
  // the configured names; takes effect at the next setObjects().
  void setExtraNames(const std::map<std::string, std::vector<std::string>> & names);

  Result translate(const std::string & cmd);
  // Object the operator's explanation of `word` points to; nullopt if unknown or cancelled.
  std::optional<std::string> resolve(const std::string & word, const std::string & answer);
  void learn(const std::string & word, const std::string & object);

  std::string annotate(const std::string & text) const;
  std::string systemPrompt() const;
  std::string displayName(const std::string & object) const;
  const std::string & grammar() const {return grammar_.ebnf;}
  const std::string & label(const std::string & object) const {return label_.at(object);}
  std::string message(const std::string & key) const;
  const std::map<std::string, std::vector<std::string>> & learned() const {return learned_;}
  const Domain & domain() const {return domain_;}
  const std::string & language() const {return language_;}
  const NlSpec & spec() const {return spec_;}
  // Names of the current objects of the given domain type (and its subtypes).
  std::vector<std::string> namesOfType(const std::string & type) const;
  // Current objects named in the text (by names or learned words), in order of appearance.
  std::vector<std::string> mentionedObjects(const std::string & text) const;
  // Domain type of a current object ("" if unknown).
  std::string typeOf(const std::string & object) const;
  // A goal over object ids as the model must write it (labels), checked against the
  // grammar; throws std::invalid_argument when the model could not produce it.
  std::string modelGoal(const std::string & goal_ids) const;

private:
  std::pair<std::vector<std::string>, std::map<std::size_t, std::string>> mentions(
    const std::string & text) const;
  std::vector<std::string> allNames(const std::string & object) const;
  std::vector<std::string> knownNames(const std::string & object) const;  // names + learned
  std::string toModel(const std::string & goal) const;
  std::string toIds(const std::string & goal) const;
  std::size_t pickUnknown(const std::string & cmd, const std::vector<std::string> & ws,
                          const std::vector<std::size_t> & cand);

  GenerateFn llm_;
  Domain domain_;
  NlSpec spec_;
  std::string synonyms_file_;
  std::string language_;
  int max_goal_atoms_;
  std::set<std::string> bound_context_ids_;
  std::map<std::string, std::vector<std::string>> context_roster_;
  std::string context_speaker_;
  std::map<std::string, std::vector<std::string>> learned_;

  std::map<std::string, std::vector<std::string>> extra_names_;
  std::map<std::string, std::vector<std::string>> names_;  // extra + configured, per object
  bool names_changed_ = false;
  ObjectList ids_;                                 // current objects, domain types
  std::map<std::string, std::string> type_of_;
  std::map<std::string, std::string> label_;       // object -> label
  std::map<std::string, std::string> back_;        // lower-cased label -> object
  std::map<std::string, std::string> lab_objects_; // lower-cased label -> type
  Grammar grammar_;
  std::vector<std::pair<std::string, std::string>> shots_;
  bool have_objects_ = false;
};

// One operator <-> robot exchange: a command, maybe a question, the answer.
class Conversation
{
public:
  // Reply to a phrase that is not a task; empty = the default "not a task" message.
  // facts_only: answer only from facts (no free LLM reply), else return empty.
  using OtherFn = std::function<std::string(const std::string & text, bool facts_only)>;

  explicit Conversation(Translator & translator) : tr_(translator) {}
  void setOtherHandler(OtherFn fn) {other_ = std::move(fn);}

  // Robot reply (may be empty) and the result; result.kind == "goal" carries the goal.
  std::pair<std::string, Result> handle(const std::string & text);
  bool pending() const {return pending_.has_value();}
  void cancelPending() {pending_.reset();}

private:
  std::pair<std::string, Result> command(const std::string & cmd, bool preview = false);
  // "wc это туалеты", "туалет — это wc": learn the unknown word for the named object.
  std::optional<std::pair<std::string, Result>> teach(const std::string & text);

  Translator & tr_;
  std::optional<Result> pending_;
  OtherFn other_;
};

}  // namespace robot_planner::nl

