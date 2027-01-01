#include "robot_planner/nl/translator.hpp"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <stdexcept>

#include "robot_planner/nl/text.hpp"

namespace robot_planner::nl
{
namespace
{

const std::map<std::string, std::map<std::string, std::string>> & messages()
{
  static const std::map<std::string, std::map<std::string, std::string>> m = {
    {"ru", {{"ask", "Что значит «{phrase}»?"}, {"learned", "Понял: «{word}» — это {name}."},
      {"ok", "Выполняю."}, {"none", "Это не задача для меня."},
      {"cancel", "Не нашёл такого объекта, команду отменяю."}, {"invalid", "Не смог разобрать команду."},
      {"error", "Ошибка, повторите команду."}}},
    {"en", {{"ask", "What does \"{phrase}\" mean?"}, {"learned", "Got it: \"{word}\" is {name}."},
      {"ok", "On it."}, {"none", "That is not a task for me."},
      {"cancel", "I don't know such an object, cancelling."},
      {"invalid", "I could not understand the command."}, {"error", "Error, please repeat the command."}}},
  };
  return m;
}

std::string replaceAll(std::string s, const std::string & from, const std::string & to)
{
  for (std::size_t p = s.find(from); p != std::string::npos; p = s.find(from, p + to.size())) {
    s.replace(p, from.size(), to);
  }
  return s;
}

// Apply f to every token that is not a paren or whitespace: "(at r1 x)" -> f("at"), f("r1"), f("x").
template<typename F>
std::string mapTokens(const std::string & s, F f)
{
  std::string out, tok;
  auto flush = [&]() {
      if (!tok.empty()) {
        out += f(tok);
        tok.clear();
      }
    };
  for (char c : s) {
    if (c == '(' || c == ')' || std::isspace(static_cast<unsigned char>(c))) {
      flush();
      out += c;
    } else {
      tok += c;
    }
  }
  flush();
  return out;
}

std::vector<ChatMessage> chat(const std::string & system, const std::string & user,
                              const std::vector<std::pair<std::string, std::string>> & shots = {})
{
  std::vector<ChatMessage> m{{"system", system}};
  for (const auto & [q, g] : shots) {
    m.push_back({"user", "Command: " + q});
    m.push_back({"assistant", g});
  }
  m.push_back({"user", "Command: " + user});
  return m;
}

std::string join(const std::vector<std::string> & v, const std::string & sep)
{
  std::string out;
  for (std::size_t i = 0; i < v.size(); ++i) {
    out += (i ? sep : "") + v[i];
  }
  return out;
}

}  // namespace

NlSpec NlSpec::fromJson(const nlohmann::json & j)
{
  NlSpec s;
  if (j.contains("objects")) {
    for (auto & [k, v] : j["objects"].items()) {
      s.objects.emplace_back(toLower(k), toLower(v.get<std::string>()));
    }
  }
  if (j.contains("labels")) {
    for (auto & [k, v] : j["labels"].items()) {
      s.labels[toLower(k)] = v.get<std::string>();
    }
  }
  if (j.contains("names")) {
    for (auto & [k, v] : j["names"].items()) {
      s.names[toLower(k)] = v.get<std::vector<std::string>>();
    }
  }
  if (j.contains("type_map")) {
    for (auto & [k, v] : j["type_map"].items()) {
      s.type_map[toLower(k)] = toLower(v.get<std::string>());
    }
  }
  if (j.contains("examples")) {
    for (auto & e : j["examples"]) {
      s.examples.emplace_back(e.at(0).get<std::string>(), e.at(1).get<std::string>());
    }
  }
  if (j.contains("predicates")) {
    for (auto & [k, v] : j["predicates"].items()) {
      s.predicates[toLower(k)] = v.get<std::string>();
    }
  }
  if (j.contains("actions")) {
    for (auto & [k, v] : j["actions"].items()) {
      s.actions[k] = v.get<std::string>();
    }
  }
  return s;
}

nlohmann::json Result::toJson() const
{
  nlohmann::json j = {{"kind", kind}, {"cmd", cmd}, {"raw", raw}, {"seconds", seconds}};
  if (!goal.empty()) {j["goal"] = goal;}
  if (!question.empty()) {
    j["question"] = question;
    j["word"] = word;
    j["phrase"] = phrase;
    j["guess"] = guess;
    j["unsupported"] = unsupported;
  }
  if (!notes.empty()) {j["notes"] = notes;}
  if (!learned.empty()) {j["learned"] = learned;}
  return j;
}

Translator::Translator(GenerateFn llm, const std::string & domain_text, const ObjectList & objects,
                       NlSpec spec, std::string synonyms_file, std::string language, int max_goal_atoms)
: Translator(std::move(llm), TranslationView{parseDomain(domain_text), objects}, std::move(spec),
    std::move(synonyms_file), std::move(language), max_goal_atoms)
{
}

Translator::Translator(GenerateFn llm, TranslationView view, NlSpec spec,
                       std::string synonyms_file, std::string language, int max_goal_atoms)
: llm_(std::move(llm)), domain_(std::move(view.domain)), spec_(std::move(spec)),
  synonyms_file_(std::move(synonyms_file)), language_(std::move(language)), max_goal_atoms_(max_goal_atoms),
  context_roster_(std::move(view.roster)), context_speaker_(std::move(view.speaker))
{
  if (!messages().count(language_)) {
    throw std::invalid_argument("unsupported language '" + language_ + "' (ru, en)");
  }
  if (!synonyms_file_.empty() && std::filesystem::exists(synonyms_file_)) {
    std::ifstream in(synonyms_file_);
    learned_ = nlohmann::json::parse(in).get<std::map<std::string, std::vector<std::string>>>();
  }
  for (const auto & [id, type] : view.objects) {
    if (domain_.translation_only_types.count(type)) {
      bound_context_ids_.insert(id);
    }
  }
  setObjects(view.objects);
}

std::string Translator::message(const std::string & key) const
{
  return messages().at(language_).at(key);
}

void Translator::setObjects(const ObjectList & objects)
{
  ObjectList ids;
  std::set<std::string> unique_ids;
  for (const auto & [o, t] : objects) {
    const auto lt = toLower(t);
    auto m = spec_.type_map.find(lt);
    const auto type = m == spec_.type_map.end() ? lt : m->second;
    const auto id = toLower(o);
    if (!domain_.translation_only_types.empty() && !unique_ids.insert(id).second) {
      throw std::invalid_argument("duplicate translation object");
    }
    if (domain_.translation_only_types.count(type) && !bound_context_ids_.count(id)) {
      throw std::invalid_argument("context object is not admitted for this request");
    }
    if (bound_context_ids_.count(id) && !domain_.translation_only_types.count(type)) {
      throw std::invalid_argument("cannot change admitted context object type");
    }
    ids.emplace_back(id, type);
  }
  if (!domain_.translation_only_types.empty()) {
    const auto has_id = [&](const std::string & id) {
        return unique_ids.count(id) != 0;
      };
    if (!context_speaker_.empty() &&
      (!has_id(context_speaker_) || bound_context_ids_.count(context_speaker_)))
    {
      throw std::invalid_argument("unadmitted context speaker");
    }
    for (const auto & [group, members] : context_roster_) {
      if (!has_id(group) || !bound_context_ids_.count(group) || members.empty()) {
        throw std::invalid_argument("unadmitted context group");
      }
      std::set<std::string> seen;
      for (const auto & member : members) {
        if (!has_id(member) || bound_context_ids_.count(member) || !seen.insert(member).second) {
          throw std::invalid_argument("unadmitted or duplicate context member");
        }
      }
    }
  } else if (!context_speaker_.empty() || !context_roster_.empty()) {
    throw std::invalid_argument("context facts require a translation-only view");
  }
  if (have_objects_ && ids == ids_ && !names_changed_) {
    return;
  }
  have_objects_ = true;
  names_changed_ = false;
  names_.clear();
  for (const auto & [o, t] : ids) {
    auto & n = names_[o];
    if (auto it = extra_names_.find(o); it != extra_names_.end()) {
      n = it->second;
    }
    if (auto it = spec_.names.find(o); it != spec_.names.end()) {
      for (const auto & x : it->second) {
        if (std::find(n.begin(), n.end(), x) == n.end()) {
          n.push_back(x);
        }
      }
    }
  }
  ids_ = ids;
  type_of_.clear();
  label_.clear();
  back_.clear();
  lab_objects_.clear();
  // ASCII labels for the model: some grammar engines split multi-byte characters
  std::set<std::string> used;
  if (!domain_.translation_only_types.empty()) {
    for (const auto & [predicate, params] : domain_.predicates) {
      used.insert(predicate);
    }
    used.insert("and");
    used.insert("none");
    used.insert(bound_context_ids_.begin(), bound_context_ids_.end());
  }
  ObjectList lab_objects;
  for (const auto & [o, t] : ids_) {
    type_of_[o] = t;
    std::vector<std::string> cand;
    if (auto it = spec_.labels.find(o); it != spec_.labels.end()) {
      cand.push_back(it->second);
    }
    for (const auto & n : names_[o]) {
      cand.push_back(translit(n));
    }
    cand.push_back(o);
    std::string lab = o;
    if (bound_context_ids_.count(o)) {
      cand = {o};
      used.erase(o);  // reserved for this admitted id only
    }
    const auto safe_label = [](const std::string & value) {
        const auto lower = toLower(value);
        if (lower.empty() || lower.front() < 'a' || lower.front() > 'z') {
          return false;
        }
        return std::all_of(lower.begin(), lower.end(), [](char c) {
            return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '-';
          });
      };
    for (const auto & c : cand) {
      if (!c.empty() && isAscii(c) && !used.count(toLower(c)) &&
        (domain_.translation_only_types.empty() || safe_label(c)))
      {
        lab = c;
        break;
      }
    }
    if (!domain_.translation_only_types.empty() && (!safe_label(lab) || used.count(toLower(lab)))) {
      throw std::invalid_argument("translation label collides with a reserved symbol");
    }
    label_[o] = lab;
    used.insert(toLower(lab));
    back_[toLower(lab)] = o;
    lab_objects.emplace_back(lab, t);
    lab_objects_[toLower(lab)] = t;
  }
  grammar_ = buildGrammar(domain_, lab_objects, true, max_goal_atoms_);
  std::string robot_label = "robot";
  for (const auto & [o, t] : ids_) {
    if (t == "robot") {
      robot_label = label_[o];
      break;
    }
  }
  // Few-shot examples from the current world: $loc1/$loc2/$person1/$person2 take real objects
  // (rotating, so different examples show different ones); an example that needs a missing
  // object type or a predicate the grammar does not allow is left out, so the model never
  // sees office/kitchen examples on a map without them.
  shots_.clear();
  std::vector<std::string> locs, people;
  for (const auto & [o, t] : ids_) {
    if (domain_.isSubtype(t, "location")) {
      locs.push_back(o);
    } else if (domain_.isSubtype(t, "person")) {
      people.push_back(o);
    }
  }
  const std::set<std::string> allowed(grammar_.goalPredicates.begin(), grammar_.goalPredicates.end());
  std::size_t k = 0;
  for (const auto & [q0, g0] : spec_.examples) {
    std::string q = q0, g = replaceAll(g0, "$robot", robot_label);
    bool ok = true;
    auto fill = [&](const std::string & key, const std::vector<std::string> & pool, std::size_t shift) {
        if (q.find(key) == std::string::npos && g.find(key) == std::string::npos) {
          return;
        }
        if (pool.empty()) {
          ok = false;
          return;
        }
        const auto & o = pool[(k + shift) % pool.size()];
        q = replaceAll(q, key, displayName(o));
        g = replaceAll(g, key, label_.at(o));
      };
    fill("$loc1", locs, 0);
    fill("$loc2", locs, 1);
    fill("$person1", people, 0);
    fill("$person2", people, 1);
    if (!ok) {
      continue;
    }
    if (g != "NONE") {
      // Concrete examples (no placeholders) must use this world's objects and allowed predicates.
      const auto model_goal = toModel(g);
      mapTokens(model_goal, [&](const std::string & tok) {
          if (tok == "and" || tok.empty()) {
            return tok;
          }
          const bool known = allowed.count(tok) || lab_objects_.count(toLower(tok));
          ok = ok && known;
          return tok;
        });
      if (!ok) {
        continue;
      }
      g = model_goal;
    }
    shots_.emplace_back(q, g);
    ++k;
  }
}

std::string Translator::toModel(const std::string & goal) const
{
  return mapTokens(goal, [&](const std::string & t) {
             auto it = label_.find(t);
             return it == label_.end() ? t : it->second;
           });
}

std::string Translator::toIds(const std::string & goal) const
{
  return mapTokens(goal, [&](const std::string & t) {
             auto it = back_.find(toLower(t));
             return it == back_.end() ? t : it->second;
           });
}

void Translator::setExtraNames(const std::map<std::string, std::vector<std::string>> & names)
{
  std::map<std::string, std::vector<std::string>> lower;
  for (const auto & [o, n] : names) {
    lower[toLower(o)] = n;
  }
  if (lower != extra_names_) {
    extra_names_ = std::move(lower);
    names_changed_ = true;
  }
}

std::vector<std::string> Translator::knownNames(const std::string & o) const
{
  std::vector<std::string> out;
  if (auto it = names_.find(o); it != names_.end()) {
    out = it->second;
  }
  if (auto it = learned_.find(o); it != learned_.end() && !bound_context_ids_.count(o)) {
    out.insert(out.end(), it->second.begin(), it->second.end());
  }
  return out;
}

std::vector<std::string> Translator::allNames(const std::string & o) const
{
  auto out = knownNames(o);
  out.push_back(label_.at(o));
  out.push_back(o);
  return out;
}

std::vector<std::string> Translator::namesOfType(const std::string & type) const
{
  std::vector<std::string> out;
  for (const auto & [o, t] : ids_) {
    if (domain_.isSubtype(t, type)) {
      out.push_back(displayName(o));
    }
  }
  return out;
}

std::vector<std::string> Translator::mentionedObjects(const std::string & text) const
{
  std::vector<std::string> out;
  for (const auto & [i, o] : mentions(text).second) {
    if (std::find(out.begin(), out.end(), o) == out.end()) {
      out.push_back(o);
    }
  }
  return out;
}

std::string Translator::modelGoal(const std::string & goal_ids) const
{
  const auto g = toModel(toLower(goal_ids));
  const auto v = domain_.translation_only_types.empty() ?
    validate(g, domain_, lab_objects_, grammar_.goalPredicates) :
    validate_strict(g, domain_, lab_objects_, grammar_.goalPredicates);
  if (!v.goal || *v.goal == "NONE") {
    std::string why;
    for (const auto & n : v.notes) {
      why += (why.empty() ? "" : "; ") + n;
    }
    throw std::invalid_argument("goal not expressible: " + (why.empty() ? g : why));
  }
  if (toLower(*v.goal) != toLower(g)) {
    throw std::invalid_argument("goal changes on validation: " + g + " -> " + *v.goal);
  }
  return g;  // labels as the grammar spells them (validation lower-cases)
}

std::string Translator::typeOf(const std::string & o) const
{
  auto it = type_of_.find(o);
  return it == type_of_.end() ? std::string() : it->second;
}

std::string Translator::displayName(const std::string & o) const
{
  auto it = names_.find(o);
  return it != names_.end() && !it->second.empty() ? it->second[0] : o;
}

std::pair<std::vector<std::string>, std::map<std::size_t, std::string>> Translator::mentions(
  const std::string & text) const
{
  const auto ws = words(text);
  std::vector<std::string> st;
  for (const auto & w : ws) {
    // "зона 5", "в зону 5" name the unnamed zone_5 as well as "zone 5".
    // ...and so do "zona 5", "Zone 5", "strefa 5" (Serbian, Latvian, German, Polish).
    const bool zone_word = (w.rfind("зон", 0) == 0 && charCount(w) <= 5) ||
      (w.rfind("zon", 0) == 0 && charCount(w) <= 5) || (w.rfind("stref", 0) == 0 && charCount(w) <= 7);
    st.push_back(zone_word ? stem("zone") : stem(w));
  }
  std::map<std::size_t, std::string> found;
  // Numbers are not words ("zone 5"): a name whose words several objects share (zone_5,
  // zone_9 -> "zone") counts only when its number is in the text too.
  std::set<std::string> numbers;
  for (std::size_t i = 0; i < text.size(); ) {
    if (std::isdigit(static_cast<unsigned char>(text[i]))) {
      std::size_t j = i;
      while (j < text.size() && std::isdigit(static_cast<unsigned char>(text[j]))) {
        ++j;
      }
      numbers.insert(text.substr(i, j - i));
      i = j;
    } else {
      ++i;
    }
  }
  auto firstNumber = [](const std::string & name) {
      std::string digits;
      for (char ch : name) {
        if (std::isdigit(static_cast<unsigned char>(ch))) {
          digits += ch;
        } else if (!digits.empty()) {
          break;
        }
      }
      return digits;
    };
  auto key = [](const std::string & name) {
      std::string k;
      for (const auto & w : words(name)) {
        k += stem(w) + " ";
      }
      return k;
    };
  std::map<std::string, std::set<std::string>> owners;  // stemmed name words -> objects
  for (const auto & [o, t] : ids_) {
    for (const auto & name : allNames(o)) {
      owners[key(name)].insert(o);
    }
  }
  for (const auto & [o, t] : ids_) {
    for (const auto & name : allNames(o)) {
      std::vector<std::string> ns;
      for (const auto & w : words(name)) {
        if (!isStopWord(w)) {
          ns.push_back(stem(w));
        }
      }
      if (ns.empty()) {
        continue;
      }
      // An unnamed zone ("zone_18") is just the word "zone" without its number, and "zone"
      // is in every question about zones ("какие зоны есть"): it needs the number too.
      const bool bare_zone = ns.size() == 1 && ns[0] == stem("zone");
      const auto & same = owners[key(name)];
      if (same.size() > 1 || bare_zone) {
        const auto digits = firstNumber(name);
        if (digits.empty() && !bare_zone) {
          // "openspace" next to "openspace2": the plain name is the one without a number,
          // unless the text has the number of another object with this name.
          bool other = false;
          for (const auto & o2 : same) {
            for (const auto & n2 : allNames(o2)) {
              if (key(n2) == key(name)) {
                const auto d2 = firstNumber(n2);
                other = other || (!d2.empty() && numbers.count(d2));
              }
            }
          }
          if (other) {
            continue;
          }
        } else if (digits.empty() || !numbers.count(digits)) {
          continue;  // ambiguous without its number
        }
      }
      std::vector<std::size_t> hits;
      for (const auto & n : ns) {
        for (std::size_t i = 0; i < st.size(); ++i) {
          if (stemsMatch(st[i], n)) {
            hits.push_back(i);
            break;
          }
        }
      }
      if (hits.size() == ns.size()) {
        for (auto h : hits) {
          found.emplace(h, o);  // first object wins
        }
      }
    }
  }
  return {ws, found};
}

std::string Translator::annotate(const std::string & text) const
{
  const auto found = mentions(text).second;
  const auto spans = wordSpans(text);
  std::string out;
  std::size_t last = 0;
  for (std::size_t i = 0; i < spans.size(); ++i) {
    if (auto it = found.find(i); it != found.end()) {
      out += text.substr(last, spans[i].end - last) + " [=" + label_.at(it->second) + "]";
      last = spans[i].end;
    }
  }
  return out + text.substr(last);
}

std::string Translator::systemPrompt() const
{
  std::string s =
    "Translate the operator command (often Russian) into a PDDL goal: every fact that must "
    "hold when the task is done.\nGoal predicates:\n";
  for (const auto & name : grammar_.goalPredicates) {
    std::vector<std::string> params;
    for (const auto & p : domain_.predicates.at(name)) {
      params.push_back(p.var + " - " + p.type);
    }
    s += "(" + name + " " + join(params, " ") + ")";
    if (auto d = domain_.descriptions.find(name); d != domain_.descriptions.end()) {
      s += "  ; " + d->second;
    }
    s += "\n";
  }
  s += "Objects (other names):\n";
  for (const auto & [o, t] : ids_) {
    // Names that only repeat the label ("small hall" for small_hall) are left out.
    std::vector<std::string> n;
    for (const auto & name : knownNames(o)) {
      if (toLower(translit(name)) != toLower(label_.at(o))) {
        n.push_back(name);
      }
    }
    s += label_.at(o) + " - " + t + (n.empty() ? "" : " (" + join(n, ", ") + ")") + "\n";
  }
  s += "Words marked [=x] refer to object x. Answer (and <facts>), or NONE if it is not a task.";
  if (!context_speaker_.empty() || !context_roster_.empty()) {
    s += "\nCurrent context:";
    if (!context_speaker_.empty()) {
      s += " Speaker " + label_.at(context_speaker_) + ".";
    }
    for (const auto & [group, members] : context_roster_) {
      std::vector<std::string> labels;
      for (const auto & member : members) {
        labels.push_back(label_.at(member));
      }
      s += " Group " + label_.at(group) + " members: " + join(labels, ", ") + ".";
    }
  }
  return s;
}

Result Translator::translate(const std::string & cmd)
{
  const auto gen = llm_(chat(systemPrompt(), annotate(cmd), shots_), grammar_.ebnf, 96);
  Result res;
  res.cmd = cmd;
  res.raw = gen.text;
  res.seconds = gen.seconds;
  const auto v = domain_.translation_only_types.empty() ?
    validate(gen.text, domain_, lab_objects_, grammar_.goalPredicates) :
    validate_strict(gen.text, domain_, lab_objects_, grammar_.goalPredicates);
  if (!v.goal) {
    res.kind = "invalid";
    res.notes = v.notes;
    return res;
  }
  const auto [ws, found] = mentions(cmd);
  std::vector<std::size_t> cand, after_prep;
  for (std::size_t i = 0; i < ws.size(); ++i) {
    if (!found.count(i) && !isStopWord(ws[i]) && charCount(ws[i]) > 2) {
      cand.push_back(i);
    }
  }
  if (cand.size() > 1 && cand[0] == 0) {
    cand.erase(cand.begin());  // commands start with the verb
  }
  for (auto i : cand) {
    if (i > 0 && isPreposition(ws[i - 1])) {
      after_prep.push_back(i);
    }
  }
  auto ask = [&](const std::vector<std::size_t> & cands, const std::string & guess) {
      const auto i = cands.size() == 1 ? cands[0] : pickUnknown(cmd, ws, cands);
      res.kind = "ask";
      res.word = ws[i];
      res.phrase = i > 0 && isPreposition(ws[i - 1]) ? ws[i - 1] + " " + ws[i] : ws[i];
      res.guess = guess;
      res.question = replaceAll(message("ask"), "{phrase}", res.phrase);
      return res;
    };

  if (*v.goal == "NONE") {
    // "Съезди в переговорку": not a question, unknown word right after a motion preposition
    std::vector<std::size_t> moving;
    for (auto i : after_prep) {
      if (isMotionPreposition(ws[i - 1])) {
        moving.push_back(i);
      }
    }
    // ...but only in a command ("42 это ответ на главный вопрос" sends nobody anywhere).
    if (!moving.empty() && !isQuestion(cmd) && hasActionVerb(cmd)) {
      return ask(moving, "NONE");
    }
    // "знаешь где туалеты?", "что рядом с туалетами?": the place asked about is unknown ->
    // ask what it is.
    auto starts = [](const std::string & w, std::initializer_list<const char *> ps) {
        for (const char * p : ps) {
          if (w.rfind(p, 0) == 0) {
            return true;
          }
        }
        return false;
      };
    const auto where = std::find_if(ws.begin(), ws.end(), [&](const std::string & w) {
        return w == "где" || w == "where" ||
               starts(w, {"сосед", "рядом", "граничит", "примыка", "смежн", "соприкаса", "near", "adjacent",
          "neighbo"});
      });
    const bool about_self = std::any_of(ws.begin(), ws.end(), [](const std::string & w) {
        return w == "ты" || w == "вы" || w == "тобой" || w == "тебя" || w == "you" || w == "находишься";
      });
    if (where != ws.end() && found.empty() && !about_self) {
      const auto at = static_cast<std::size_t>(where - ws.begin());
      std::vector<std::size_t> after;
      for (auto i : cand) {
        if (i > at && !isQuestion(ws[i]) &&
          !starts(ws[i], {"зон", "мест", "комнат", "помещен", "zone", "place", "room", "сосед", "рядом",
            "граничит", "примыка", "смежн", "соприкаса", "near", "adjacent", "neighbo", "наход", "есть"}))
        {
          after.push_back(i);
        }
      }
      if (!after.empty()) {
        return ask(after, "NONE");
      }
    }
    res.kind = "none";
    res.goal = "NONE";
    return res;
  }
  const auto goal = toIds(*v.goal);
  std::set<std::string> mentioned;
  for (const auto & [i, o] : found) {
    mentioned.insert(o);
  }
  mapTokens(goal, [&](const std::string & t) {
      auto it = type_of_.find(t);
      if (it != type_of_.end() && it->second != "robot" && !mentioned.count(t) &&
        !bound_context_ids_.count(t) && t != context_speaker_ &&
        std::find(res.unsupported.begin(), res.unsupported.end(), t) == res.unsupported.end())
      {
        res.unsupported.push_back(t);
      }
      return t;
    });
  std::sort(res.unsupported.begin(), res.unsupported.end());
  if (!res.unsupported.empty() && !cand.empty()) {
    return ask(after_prep.empty() ? cand : after_prep, goal);
  }
  res.unsupported.clear();
  res.kind = "goal";
  res.goal = goal;
  res.notes = v.notes;
  return res;
}

std::size_t Translator::pickUnknown(const std::string & cmd, const std::vector<std::string> & ws,
                                    const std::vector<std::size_t> & cand)
{
  std::string listing, grammar = "root ::= ";
  for (std::size_t n = 0; n < cand.size(); ++n) {
    listing += (n ? " " : "") + std::to_string(n + 1) + ":" + ws[cand[n]];
    grammar += (n ? " | " : "") + std::string("\"") + std::to_string(n + 1) + "\"";
  }
  const std::string system =
    "A robot got a command with one word it does not know: a place, a person or a thing "
    "(not an action verb). Answer with the number of that word.";
  try {
    const auto out = llm_({{"system", system}, {"user", "Command: " + cmd + "\nWords: " + listing}},
                          grammar + "\n", 3);
    const auto k = std::stoul(out.text);
    if (k >= 1 && k <= cand.size()) {
      return cand[k - 1];
    }
  } catch (const std::exception &) {
  }
  return cand.back();
}

std::optional<std::string> Translator::resolve(const std::string & word, const std::string & answer)
{
  if (isCancel(answer)) {
    return std::nullopt;
  }
  std::set<std::string> objs;
  for (const auto & [i, o] : mentions(answer).second) {
    if (type_of_.at(o) != "robot") {
      objs.insert(o);
    }
  }
  if (objs.size() == 1) {
    return *objs.begin();
  }
  std::string grammar = "root ::= ", listing;
  for (const auto & [o, t] : ids_) {
    if (t == "robot") {
      continue;
    }
    grammar += "\"" + label_.at(o) + "\" | ";
    const auto n = knownNames(o);
    listing += "\n" + label_.at(o) + " - " + t + (n.empty() ? "" : " (" + join(n, ", ") + ")");
  }
  grammar += "\"unknown\"\n";
  const std::string system =
    "The operator explains what a word means. Answer with the object it refers to, "
    "or unknown if none of them fits.\nObjects:" + listing;
  const auto out = llm_({{"system", system}, {"user", "Word: " + word + "\nExplanation: " + answer}},
                        grammar, 8);
  auto it = back_.find(toLower(out.text));
  if (it == back_.end()) {
    return std::nullopt;
  }
  return it->second;
}

void Translator::learn(const std::string & word, const std::string & object)
{
  if (bound_context_ids_.count(object)) {
    throw std::invalid_argument("cannot persist a request-bound context alias");
  }
  auto & lst = learned_[object];
  if (std::find(lst.begin(), lst.end(), word) == lst.end()) {
    lst.push_back(word);
  }
  if (synonyms_file_.empty()) {
    return;
  }
  const std::filesystem::path path(synonyms_file_);
  if (path.has_parent_path()) {
    std::filesystem::create_directories(path.parent_path());
  }
  const auto tmp = synonyms_file_ + ".tmp";
  {
    std::ofstream out(tmp);
    out << nlohmann::json(learned_).dump(1) << "\n";
  }
  std::filesystem::rename(tmp, path);
}

std::optional<std::pair<std::string, Result>> Conversation::teach(const std::string & text)
{
  const std::string t = toLower(text);
  for (const char * sep : {" это ", " — ", " - ", " значит ", " = "}) {
    const auto p = t.find(sep);
    if (p == std::string::npos || isQuestion(text)) {
      continue;
    }
    const std::string left = text.substr(0, p), right = text.substr(p + std::string(sep).size());
    const auto lo = tr_.mentionedObjects(left), ro = tr_.mentionedObjects(right);
    if (lo.size() + ro.size() != 1) {
      return std::nullopt;
    }
    const std::string & object = lo.empty() ? ro[0] : lo[0];
    const std::string & other = lo.empty() ? left : right;
    std::string word;
    for (const auto & w : words(other)) {
      if (!isStopWord(w) && !isCancel(w) && charCount(w) > 2 && w != "это" && w != "зона" && w != "зону") {
        word = w;  // the last content word: "наши туалеты" -> "туалеты"
      }
    }
    if (word.empty()) {
      return std::nullopt;
    }
    tr_.learn(word, object);
    Result r;
    r.kind = "learned";
    r.cmd = text;
    r.learned[word] = object;
    return std::make_pair(replaceAll(replaceAll(tr_.message("learned"), "{word}", word), "{name}",
      tr_.displayName(object)), r);
  }
  return std::nullopt;
}

std::pair<std::string, Result> Conversation::handle(const std::string & raw)
{
  // Russian typed in the English layout ("f rfrbt pjys tcnm" = "а какие зоны есть").
  std::string text = raw;
  if (tr_.language() == "ru" && isAscii(raw) && !words(raw).empty()) {
    const auto ru = fromQwerty(raw);
    bool russian = isQuestion(ru) || !tr_.mentionedObjects(ru).empty();
    for (const auto & w : words(ru)) {
      russian = russian || (isStopWord(w) && !isAscii(w));
    }
    if (russian && tr_.mentionedObjects(raw).empty()) {
      text = ru;
    }
  }
  // "покажи pddl <команда>": translate only, show the goal.
  bool preview = false;
  {
    const std::string t = toLower(text);
    for (const char * k : {"покажи pddl", "покажи цель", "покажи пддл", "show pddl", "pddl", "пддл"}) {
      if (t.rfind(k, 0) == 0) {
        std::size_t cut = std::string(k).size();
        while (cut < text.size() && (text[cut] == ' ' || text[cut] == ':' || text[cut] == ',')) {
          ++cut;
        }
        // "покажи pddl задачи поиска кружки" -> "поиска кружки" reads worse than keeping the rest.
        text = text.substr(cut);
        preview = true;
        break;
      }
    }
  }
  if (preview) {
    pending_.reset();
    if (text.find_first_not_of(" \t") == std::string::npos) {
      Result r;
      r.kind = "invalid";
      return {tr_.language() == "en" ? "Show the PDDL of what? E.g. \"pddl go to the kitchen\"." :
              "PDDL чего показать? Например: «покажи pddl поезжай на кухню».", r};
    }
    return command(text, true);
  }
  if (pending_) {
    const Result p = *pending_;
    pending_.reset();
    // A question instead of an explanation ("а сколько заряда?"): drop the pending
    // command and handle the question, so its words are never learned as a synonym.
    if (isQuestion(text) && !isCancel(text)) {
      return command(text);
    }
    // A long message is not an explanation of one word: treat it as a new message.
    if (words(text).size() > 8 && !isCancel(text)) {
      return command(text);
    }
    if (auto taught = teach(text)) {  // explained with "X это Y": learn, then run the command
      auto [reply, res] = command(p.cmd, p.preview);
      res.learned.insert(taught->second.learned.begin(), taught->second.learned.end());
      return {taught->first + (reply.empty() ? "" : " " + reply), res};
    }
    const auto obj = tr_.resolve(p.word, text);
    if (!obj) {
      Result r;
      r.kind = "cancelled";
      r.cmd = p.cmd;
      // Not an explanation, maybe a fact question without a question word: answer it.
      if (other_ && !isCancel(text)) {
        auto answer = other_(text, true);
        if (!answer.empty()) {
          return {answer, r};
        }
      }
      return {tr_.message("cancel"), r};
    }
    tr_.learn(p.word, *obj);
    auto learned = replaceAll(replaceAll(tr_.message("learned"), "{word}", p.word), "{name}",
                              tr_.displayName(*obj));
    auto [reply, res] = command(p.cmd, p.preview);
    res.learned[p.word] = *obj;
    return {learned + (reply.empty() ? "" : " " + reply), res};
  }
  if (auto taught = teach(text)) {
    return *taught;
  }
  return command(text);
}

std::pair<std::string, Result> Conversation::command(const std::string & cmd, bool preview)
{
  auto r = tr_.translate(cmd);
  r.preview = preview;
  if (r.kind == "ask") {
    pending_ = r;
    return {r.question, r};
  }
  if (preview) {
    const bool en = tr_.language() == "en";
    if (r.kind == "goal") {
      r.kind = "preview";
      return {"PDDL: " + r.goal + (en ? " (not executed)" : " (не выполняю)"), r};
    }
    if (r.kind == "none") {
      return {en ? "PDDL: NONE, not a task for the robot." : "PDDL: NONE — это не задача для робота.", r};
    }
    std::string why;
    for (const auto & n : r.notes) {
      why += (why.empty() ? "" : "; ") + n;
    }
    return {(en ? "No valid goal: " : "Цель не получилась: ") + (why.empty() ? r.raw : why), r};
  }
  if (r.kind == "goal") {
    return {tr_.message("ok"), r};
  }
  if (r.kind == "none") {
    if (other_) {
      auto reply = other_(cmd, false);
      if (!reply.empty()) {
        return {reply, r};
      }
    }
    return {tr_.message("none"), r};
  }
  return {tr_.message("invalid"), r};
}

}  // namespace robot_planner::nl

