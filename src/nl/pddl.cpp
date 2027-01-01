#include "robot_planner/nl/pddl.hpp"

#include <algorithm>
#include <cctype>
#include <sstream>
#include <stdexcept>

#include "robot_planner/nl/text.hpp"

namespace robot_planner::nl
{
namespace
{

struct SExpr
{
  bool list = false;
  std::string atom;
  std::vector<SExpr> items;

  const std::string & head() const
  {
    static const std::string empty;
    return list && !items.empty() && !items[0].list ? items[0].atom : empty;
  }
};

std::string stripComments(const std::string & text)
{
  std::string out;
  bool comment = false;
  for (char c : text) {
    if (c == ';') {
      comment = true;
    } else if (c == '\n') {
      comment = false;
    }
    if (!comment) {
      out += c;
    }
  }
  return out;
}

// Top-level expressions; atoms lower-cased (PDDL names are case-insensitive).
std::vector<SExpr> parse(const std::string & text)
{
  std::vector<std::vector<SExpr>> stack(1);
  std::string tok;
  auto flush = [&]() {
      if (!tok.empty()) {
        SExpr a;
        a.atom = toLower(tok);
        stack.back().push_back(std::move(a));
        tok.clear();
      }
    };
  for (char c : text) {
    if (c == '(') {
      flush();
      stack.emplace_back();
    } else if (c == ')') {
      flush();
      if (stack.size() < 2) {
        throw std::runtime_error("unbalanced ')'");
      }
      SExpr node;
      node.list = true;
      node.items = std::move(stack.back());
      stack.pop_back();
      stack.back().push_back(std::move(node));
    } else if (std::isspace(static_cast<unsigned char>(c))) {
      flush();
    } else {
      tok += c;
    }
  }
  flush();
  if (stack.size() != 1) {
    throw std::runtime_error("unbalanced '('");
  }
  return stack[0];
}

// "?a ?b - t ?c" -> (?a t) (?b t) (?c object)
std::vector<Param> typedList(const std::vector<SExpr> & items, std::size_t from)
{
  std::vector<Param> out;
  std::vector<std::string> pending;
  for (std::size_t i = from; i < items.size(); ++i) {
    if (items[i].list) {
      continue;
    }
    if (items[i].atom == "-" && i + 1 < items.size()) {
      for (auto & p : pending) {
        out.push_back({p, items[i + 1].atom});
      }
      pending.clear();
      ++i;
    } else {
      pending.push_back(items[i].atom);
    }
  }
  for (auto & p : pending) {
    out.push_back({p, "object"});
  }
  return out;
}

const SExpr * section(const SExpr & tree, const std::string & key)
{
  for (const auto & n : tree.items) {
    if (n.head() == key) {
      return &n;
    }
  }
  return nullptr;
}

bool isTimeSpecifier(const SExpr & e)
{
  return (e.head() == "at" || e.head() == "over") && e.items.size() == 3 && !e.items[1].list &&
         (e.items[1].atom == "start" || e.items[1].atom == "end" || e.items[1].atom == "all");
}

void effectAtoms(const SExpr & e, std::vector<const SExpr *> & adds, std::vector<const SExpr *> & dels,
                 bool neg = false)
{
  if (!e.list || e.items.empty()) {
    return;
  }
  const auto & h = e.head();
  if (h == "and") {
    for (std::size_t i = 1; i < e.items.size(); ++i) {
      effectAtoms(e.items[i], adds, dels, neg);
    }
  } else if (h == "not" && e.items.size() > 1) {
    effectAtoms(e.items[1], adds, dels, !neg);
  } else if (h == "increase" || h == "decrease" || h == "assign" || h == "scale-up" || h == "scale-down") {
    return;
  } else if (isTimeSpecifier(e)) {
    effectAtoms(e.items[2], adds, dels, neg);
  } else if ((h == "when" || h == "forall") && e.items.size() > 2) {
    effectAtoms(e.items[2], adds, dels, neg);
  } else if (!h.empty()) {
    (neg ? dels : adds).push_back(&e);
  }
}

std::string atomString(const SExpr & e)
{
  std::string s = "(";
  for (std::size_t i = 0; i < e.items.size(); ++i) {
    s += (i ? " " : "") + e.items[i].atom;
  }
  return s + ")";
}

std::string trim(const std::string & s)
{
  const auto b = s.find_first_not_of(" \t\r\n");
  const auto e = s.find_last_not_of(" \t\r\n");
  return b == std::string::npos ? "" : s.substr(b, e - b + 1);
}

std::string ruleName(const std::string & prefix, const std::string & name)
{
  std::string r = prefix;
  for (char c : name) {
    r += std::isalnum(static_cast<unsigned char>(c)) ? c : '_';
  }
  return r;
}

}  // namespace

bool Domain::isSubtype(std::string type, const std::string & parent) const
{
  if (translation_only_types.count(type) || translation_only_types.count(parent)) {
    return type == parent;
  }
  std::set<std::string> seen;
  while (!type.empty() && !seen.count(type)) {
    if (type == parent) {
      return true;
    }
    seen.insert(type);
    auto it = types.find(type);
    type = it == types.end() ? "" : it->second;
  }
  return parent == "object";
}

Domain parseDomain(const std::string & text)
{
  Domain d;
  // predicate descriptions: comment lines right above the predicate
  const auto pos = toLower(text).find("(:predicates");
  if (pos != std::string::npos) {
    std::istringstream in(text.substr(pos + 12));
    std::string line;
    std::vector<std::string> last;
    while (std::getline(in, line)) {
      const auto s = trim(line);
      if (s == ")") {
        break;
      }
      if (!s.empty() && s[0] == ';') {
        last.push_back(trim(s.substr(s.find_first_not_of("; "))));
      } else if (!s.empty() && s[0] == '(') {
        const auto name = toLower(s.substr(1, s.find_first_of(" \t()", 1) - 1));
        if (!last.empty()) {
          std::string joined;
          for (auto & l : last) {
            joined += (joined.empty() ? "" : " ") + l;
          }
          d.descriptions[name] = joined;
        }
        last.clear();
      }
    }
  }

  const auto top = parse(stripComments(text));
  if (top.empty() || !top[0].list) {
    throw std::runtime_error("domain: no (define ...)");
  }
  const auto & tree = top[0];
  if (const auto * t = section(tree, ":types")) {
    for (auto & p : typedList(t->items, 1)) {
      d.types[p.var] = p.type;
    }
  }
  if (const auto * p = section(tree, ":predicates")) {
    for (std::size_t i = 1; i < p->items.size(); ++i) {
      const auto & pr = p->items[i];
      if (pr.list && !pr.head().empty()) {
        d.predicates[pr.head()] = typedList(pr.items, 1);
      }
    }
  }
  for (const auto & node : tree.items) {
    if (node.head() != ":action" && node.head() != ":durative-action") {
      continue;
    }
    if (node.items.size() > 1 && !node.items[1].list) {
      d.actions.push_back(node.items[1].atom);
    }
    for (std::size_t i = 0; i + 1 < node.items.size(); ++i) {
      if (node.items[i].list || node.items[i].atom != ":effect") {
        continue;
      }
      std::vector<const SExpr *> adds, dels;
      effectAtoms(node.items[i + 1], adds, dels);
      for (const auto * a : adds) {
        d.achievable.insert(a->head());
      }
      for (const auto * a : adds) {
        for (const auto * r : dels) {
          if (a->head() == r->head() && a->items.size() == r->items.size() &&
              atomString(*a) != atomString(*r))
          {
            std::vector<std::size_t> keys;
            for (std::size_t k = 1; k < a->items.size(); ++k) {
              if (a->items[k].atom == r->items[k].atom) {
                keys.push_back(k);
              }
            }
            d.functional[a->head()] = keys;
          }
        }
      }
    }
  }
  return d;
}

std::vector<Fact> parseProblemInit(const std::string & text)
{
  std::vector<Fact> out;
  const auto top = parse(stripComments(text));
  if (top.empty() || !top[0].list) {
    return out;
  }
  if (const auto * s = section(top[0], ":init")) {
    for (std::size_t i = 1; i < s->items.size(); ++i) {
      const auto & a = s->items[i];
      if (!a.list || a.head().empty()) {
        continue;  // numeric fluents "(= (f) 1)" have a list head; skipped as well
      }
      Fact f;
      bool flat = true;
      for (const auto & x : a.items) {
        flat = flat && !x.list;
        f.push_back(x.atom);
      }
      if (flat && f[0] != "=" && f[0] != "not") {
        out.push_back(std::move(f));
      }
    }
  }
  return out;
}

ProblemPart parseProblemPart(const std::string & text)
{
  const bool wrapped = toLower(text).find("(define") != std::string::npos;
  const std::string full = wrapped ? text : "(define (problem part) " + text + ")";
  return {parseProblemObjects(full), parseProblemInit(full)};
}

ObjectList parseProblemObjects(const std::string & text)
{
  ObjectList out;
  const auto top = parse(stripComments(text));
  if (top.empty() || !top[0].list) {
    return out;
  }
  if (const auto * s = section(top[0], ":objects")) {
    for (auto & p : typedList(s->items, 1)) {
      out.emplace_back(p.var, p.type);
    }
  }
  return out;
}

Grammar buildGrammar(const Domain & domain, const ObjectList & objects, bool allowNone, int maxAtoms)
{
  auto objs = [&](const std::string & type) {
      std::vector<std::string> out;
      for (const auto & [name, t] : objects) {
        if (domain.isSubtype(t, type)) {
          out.push_back(name);
        }
      }
      std::sort(out.begin(), out.end());
      return out;
    };
  Grammar g;
  std::vector<std::string> rules, atoms;
  std::map<std::string, std::vector<std::string>> typeRules;
  for (const auto & name : domain.achievable) {  // std::set: sorted
    auto it = domain.predicates.find(name);
    if (it == domain.predicates.end()) {
      continue;
    }
    bool fillable = true;
    for (auto & p : it->second) {
      fillable = fillable && !objs(p.type).empty();
    }
    if (!fillable) {
      continue;
    }
    std::string rule = "\"(" + name + "\"";
    for (auto & p : it->second) {
      const auto r = ruleName("t_", p.type);
      typeRules[r] = objs(p.type);
      rule += " \" \" " + r;
    }
    rule += " \")\"";
    const auto rn = ruleName("p_", name);
    rules.push_back(rn + " ::= " + rule);
    atoms.push_back(rn);
    g.goalPredicates.push_back(name);
  }
  const std::string root = "\"(and\" (\" \" atom){1," + std::to_string(maxAtoms) + "} \")\"";
  std::string ebnf = "root ::= " + (allowNone ? "\"NONE\" | " + root : root) + "\n";
  if (atoms.empty()) {
    return {allowNone ? "root ::= \"NONE\"\n" : "", {}};
  }
  ebnf += "atom ::= ";
  for (std::size_t i = 0; i < atoms.size(); ++i) {
    ebnf += (i ? " | " : "") + atoms[i];
  }
  ebnf += "\n";
  for (auto & r : rules) {
    ebnf += r + "\n";
  }
  for (auto & [r, names] : typeRules) {
    ebnf += r + " ::= ";
    for (std::size_t i = 0; i < names.size(); ++i) {
      ebnf += (i ? " | " : "") + std::string("\"") + names[i] + "\"";
    }
    ebnf += "\n";
  }
  g.ebnf = ebnf;
  return g;
}

Validation validate(const std::string & goalText, const Domain & domain,
                    const std::map<std::string, std::string> & objects,
                    const std::vector<std::string> & goalPredicates)
{
  Validation v;
  const auto goal = trim(goalText);
  if (goal == "NONE") {
    v.goal = "NONE";
    return v;
  }
  std::vector<SExpr> top;
  try {
    top = parse(goal);
  } catch (const std::exception & e) {
    v.notes.push_back(std::string("parse error: ") + e.what());
    return v;
  }
  if (top.size() != 1 || top[0].head() != "and") {
    v.notes.push_back("not an (and ...) goal");
    return v;
  }
  std::vector<std::string> errors;
  std::vector<std::vector<std::string>> atoms;
  for (std::size_t i = 1; i < top[0].items.size(); ++i) {
    const auto & a = top[0].items[i];
    if (!a.list || a.head().empty()) {
      errors.push_back("bad atom");
      continue;
    }
    const auto & name = a.head();
    if (std::find(goalPredicates.begin(), goalPredicates.end(), name) == goalPredicates.end()) {
      errors.push_back("predicate " + name + " not a goal predicate");
      continue;
    }
    const auto & params = domain.predicates.at(name);
    if (params.size() + 1 != a.items.size()) {
      errors.push_back(name + ": wrong arity");
      continue;
    }
    std::vector<std::string> atom = {name};
    bool ok = true;
    for (std::size_t k = 0; k < params.size(); ++k) {
      const auto & arg = a.items[k + 1].atom;
      auto it = objects.find(arg);
      if (a.items[k + 1].list || it == objects.end() || !domain.isSubtype(it->second, params[k].type)) {
        errors.push_back(name + ": wrong object " + arg);
        ok = false;
        break;
      }
      atom.push_back(arg);
    }
    if (ok && std::find(atoms.begin(), atoms.end(), atom) == atoms.end()) {
      atoms.push_back(atom);
    }
  }
  if (!errors.empty() || atoms.empty()) {
    v.notes = errors.empty() ? std::vector<std::string>{"empty goal"} : errors;
    return v;
  }
  // mutually exclusive atoms: keep the last mention ("... then return to X")
  std::vector<std::vector<std::string>> kept;
  auto str = [](const std::vector<std::string> & a) {
      std::string s = "(";
      for (std::size_t i = 0; i < a.size(); ++i) {
        s += (i ? " " : "") + a[i];
      }
      return s + ")";
    };
  for (auto it = atoms.rbegin(); it != atoms.rend(); ++it) {
    const auto & a = *it;
    auto f = domain.functional.find(a[0]);
    bool clash = false;
    if (f != domain.functional.end()) {
      for (const auto & k : kept) {
        if (k[0] != a[0]) {
          continue;
        }
        bool same = true;
        for (auto j : f->second) {
          same = same && j < k.size() && j < a.size() && k[j] == a[j];
        }
        clash = clash || same;
      }
    }
    if (clash) {
      v.notes.push_back("dropped " + str(a) + " (conflicts with later goal)");
    } else {
      kept.insert(kept.begin(), a);
    }
  }
  std::string out = "(and";
  for (auto & a : kept) {
    out += " " + str(a);
  }
  v.goal = out + ")";
  return v;
}

}  // namespace robot_planner::nl
