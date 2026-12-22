#include "robot_planner/nl/talk.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>

#include "robot_planner/nl/text.hpp"

namespace robot_planner::nl
{
namespace
{

bool ru(const std::string & language) {return language != "en";}

std::string join(const std::vector<std::string> & v, const std::string & sep)
{
  std::string out;
  for (std::size_t i = 0; i < v.size(); ++i) {
    out += (i ? sep : "") + v[i];
  }
  return out;
}

bool startsWith(const std::string & s, const std::string & p) {return s.rfind(p, 0) == 0;}

bool anyPrefix(const std::vector<std::string> & ws, const std::vector<std::string> & prefixes)
{
  for (const auto & w : ws) {
    for (const auto & p : prefixes) {
      if (startsWith(w, p)) {
        return true;
      }
    }
  }
  return false;
}

bool has(const std::vector<std::string> & ws, const std::string & w)
{
  return std::find(ws.begin(), ws.end(), w) != ws.end();
}

std::string percent(double p)
{
  char buf[16];
  std::snprintf(buf, sizeof(buf), "%.0f", std::clamp(p, 0.0, 100.0));
  return buf;
}

std::string batteryText(const RobotFacts & f, bool r)
{
  if (!f.battery_configured) {
    return r ? "Датчик заряда не подключён." : "No battery sensor is connected.";
  }
  if (!f.battery_percent) {
    return r ? "Не знаю: данные о заряде не приходят." : "I don't know: no battery data is coming in.";
  }
  std::string s = (r ? "Заряд " : "Battery at ") + percent(*f.battery_percent) + "%";
  if (f.charging && *f.charging) {
    s += r ? ", заряжаюсь" : ", charging";
  }
  return s + ".";
}

std::string placeText(const RobotFacts & f, bool r)
{
  if (!f.place) {
    return r ? "Не знаю, где я: положение на карте не определено." : "I don't know where I am on the map.";
  }
  return (r ? "Я в зоне «" : "I am in \"") + *f.place + (r ? "»." : "\".");
}

std::string taskText(const RobotFacts & f, bool r)
{
  if (f.task_active) {
    return (r ? "Выполняю задачу (" : "Working on a task (") + f.task + ").";
  }
  if (f.task.empty()) {
    return r ? "Сейчас ничего не делаю." : "I'm not doing anything right now.";
  }
  return (r ? "Сейчас ничего не делаю. Последняя задача: " : "Idle. Last task: ") + f.task + ".";
}

std::string placesText(const RobotFacts & f, bool r)
{
  if (f.places.empty()) {
    return r ? "Мест на карте пока нет." : "There are no places on the map yet.";
  }
  return (r ? "Места на карте: " : "Places on the map: ") + join(f.places, ", ") + ".";
}

std::string abilitiesText(const RobotFacts & f, bool r)
{
  std::string s;
  if (f.abilities.empty()) {
    s = r ? "Задач я пока выполнять не умею." : "I can't do any tasks yet.";
  } else {
    s = (r ? "Я умею " : "I can ") + join(f.abilities, ", ") + ".";
  }
  if (!f.places.empty()) {
    s += (r ? " Места на карте: " : " Places on the map: ") + join(f.places, ", ") + ".";
    s += r ? " Например: «Поезжай в " + f.places.front() + "»." :
      " For example: \"Go to " + f.places.front() + "\".";
  }
  return s;
}

std::string knowledgeText(const RobotFacts & f, bool r)
{
  // Everything the planning model holds: the map (zones, passages), the robot, other facts.
  std::vector<std::string> parts;
  if (!f.places.empty()) {
    const auto n = f.places.size();
    const char * zones = (n % 10 == 1 && n % 100 != 11) ? " зона: " :
      (n % 10 >= 2 && n % 10 <= 4 && (n % 100 < 12 || n % 100 > 14)) ? " зоны: " : " зон: ";
    parts.push_back((r ? "на карте " + std::to_string(n) + zones :
      std::to_string(f.places.size()) + " zones on the map: ") + join(f.places, ", "));
  }
  if (f.place) {
    parts.push_back((r ? "я в зоне «" : "I am in \"") + *f.place + (r ? "»" : "\""));
  }
  if (!f.links.empty()) {
    parts.push_back((r ? "проходы: " : "passages: ") + join(f.links, ", "));
  }
  std::vector<std::string> other;
  for (const auto & w : f.world) {
    if (!f.place || w.find("«" + *f.place + "»") == std::string::npos || w.find(r ? "робот" : "robot") != 0) {
      other.push_back(w);
    }
  }
  if (!other.empty()) {
    const std::size_t n = std::min<std::size_t>(other.size(), 10);
    std::string o = join(std::vector<std::string>(other.begin(), other.begin() + static_cast<long>(n)), "; ");
    if (other.size() > n) {
      o += (r ? " и ещё " : " and ") + std::to_string(other.size() - n) + (r ? " фактов" : " more facts");
    }
    parts.push_back(o);
  }
  if (parts.empty()) {
    return r ? "Об обстановке я пока ничего не знаю." : "I don't know anything about the surroundings yet.";
  }
  std::string s = (r ? "Я знаю: " : "I know: ") + join(parts, "; ") + ".";
  if (f.links.empty() && f.world.size() <= 1) {
    s += r ? " Людей и предметов на карте пока нет." : " No people or things are on the map yet.";
  }
  return s;
}

std::string neighborsText(const RobotFacts & f, bool r)
{
  if (f.neighbors.empty()) {
    return r ? "Не знаю, какое это место." : "I don't know that place.";
  }
  std::vector<std::string> parts;
  for (const auto & [name, next] : f.neighbors) {
    if (next.empty()) {
      parts.push_back((r ? "Не знаю соседей «" : "I don't know what is next to \"") + name + (r ? "»." : "\"."));
    } else {
      parts.push_back((r ? "Рядом с «" : "Next to \"") + name + (r ? "»: " : "\": ") + join(next, ", ") + ".");
    }
  }
  return join(parts, " ");
}

std::string aboutText(const RobotFacts & f, bool r)
{
  std::vector<std::string> parts;
  for (const auto & [name, facts] : f.mentioned) {
    if (facts.empty()) {
      parts.push_back((r ? "Про «" : "I know nothing about \"") + name + (r ? "» я ничего не знаю." : "\"."));
    } else {
      parts.push_back(join(facts, "; ") + ".");
    }
  }
  return join(parts, " ");
}

}  // namespace

std::string renderFact(const Fact & fact, const std::function<std::string(const std::string &)> & name,
                       const std::map<std::string, std::string> & overrides, const std::string & language)
{
  static const std::map<std::string, std::pair<std::string, std::string>> known = {
    {"at", {"{1} в зоне «{2}»", "{1} is in \"{2}\""}},
    {"person_at", {"{1} в зоне «{2}»", "{1} is in \"{2}\""}},
    {"visited", {"зона «{1}» уже посещена", "\"{1}\" has been visited"}},
    {"patrol_point", {"зона «{1}» — точка патруля", "\"{1}\" is a patrol point"}},
    {"following", {"{1} следует за {2}", "{1} is following {2}"}},
    {"found", {"{1} нашёл {2}", "{1} has found {2}"}},
    {"video_active", {"{1} ведёт видеонаблюдение", "{1} is recording video"}},
  };
  if (fact.empty()) {
    return {};
  }
  std::string tpl;
  if (auto o = overrides.find(fact[0]); o != overrides.end()) {
    tpl = o->second;
  } else if (auto k = known.find(fact[0]); k != known.end()) {
    tpl = ru(language) ? k->second.first : k->second.second;
  }
  if (tpl.empty()) {
    std::vector<std::string> args;
    for (std::size_t i = 1; i < fact.size(); ++i) {
      args.push_back(name(fact[i]));
    }
    return fact[0] + "(" + join(args, ", ") + ")";
  }
  for (std::size_t i = 1; i < fact.size(); ++i) {
    const std::string key = "{" + std::to_string(i) + "}";
    for (auto p = tpl.find(key); p != std::string::npos; p = tpl.find(key)) {
      tpl.replace(p, key.size(), name(fact[i]));
    }
  }
  return tpl;
}

std::vector<std::string> describeActions(const std::vector<std::string> & actions,
                                         const std::map<std::string, std::string> & overrides,
                                         const std::string & language)
{
  static const std::map<std::string, std::pair<std::string, std::string>> known = {
    {"move", {"ездить в места на карте", "drive to places on the map"}},
    {"visit", {"объезжать места", "visit places"}},
    {"patrol_move", {"патрулировать", "patrol"}},
    {"follow_person", {"ехать за человеком", "follow a person"}},
    {"search", {"искать людей и предметы", "search for people and things"}},
    {"wait", {"ждать на месте", "wait in place"}},
    {"wait_and_watch", {"ждать и наблюдать", "wait and watch"}},
    {"charge", {"ехать на зарядку", "go to the charger"}},
    {"pickup", {"брать предметы", "pick things up"}},
    {"drop", {"оставлять предметы", "drop things off"}},
  };
  std::vector<std::string> out;
  for (const auto & a : actions) {
    std::string text;
    if (auto o = overrides.find(a); o != overrides.end()) {
      text = o->second;
    } else if (auto k = known.find(a); k != known.end()) {
      text = ru(language) ? k->second.first : k->second.second;
    }
    if (!text.empty() && std::find(out.begin(), out.end(), text) == out.end()) {
      out.push_back(text);
    }
  }
  return out;
}

std::optional<std::string> factAnswer(const std::string & text, const RobotFacts & facts,
                                      const std::string & language)
{
  const bool r = ru(language);
  const auto ws = words(text);
  std::size_t content_words = 0;
  for (const auto & w : ws) {
    content_words += !isStopWord(w) && w != "ну" && w != "а" && w != "ты" && w != "у" && w != "тебя";
  }
  // Several questions in one phrase ("где ты и какие зоны рядом?") get several answers.
  std::vector<std::string> parts;
  // Clock: "сколько время?", "который час", "какое сегодня число?", "дата какая".
  if (!facts.time.empty() && (anyPrefix(ws, {"врем", "час"}) || has(ws, "time")) &&
    (has(ws, "сколько") || has(ws, "который") || has(ws, "какое") || has(ws, "what") || content_words <= 2))
  {
    parts.push_back((r ? "Сейчас " : "It is ") + facts.time + ".");
  }
  if (!facts.date.empty() && (anyPrefix(ws, {"числ", "дата", "дату", "date"}) ||
    (has(ws, "сегодня") && anyPrefix(ws, {"день", "какой", "какое"})) || (has(ws, "today") && has(ws, "what"))))
  {
    parts.push_back((r ? "Сегодня " : "Today is ") + facts.date + ".");
  }
  if (anyPrefix(ws, {"заряд", "батаре", "аккум", "battery", "charge"})) {
    parts.push_back(batteryText(facts, r));
  }
  const bool self_place = (has(ws, "где") && (has(ws, "ты") || has(ws, "вы"))) ||
    (has(ws, "where") && has(ws, "you")) || anyPrefix(ws, {"находишь", "местоположен"});
  if (self_place) {
    parts.push_back(placeText(facts, r));
  }
  // "какие соседние с туалетами зоны?", "что рядом с кухней", "какие зоны рядом с тобой".
  const bool near = anyPrefix(ws, {"сосед", "рядом", "граничит", "примыка", "смежн", "соприкаса", "near",
      "next", "adjacent", "neighbo"});
  if (near && !facts.mentioned.empty()) {
    parts.push_back(neighborsText(facts, r));
  } else if (near) {
    if (!facts.place) {
      parts.push_back(r ? "Не знаю, где я, поэтому не знаю и соседних зон." :
        "I don't know where I am, so I don't know the neighbouring zones.");
    } else if (facts.place_neighbors.empty()) {
      parts.push_back((r ? "Не знаю соседей зоны «" : "I don't know what is next to \"") + *facts.place +
        (r ? "»." : "\"."));
    } else {
      parts.push_back((r ? "Рядом с «" : "Next to \"") + *facts.place + (r ? "»: " : "\": ") +
        join(facts.place_neighbors, ", ") + ".");
    }
  }
  // Where is / what about a named object; also a bare mention ("ну зона wc").
  std::size_t content = 0;
  for (const auto & w : ws) {
    content += !isStopWord(w) && w != "ну" && w != "зона" && w != "зону" && w != "zone";
  }
  if (!near && !facts.mentioned.empty() &&
    (has(ws, "где") || has(ws, "where") || has(ws, "про") || has(ws, "about") ||
    anyPrefix(ws, {"знаешь", "известн", "know"}) || content <= facts.mentioned.size() + 1))
  {
    parts.push_back(aboutText(facts, r));
  } else if ((anyPrefix(ws, {"знаешь", "известн", "обстановк"}) && (has(ws, "что") || has(ws, "ты"))) ||
    (has(ws, "what") && has(ws, "know")))
  {
    parts.push_back(knowledgeText(facts, r));
  }
  if ((has(ws, "что") && anyPrefix(ws, {"делаешь", "делаете"})) || anyPrefix(ws, {"занят", "статус"}) ||
    has(ws, "status") || (has(ws, "what") && has(ws, "doing")))
  {
    parts.push_back(taskText(facts, r));
  }
  // Broad questions only when nothing more specific matched.
  if (parts.empty() && (anyPrefix(ws, {"зон", "мест", "комнат", "помещен"}) &&
    (anyPrefix(ws, {"как", "куда", "список", "знаешь", "есть", "перечисл", "назов"}))) ||
    (parts.empty() && (has(ws, "zones") || has(ws, "places") || has(ws, "rooms")) &&
    (has(ws, "what") || has(ws, "which"))))
  {
    parts.push_back(placesText(facts, r));
  }
  if (parts.empty() && anyPrefix(ws, {"задач", "task"}) && content_words <= 3) {
    parts.push_back(has(ws, "сейчас") || has(ws, "now") || anyPrefix(ws, {"текущ", "current"}) ?
      taskText(facts, r) : abilitiesText(facts, r));
  }
  if (parts.empty() && (anyPrefix(ws, {"умеешь", "можешь", "умеете", "можете", "способен", "команд"}) ||
    (has(ws, "can") && has(ws, "you"))))
  {
    parts.push_back(abilitiesText(facts, r));
  }
  if (!parts.empty()) {
    return join(parts, " ");
  }
  return std::nullopt;
}

std::vector<ChatMessage> talkPrompt(const std::string & text, const RobotFacts & facts,
                                    const std::string & language,
                                    const std::vector<std::pair<std::string, std::string>> & history)
{
  const bool r = ru(language);
  const std::string name = facts.name.empty() ? (r ? "робот" : "a robot") : facts.name;
  std::string sys = r ?
    "Ты — " + name + ", мобильный робот, дружелюбный собеседник с чувством юмора. Оператор пишет "
    "тебе в чат. Отвечай по-русски, живо и по-человечески, обычно в 1-3 предложениях. Можешь "
    "шутить, рассказывать анекдоты и болтать на любые темы. Если чего-то не знаешь, честно скажи. "
    "Не выдумывай фактов о себе: про себя опирайся только на справку ниже и говори о ней, только "
    "если спрашивают про тебя. Задания на поездки ты получаешь отдельными командами, здесь не "
    "обещай их выполнить.\n" :
    "You are " + name + ", a mobile robot and a friendly, witty conversation partner. The operator "
    "chats with you. Reply in English, naturally, usually in 1-3 sentences. You may joke, tell "
    "jokes and chat about anything. If you don't know something, say so. Don't make up facts about "
    "yourself: use only the notes below, and only when asked about yourself. Trips are separate "
    "commands, don't promise them here.\n";
  sys += r ? "Справка о тебе:\n" : "Notes about you:\n";
  sys += "- " + abilitiesText(facts, r) + "\n";
  if (!facts.date.empty()) {
    sys += (r ? "- Сегодня " : "- Today is ") + facts.date + (r ? ", время " : ", time ") + facts.time + ".\n";
  }
  std::vector<ChatMessage> m{{"system", sys}};
  for (const auto & [q, a] : history) {
    m.push_back({"user", q});
    m.push_back({"assistant", a});
  }
  m.push_back({"user", text});
  return m;
}

std::string cleanReply(const std::string & raw, std::size_t max_bytes, int max_sentences)
{
  std::string s = raw;
  if (auto e = s.find("</think>"); e != std::string::npos) {
    s = s.substr(e + 8);
  } else if (auto b = s.find("<think>"); b != std::string::npos) {
    s = s.substr(0, b);
  }
  for (const char * tag : {"<|im_end|>", "<|im_start|>", "<|eot_id|>"}) {
    if (auto p = s.find(tag); p != std::string::npos) {
      s = s.substr(0, p);
    }
  }
  for (auto & c : s) {
    if (c == '\n' || c == '\r' || c == '\t') {
      c = ' ';
    }
  }
  // Drop sentences the model repeats ("42 — это число... 42 — это число...").
  {
    std::string out, sentence;
    std::vector<std::string> seen;
    auto flush = [&]() {
        const auto b = sentence.find_first_not_of(' ');
        if (b != std::string::npos) {
          std::string key = toLower(sentence.substr(b));
          if (std::find(seen.begin(), seen.end(), key) == seen.end()) {
            seen.push_back(key);
            out += sentence;
          }
        }
        sentence.clear();
      };
    for (std::size_t i = 0; i < s.size(); ++i) {
      sentence += s[i];
      if ((s[i] == '.' || s[i] == '!' || s[i] == '?') && (i + 1 == s.size() || s[i + 1] == ' ')) {
        flush();
      }
    }
    flush();
    s = out;
  }
  // At most max_sentences sentences.
  int sentences = 0;
  for (std::size_t i = 0; i < s.size(); ++i) {
    if ((s[i] == '.' || s[i] == '!' || s[i] == '?') && (i + 1 == s.size() || s[i + 1] == ' ') &&
      ++sentences == max_sentences)
    {
      s = s.substr(0, i + 1);
      break;
    }
  }
  if (s.size() > max_bytes) {
    std::size_t end = max_bytes;
    while (end > 0 && (static_cast<unsigned char>(s[end]) & 0xC0) == 0x80) {
      --end;
    }
    s = s.substr(0, end) + "…";
  }
  const auto b = s.find_first_not_of(' ');
  const auto e = s.find_last_not_of(' ');
  return b == std::string::npos ? std::string() : s.substr(b, e - b + 1);
}

std::pair<std::string, std::string> dateTimeText(long long unix_seconds, int utc_offset_min,
                                                 const std::string & language)
{
  std::time_t t = static_cast<std::time_t>(unix_seconds);
  std::tm tm{};
  if (utc_offset_min < -24 * 60) {
    localtime_r(&t, &tm);
  } else {
    t += static_cast<std::time_t>(utc_offset_min) * 60;
    gmtime_r(&t, &tm);
  }
  static const char * months_ru[] = {"января", "февраля", "марта", "апреля", "мая", "июня", "июля",
    "августа", "сентября", "октября", "ноября", "декабря"};
  static const char * days_ru[] = {"воскресенье", "понедельник", "вторник", "среда", "четверг",
    "пятница", "суббота"};
  static const char * months_en[] = {"January", "February", "March", "April", "May", "June", "July",
    "August", "September", "October", "November", "December"};
  static const char * days_en[] = {"Sunday", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday",
    "Saturday"};
  char hm[8];
  std::snprintf(hm, sizeof(hm), "%02d:%02d", tm.tm_hour, tm.tm_min);
  const std::string y = std::to_string(tm.tm_year + 1900);
  std::string date = ru(language) ?
    std::to_string(tm.tm_mday) + " " + months_ru[tm.tm_mon] + " " + y + " года, " + days_ru[tm.tm_wday] :
    std::string(days_en[tm.tm_wday]) + ", " + months_en[tm.tm_mon] + " " + std::to_string(tm.tm_mday) +
    ", " + y;
  return {date, hm};
}

}  // namespace robot_planner::nl
