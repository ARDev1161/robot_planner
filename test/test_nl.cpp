// nl translator tests with a scripted fake LLM (no model needed).
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "robot_planner/nl/llm_types.hpp"
#include "robot_planner/nl/pddl.hpp"
#include "robot_planner/nl/text.hpp"
#include "robot_planner/nl/talk.hpp"
#include "robot_planner/nl/translator.hpp"

using namespace robot_planner::nl;

namespace
{

std::string readFile(const std::string & path)
{
  std::ifstream in(path);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

const std::string kDomain = readFile(std::string(TEST_SOURCE_DIR) + "/pddl/domain.pddl");

NlSpec spec()
{
  return NlSpec::fromJson(nlohmann::json::parse(readFile(std::string(TEST_SOURCE_DIR) +
         "/config/nl_objects.json")));
}

struct FakeLlm
{
  std::deque<std::string> outputs;
  std::vector<std::string> grammars;
  std::vector<std::vector<ChatMessage>> prompts;

  GenerateFn fn()
  {
    return [this](const std::vector<ChatMessage> & m, const std::string & g, int) {
             prompts.push_back(m);
             grammars.push_back(g);
             if (outputs.empty()) {
               throw std::runtime_error("fake llm: no output left");
             }
             auto t = outputs.front();
             outputs.pop_front();
             return Generation{t, 0.01};
           };
  }
};

}  // namespace

TEST(Text, WordsStemTranslit)
{
  EXPECT_EQ(words("Поедь на БАЗУ, потом!"), (std::vector<std::string>{"поедь", "на", "базу", "потом"}));
  EXPECT_EQ(stem("базу"), stem("база"));
  EXPECT_EQ(stem("Марией"), stem("Мария"));
  EXPECT_EQ(stem("лабораторию"), stem("лаборатория"));
  EXPECT_TRUE(stemsMatch(stem("зарядная"), stem("зарядка")));
  EXPECT_FALSE(stemsMatch(stem("кухня"), stem("холл")));
  EXPECT_EQ(translit("Мария"), "Mariya");
  EXPECT_EQ(translit("зарядная станция"), "zaryadnaya_stantsiya");
  EXPECT_EQ(charCount("кухня"), 5u);
  EXPECT_TRUE(isCancel("Не знаю"));
}

TEST(Pddl, DomainGrammarValidate)
{
  const auto d = parseDomain(kDomain);
  EXPECT_EQ(d.achievable, (std::set<std::string>{"at", "following", "found", "video_active", "visited"}));
  ASSERT_TRUE(d.functional.count("at"));
  EXPECT_EQ(d.functional.at("at"), (std::vector<std::size_t>{1}));
  EXPECT_TRUE(d.isSubtype("person", "target"));
  EXPECT_FALSE(d.isSubtype("location", "target"));
  EXPECT_EQ(d.descriptions.at("visited"), "Предикат для отмечания посещённой локации");

  const ObjectList objs = {{"r1", "robot"}, {"kitchen", "location"}, {"hall", "location"}, {"ivan", "person"}};
  const auto g = buildGrammar(d, objs);
  EXPECT_NE(g.ebnf.find("root ::= \"NONE\" | \"(and\" (\" \" atom){1,6} \")\""), std::string::npos);
  EXPECT_NE(g.ebnf.find("t_target ::= \"ivan\""), std::string::npos);

  const std::map<std::string, std::string> lower = {{"r1", "robot"}, {"kitchen", "location"},
    {"hall", "location"}, {"ivan", "person"}};
  auto v = validate("(and (visited hall) (at r1 hall) (at r1 kitchen))", d, lower, g.goalPredicates);
  ASSERT_TRUE(v.goal);
  EXPECT_EQ(*v.goal, "(and (visited hall) (at r1 kitchen))");
  EXPECT_EQ(v.notes.size(), 1u);
  EXPECT_FALSE(validate("(and (found r1 kitchen))", d, lower, g.goalPredicates).goal);
  EXPECT_FALSE(validate("(at r1 kitchen)", d, lower, g.goalPredicates).goal);
  EXPECT_EQ(*validate("NONE", d, lower, g.goalPredicates).goal, "NONE");

  const auto p = parseProblemObjects("(define (problem p) (:domain d) (:objects a b - room r - robot) (:init))");
  EXPECT_EQ(p, (ObjectList{{"a", "room"}, {"b", "room"}, {"r", "robot"}}));
}

TEST(Translator, AnnotateAndLabels)
{
  FakeLlm llm;
  auto s = spec();
  Translator tr(llm.fn(), kDomain, s.objects, s);
  EXPECT_EQ(tr.label("maria"), "Mariya");
  EXPECT_EQ(tr.label("hall"), "holl");
  EXPECT_EQ(tr.annotate("Найди Марию и Ивана"), "Найди Марию [=Mariya] и Ивана [=Ivan]");
  // A name that only repeats its label (зарядка -> zaryadka) is not listed again.
  EXPECT_NE(tr.systemPrompt().find("zaryadka - location\n"), std::string::npos);
  tr.learn("база", "charger");
  tr.setObjects(s.objects);
  EXPECT_NE(tr.systemPrompt().find("zaryadka - location (база)"), std::string::npos);
}

TEST(Translator, AskLearnAndReuse)
{
  const auto syn = std::filesystem::temp_directory_path() / "nl_test_synonyms.json";
  std::filesystem::remove(syn);
  FakeLlm llm;
  auto s = spec();
  Translator tr(llm.fn(), kDomain, s.objects, s, syn.string());
  Conversation c(tr);

  llm.outputs = {"(and (at robot kukhnya))"};
  auto [q, r1] = c.handle("Поедь на базу");
  EXPECT_EQ(r1.kind, "ask");
  EXPECT_EQ(q, "Что значит «на базу»?");
  EXPECT_TRUE(c.pending());
  // the model saw few-shot turns built from this world's objects and the robot label
  EXPECT_EQ(llm.prompts.back()[1].content.rfind("Command: Едь в ", 0), 0u);
  EXPECT_EQ(llm.prompts.back()[2].content.rfind("(and (at robot ", 0), 0u);

  llm.outputs = {"(and (at robot zaryadka))"};
  auto [a, r2] = c.handle("это зарядная станция");  // resolved by words, one LLM call for the command
  EXPECT_EQ(r2.kind, "goal");
  EXPECT_EQ(r2.goal, "(and (at robot1 charger))");
  EXPECT_EQ(a, "Понял: «базу» — это зарядка. Выполняю.");
  EXPECT_EQ(tr.learned().at("charger"), (std::vector<std::string>{"базу"}));
  EXPECT_TRUE(std::filesystem::exists(syn));

  llm.outputs = {"(and (at robot zaryadka))"};
  EXPECT_EQ(tr.annotate("Возвращайся на базу"), "Возвращайся на базу [=zaryadka]");
  EXPECT_EQ(c.handle("Возвращайся на базу").second.kind, "goal");

  // a new translator reads the learned words back
  Translator tr2(llm.fn(), kDomain, s.objects, s, syn.string());
  EXPECT_EQ(tr2.annotate("на базу"), "на базу [=zaryadka]");
  std::filesystem::remove(syn);
}

TEST(Translator, NoneAskAndCancel)
{
  FakeLlm llm;
  auto s = spec();
  Translator tr(llm.fn(), kDomain, s.objects, s);
  Conversation c(tr);
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("Съезди в переговорку").first, "Что значит «в переговорку»?");
  EXPECT_EQ(c.handle("не знаю").second.kind, "cancelled");
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("Какая погода в Москве?").second.kind, "none");
  llm.outputs = {"(and (visited holl) (visited laboratoriya) (at robot laboratoriya) (at robot zaryadka))"};
  auto r = c.handle("Объезди холл и лабораторию, потом вернись на зарядку").second;
  EXPECT_EQ(r.kind, "goal");
  EXPECT_EQ(r.goal, "(and (visited hall) (visited lab) (at robot1 charger))");
}

TEST(Translator, ResolveByModelAndObjectsUpdate)
{
  FakeLlm llm;
  auto s = spec();
  Translator tr(llm.fn(), kDomain, s.objects, s);
  llm.outputs = {"Ivan"};
  EXPECT_EQ(tr.resolve("петю", "это наш программист"), std::optional<std::string>("ivan"));
  EXPECT_NE(llm.grammars.back().find("\"unknown\""), std::string::npos);

  tr.setObjects({{"robot1", "robot"}, {"room_1", "room"}, {"room_2", "room"}});  // room -> location
  EXPECT_NE(tr.grammar().find("t_location ::= \"room_1\" | \"room_2\""), std::string::npos);
  EXPECT_EQ(tr.grammar().find("p_found"), std::string::npos);  // no targets on this map
}

TEST(Translator, ZoneNamesFromTheMap)
{
  FakeLlm llm;
  auto s = spec();
  const ObjectList objs = {{"robot1", "robot"}, {"zone_3", "zone"}, {"zone_4", "zone"}};
  s.type_map["zone"] = "location";
  Translator tr(llm.fn(), kDomain, objs, s);
  EXPECT_EQ(tr.annotate("Поезжай в переговорку"), "Поезжай в переговорку");
  tr.setExtraNames({{"zone_3", {"переговорка", "митинг-рум"}}});
  tr.setObjects(objs);
  EXPECT_EQ(tr.label("zone_3"), "peregovorka");
  EXPECT_EQ(tr.annotate("Поезжай в переговорку"), "Поезжай в переговорку [=peregovorka]");
  EXPECT_EQ(tr.displayName("zone_3"), "переговорка");
  llm.outputs = {"(and (at robot peregovorka))"};
  const auto r = tr.translate("Поезжай в переговорку");
  EXPECT_EQ(r.kind, "goal");
  EXPECT_EQ(r.goal, "(and (at robot1 zone_3))");
}

TEST(Talk, DomainActionsAndAbilities)
{
  const auto d = parseDomain(kDomain);
  ASSERT_FALSE(d.actions.empty());
  EXPECT_EQ(d.actions.front(), "move");
  const auto ab = describeActions(d.actions, {{"wait", ""}}, "ru");
  EXPECT_NE(std::find(ab.begin(), ab.end(), "ездить в места на карте"), ab.end());
  EXPECT_EQ(std::find(ab.begin(), ab.end(), "ждать на месте"), ab.end());  // hidden by override
}

TEST(Talk, FactAnswers)
{
  RobotFacts f;
  EXPECT_EQ(*factAnswer("сколько у тебя заряда", f, "ru"), "Датчик заряда не подключён.");
  f.battery_configured = true;
  EXPECT_EQ(*factAnswer("Какой заряд батареи?", f, "ru"), "Не знаю: данные о заряде не приходят.");
  f.battery_percent = 76.4;
  f.charging = true;
  EXPECT_EQ(*factAnswer("сколько у тебя заряда", f, "ru"), "Заряд 76%, заряжаюсь.");
  EXPECT_EQ(*factAnswer("где ты?", f, "ru"), "Не знаю, где я: положение на карте не определено.");
  f.place = "кухня";
  EXPECT_EQ(*factAnswer("Где ты сейчас находишься", f, "ru"), "Я в зоне «кухня».");
  f.abilities = {"ездить в места на карте", "искать людей и предметы"};
  f.places = {"кухня", "холл"};
  EXPECT_EQ(*factAnswer("что ты умеешь", f, "ru"),
    "Я умею ездить в места на карте, искать людей и предметы. Места на карте: кухня, холл. "
    "Например: «Поезжай в кухня».");
  EXPECT_EQ(*factAnswer("какие зоны есть", f, "ru"), "Места на карте: кухня, холл.");
  EXPECT_EQ(factAnswer("а какая задача для тебя", f, "ru")->substr(0, 11), "Я умею");
  EXPECT_EQ(factAnswer("задача", f, "ru")->substr(0, 11), "Я умею");
  EXPECT_EQ(*factAnswer("какая задача сейчас?", f, "ru"), "Сейчас ничего не делаю.");
  EXPECT_EQ(*factAnswer("что делаешь?", f, "ru"), "Сейчас ничего не делаю.");
  f.task = "planned: move";
  f.task_active = true;
  EXPECT_EQ(*factAnswer("Чем занят?", f, "ru"), "Выполняю задачу (planned: move).");
  EXPECT_EQ(*factAnswer("что ты знаешь", f, "ru"),
    "Я знаю: на карте 2 зоны: кухня, холл; я в зоне «кухня». Людей и предметов на карте пока нет.");
  f.world = {"робот в зоне «кухня»", "зона «холл» уже посещена"};
  EXPECT_EQ(*factAnswer("Что тебе известно?", f, "ru"),
    "Я знаю: на карте 2 зоны: кухня, холл; я в зоне «кухня»; зона «холл» уже посещена.");
  f.mentioned = {{"Мария", {"Мария в зоне «холл»"}}, {"Иван", {}}};
  EXPECT_EQ(*factAnswer("Где Мария и Иван?", f, "ru"),
    "Мария в зоне «холл». Про «Иван» я ничего не знаю.");
  f.mentioned.clear();  // the node fills it from the phrase itself
  EXPECT_FALSE(factAnswer("привет", f, "ru"));
  EXPECT_FALSE(factAnswer("как дела?", f, "ru"));
  EXPECT_EQ(factAnswer("What can you do?", f, "en")->substr(0, 6), "I can ");
}

TEST(Talk, RenderFactAndCleanReply)
{
  auto name = [](const std::string & o) {return o == "maria" ? std::string("Мария") : o;};
  EXPECT_EQ(renderFact({"person_at", "maria", "hall"}, name, {}, "ru"), "Мария в зоне «hall»");
  EXPECT_EQ(renderFact({"odd", "maria", "x"}, name, {}, "ru"), "odd(Мария, x)");
  EXPECT_EQ(renderFact({"odd", "maria"}, name, {{"odd", "{1} странная"}}, "ru"), "Мария странная");

  EXPECT_EQ(cleanReply("<think>\n\n</think>\n\nПривет! Я робот. Чем помочь? Ещё.", 700, 2), "Привет! Я робот.");
  EXPECT_EQ(cleanReply("Раз. Два. Три. Четыре. Пять."), "Раз. Два. Три. Четыре.");
  EXPECT_EQ(cleanReply("Здравствуйте<|im_end|>мусор"), "Здравствуйте");
  EXPECT_EQ(cleanReply("абвгд", 5), "аб…");
  EXPECT_TRUE(isQuestion("сколько заряда в батарее"));
  EXPECT_TRUE(isQuestion("ну на роботе сколько заряда"));
  EXPECT_TRUE(isQuestion("а где ты"));
  EXPECT_FALSE(isQuestion("Съезди в переговорку"));
}

TEST(Talk, ConversationOtherHandler)
{
  FakeLlm llm;
  auto s = spec();
  Translator tr(llm.fn(), kDomain, s.objects, s);
  Conversation c(tr);
  std::vector<std::string> asked;
  c.setOtherHandler([&](const std::string & t, bool facts_only) {
      asked.push_back(t);
      if (t.find("заряд") != std::string::npos) {
        return std::string("Заряд 50%.");
      }
      return std::string(t == "привет" && !facts_only ? "Привет!" : "");
    });
  llm.outputs = {"NONE"};
  auto [reply, r] = c.handle("привет");
  EXPECT_EQ(reply, "Привет!");
  EXPECT_EQ(r.kind, "none");
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("Какая погода в Москве?").first, "Это не задача для меня.");  // empty -> default
  llm.outputs = {"(and (at robot kukhnya))"};
  EXPECT_EQ(c.handle("Поезжай на кухню").second.kind, "goal");
  EXPECT_EQ(asked.size(), 2u);
  // A question with "в <unknown>" is not a trip: no "Что значит «в батарее»?".
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("сколько заряда в батарее").first, "Заряд 50%.");
  // A question instead of an explanation: answered, the pending command dropped.
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("Съезди в переговорку").first, "Что значит «в переговорку»?");
  llm.outputs = {"NONE"};
  auto [rep2, r2] = c.handle("ну на роботе сколько заряда");
  EXPECT_EQ(rep2, "Заряд 50%.");
  EXPECT_EQ(r2.kind, "none");
  EXPECT_FALSE(c.pending());
  EXPECT_TRUE(tr.learned().empty());  // "переговорка" was not learned as the charger
  EXPECT_EQ(tr.mentionedObjects("Где Мария?"), std::vector<std::string>{"maria"});
  EXPECT_EQ(tr.typeOf("maria"), "person");
}

TEST(Talk, LayoutTeachAndUnknownPlace)
{
  EXPECT_EQ(fromQwerty("f rfrbt pjys tcnm to`"), "а какие зоны есть ещё");
  FakeLlm llm;
  auto s = spec();
  Translator tr(llm.fn(), kDomain, s.objects, s);
  Conversation c(tr);
  std::vector<std::string> asked;
  c.setOtherHandler([&](const std::string & t, bool) {asked.push_back(t); return std::string("ok");});

  // English-layout Russian is read as Russian.
  llm.outputs = {"NONE"};
  c.handle("f rfrbt pjys tcnm to`");
  ASSERT_EQ(asked.size(), 1u);
  EXPECT_EQ(asked[0], "а какие зоны есть ещё");

  // "X это Y" teaches a word; the next command is grounded without a question.
  auto [rep, r] = c.handle("холл это фойе");
  EXPECT_EQ(r.kind, "learned");
  EXPECT_EQ(rep, "Понял: «фойе» — это холл.");
  llm.outputs = {"(and (at robot holl))"};
  EXPECT_EQ(c.handle("Поезжай в фойе").second.kind, "goal");

  // "где <unknown>?" asks what it is, then answers the question.
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("знаешь где столовая?").first, "Что значит «столовая»?");
  llm.outputs = {"NONE"};
  auto [rep2, r2] = c.handle("кухня");
  EXPECT_EQ(rep2, "Понял: «столовая» — это кухня. ok");
  EXPECT_EQ(asked.back(), "знаешь где столовая?");

  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("какие соседние с туалетами зоны?").first, "Что значит «с туалетами»?");
  c.cancelPending();

  RobotFacts f;
  f.mentioned = {{"wc", {"«wc» — место на карте"}}};
  EXPECT_EQ(*factAnswer("ну зона wc", f, "ru"), "«wc» — место на карте.");
  f.neighbors = {{"wc", {"corridor", "openspace"}}};
  EXPECT_EQ(*factAnswer("какие соседние с туалетами зоны?", f, "ru"), "Рядом с «wc»: corridor, openspace.");
  EXPECT_EQ(*factAnswer("что рядом с wc", f, "ru"), "Рядом с «wc»: corridor, openspace.");
}

TEST(Talk, ClockPreviewHistory)
{
  // 2026-12-22 15:52:00 UTC, Minsk +3.
  const auto [date, time] = dateTimeText(1797954720LL, 180, "ru");
  EXPECT_EQ(time, "18:52");
  EXPECT_EQ(date, "22 декабря 2026 года, вторник");
  RobotFacts f;
  f.time = time;
  f.date = date;
  EXPECT_EQ(*factAnswer("сколько время?", f, "ru"), "Сейчас 18:52.");
  EXPECT_EQ(*factAnswer("который час", f, "ru"), "Сейчас 18:52.");
  EXPECT_EQ(*factAnswer("какое сегодня число?", f, "ru"), "Сегодня 22 декабря 2026 года, вторник.");
  EXPECT_EQ(*factAnswer("дата какая", f, "ru"), "Сегодня 22 декабря 2026 года, вторник.");
  EXPECT_FALSE(factAnswer("покажи pddl задачи поиска кружки в опенспейсе", f, "ru"));

  const auto m = talkPrompt("ещё", f, "ru", {{"расскажи анекдот", "Колобок повесился."}});
  ASSERT_EQ(m.size(), 4u);
  EXPECT_EQ(m[1].content, "расскажи анекдот");
  EXPECT_EQ(m[2].role, "assistant");
  EXPECT_EQ(m[3].content, "ещё");

  FakeLlm llm;
  auto s = spec();
  Translator tr(llm.fn(), kDomain, s.objects, s);
  Conversation c(tr);
  bool other = false;
  c.setOtherHandler([&](const std::string &, bool) {other = true; return std::string("x");});
  llm.outputs = {"(and (at robot kukhnya))"};
  auto [rep, r] = c.handle("покажи pddl поезжай на кухню");
  EXPECT_EQ(r.kind, "preview");
  EXPECT_EQ(rep, "PDDL: (and (at robot1 kitchen)) (не выполняю)");
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("pddl: расскажи анекдот").first, "PDDL: NONE — это не задача для робота.");
  EXPECT_FALSE(other);
  // Preview survives a question about an unknown word.
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("покажи pddl съезди в переговорку").first, "Что значит «в переговорку»?");
  llm.outputs = {"(and (at robot ofis))"};
  auto [rep2, r2] = c.handle("офис");
  EXPECT_EQ(r2.kind, "preview");
  EXPECT_EQ(rep2, "Понял: «переговорку» — это офис. PDDL: (and (at robot1 office)) (не выполняю)");
}

TEST(Talk, CompoundSelfQuestion)
{
  RobotFacts f;
  f.place = "other";
  f.place_neighbors = {"corridor", "wc"};
  EXPECT_EQ(*factAnswer("где ты находишься и какие зоны соседние", f, "ru"),
    "Я в зоне «other». Рядом с «other»: corridor, wc.");
  EXPECT_EQ(*factAnswer("какие зоны рядом с тобой", f, "ru"), "Рядом с «other»: corridor, wc.");

  FakeLlm llm;
  auto s = spec();
  Translator tr(llm.fn(), kDomain, s.objects, s);
  Conversation c(tr);
  c.setOtherHandler([&](const std::string &, bool) {return std::string("facts");});
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("где ты находишься и какие зоны соседние").first, "facts");  // no "Что значит"
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("какие зоны соприкасаются с переговоркой?").first, "Что значит «с переговоркой»?");
}

TEST(Talk, StatementsKnowledgeRepeats)
{
  FakeLlm llm;
  auto s = spec();
  Translator tr(llm.fn(), kDomain, s.objects, s);
  Conversation c(tr);
  c.setOtherHandler([&](const std::string &, bool) {return std::string("talk");});
  // A statement with "на <unknown>" is not a trip.
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("42 это ответ на главный вопрос жизни, вселенной и всего такого").first, "talk");
  // A command still asks.
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("Съезди в переговорку").first, "Что значит «в переговорку»?");
  // A long reply to the question is a new message, nothing is learned.
  llm.outputs = {"NONE"};
  EXPECT_EQ(c.handle("В книге Дугласа Адамса ответ на главный вопрос жизни был получен компьютером").first,
            "talk");
  EXPECT_FALSE(c.pending());
  EXPECT_TRUE(tr.learned().empty());

  EXPECT_TRUE(hasActionVerb("Сфотографируй стол в переговорке"));
  EXPECT_TRUE(hasActionVerb("ну включи свет на складе"));
  EXPECT_TRUE(hasActionVerb("Съезди в переговорку"));
  EXPECT_TRUE(hasActionVerb("go to the kitchen"));
  EXPECT_FALSE(hasActionVerb("Расскажи о жизни на Марсе"));
  EXPECT_FALSE(hasActionVerb("42 это ответ на главный вопрос"));
  EXPECT_FALSE(hasActionVerb("привет, как дела на работе"));
  EXPECT_FALSE(hasActionVerb("мои ключи на столе"));
  EXPECT_EQ(cleanReply("42 — это число. Но 42 — это число. 42 — это число."), "42 — это число. Но 42 — это число.");
  EXPECT_EQ(cleanReply("Да. да. Нет."), "Да. Нет.");

  RobotFacts f;
  f.places = {"other", "corridor", "wc"};
  f.place = "other";
  f.links = {"corridor — other", "corridor — wc"};
  f.world = {"робот в зоне «other»"};
  EXPECT_EQ(*factAnswer("а что ты знаешь о мире из pddl?", f, "ru"),
    "Я знаю: на карте 3 зоны: other, corridor, wc; я в зоне «other»; проходы: corridor — other, "
    "corridor — wc.");
  f.places = {"a", "b", "c", "d", "e", "f", "g"};
  EXPECT_NE(factAnswer("что ты знаешь", f, "ru")->find("на карте 7 зон:"), std::string::npos);
}

TEST(Translator, ExamplesFollowTheWorld)
{
  FakeLlm llm;
  auto s = spec();
  // A map with two zones and no people: no person examples, no office/kitchen.
  ObjectList world = {{"robot", "robot"}, {"zone_3", "location"}, {"zone_6", "location"}};
  Translator tr(llm.fn(), kDomain, world, s);
  tr.setExtraNames({{"zone_3", {"openspace"}}, {"zone_6", {"wc"}}});
  tr.setObjects(world);
  llm.outputs = {"NONE"};
  tr.translate("Привет");
  std::string all;
  for (const auto & m : llm.prompts.back()) {
    all += m.content + "\n";
  }
  EXPECT_NE(all.find("Command: Едь в openspace"), std::string::npos);
  EXPECT_NE(all.find("(and (visited wc) (visited openspace))"), std::string::npos);  // rotated
  EXPECT_EQ(all.find("ivan"), std::string::npos);
  EXPECT_EQ(all.find("ofis"), std::string::npos);
  EXPECT_EQ(all.find("following"), all.rfind("following"));  // only in the predicate list, if at all
  // /no_think once, in the last user turn
  const auto prompt = formatChat(llm.prompts.back(), "qwen3");
  EXPECT_EQ(prompt.find("/no_think"), prompt.rfind("/no_think"));
}

TEST(Translator, NumberedZones)
{
  FakeLlm llm;
  auto s = spec();
  ObjectList world = {{"robot", "robot"}, {"zone_5", "location"}, {"zone_9", "location"}};
  Translator tr(llm.fn(), kDomain, world, s);
  tr.setExtraNames({{"zone_9", {"entrance"}}});
  tr.setObjects(world);
  EXPECT_EQ(tr.mentionedObjects("Езжай в zone 5"), std::vector<std::string>{"zone_5"});
  EXPECT_EQ(tr.mentionedObjects("Езжай в зону 5"), std::vector<std::string>{"zone_5"});
  EXPECT_EQ(tr.mentionedObjects("зона 5"), std::vector<std::string>{"zone_5"});
  EXPECT_TRUE(tr.mentionedObjects("Езжай в зону").empty());
  EXPECT_EQ(tr.mentionedObjects("Jedź do strefy 5"), std::vector<std::string>{"zone_5"});
  // One unnamed zone: the bare word "zone" is not its name.
  EXPECT_TRUE(tr.mentionedObjects("Какие зоны есть?").empty());
  EXPECT_EQ(tr.mentionedObjects("Fahr in Zone 5"), std::vector<std::string>{"zone_5"});
  EXPECT_TRUE(tr.mentionedObjects("Езжай в zone").empty());  // which one? ask
  EXPECT_EQ(tr.mentionedObjects("Езжай в entrance"), std::vector<std::string>{"zone_9"});
  // A goal on another zone than the one named is not accepted silently.
  llm.outputs = {"(and (at robot entrance))"};
  EXPECT_EQ(tr.translate("Езжай в zone 5").kind, "ask");
}

TEST(Translator, NameWithNumberNeedsIt)
{
  // Robot map 2026-12-28: "openspace" and "openspace2" both exist; plain "openspace" is
  // the first one, not the numbered one (zone_1 sorts first and used to win).
  FakeLlm llm;
  auto s = spec();
  ObjectList world = {{"robot", "robot"}, {"zone_1", "location"}, {"zone_3", "location"},
    {"zone_7", "location"}};
  Translator tr(llm.fn(), kDomain, world, s);
  tr.setExtraNames({{"zone_1", {"openspace2"}}, {"zone_3", {"openspace"}}, {"zone_7", {"corridor"}}});
  tr.setObjects(world);
  EXPECT_EQ(tr.mentionedObjects("Патрулируй openspace"), std::vector<std::string>{"zone_3"});
  EXPECT_EQ(tr.mentionedObjects("Езжай в openspace2"), std::vector<std::string>{"zone_1"});
  EXPECT_EQ(tr.mentionedObjects("Езжай в openspace 2"), std::vector<std::string>{"zone_1"});
  EXPECT_EQ(tr.mentionedObjects("Объезди corridor и openspace"),
    (std::vector<std::string>{"zone_7", "zone_3"}));
}

TEST(Translator, ModelGoalForTraining)
{
  FakeLlm llm;
  auto s = spec();
  Translator tr(llm.fn(), kDomain, s.objects, s);
  EXPECT_EQ(tr.modelGoal("(and (at robot1 kitchen) (visited hall))"), "(and (at robot kukhnya) (visited holl))");
  EXPECT_THROW(tr.modelGoal("(and (at robot1 nowhere))"), std::invalid_argument);
  EXPECT_THROW(tr.modelGoal("(and (at robot1 kitchen) (at robot1 hall))"), std::invalid_argument);  // mutex
}

TEST(Text, OtherLanguages)
{
  EXPECT_EQ(translit("Küche"), "Kuche");
  EXPECT_EQ(translit("Jānis"), "Janis");
  EXPECT_EQ(translit("łazienka"), "lazienka");
  EXPECT_EQ(translit("Šolja"), "Solja");
  EXPECT_EQ(translit("Ђорђе"), "Djordje");
  EXPECT_EQ(translit("Straße"), "Strasse");
  EXPECT_EQ(words("Jedź do ŁAZIENKI"), (std::vector<std::string>{"jedź", "do", "łazienki"}));
  EXPECT_EQ(words("BRAUČ UZ VIRTUVI"), (std::vector<std::string>{"brauč", "uz", "virtuvi"}));
  EXPECT_TRUE(stemsMatch(stem("łazienki"), stem("łazienka")));
  EXPECT_TRUE(stemsMatch(stem("biurze"), stem("biuro")));
  EXPECT_TRUE(stemsMatch(stem("virtuvē"), stem("virtuve")));
  EXPECT_FALSE(stemsMatch(stem("Labor"), stem("Lager")));
  EXPECT_FALSE(stemsMatch(stem("кухня"), stem("кухарь")));  // Cyrillic keeps the 5-letter rule
}

TEST(Translator, PolishCommandMentions)
{
  FakeLlm llm;
  auto s = spec();
  ObjectList world = {{"robot", "robot"}, {"zone_3", "location"}, {"zone_6", "location"}};
  Translator tr(llm.fn(), kDomain, world, s);
  tr.setExtraNames({{"zone_3", {"kuchnia"}}, {"zone_6", {"łazienka"}}});
  tr.setObjects(world);
  EXPECT_EQ(tr.label("zone_6"), "lazienka");
  EXPECT_EQ(tr.mentionedObjects("Jedź do łazienki"), std::vector<std::string>{"zone_6"});
  EXPECT_EQ(tr.annotate("Jedź do kuchni"), "Jedź do kuchni [=kuchnia]");
}
