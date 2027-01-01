#include "robot_planner/nl/translation_view.hpp"
#include <gtest/gtest.h>
#include <stdexcept>
using namespace robot_planner::nl;
TEST(TranslationView, IsolatedVocabularyAndStrictValidation) {
  Domain d;
  d.types={{"robot","object"},{"location","object"}};
  d.predicates={{"at",{{"?r","robot"},{"?l","location"}}}};
  d.predicates["inspect"]={{"?thing","object"}};
  d.achievable={"at","inspect"};
  d.functional={{"at",{1}}};
  ObjectList objects={{"robot_1","robot"},{"hall","location"},{"kitchen","location"}};
  const auto view=make_translation_view(d,objects,"group",{{"cups_served","Recipients get cups"}},{"request_group"});
  EXPECT_TRUE(!d.types.count("group")&&!d.predicates.count("cups_served"));
  EXPECT_TRUE(view.domain.achievable.count("cups_served"));
  EXPECT_TRUE(view.domain.actions==d.actions);
  const auto grammar=buildGrammar(view.domain,view.objects);
  EXPECT_TRUE(grammar.ebnf.find("request_group")!=std::string::npos);
  const auto names=std::map<std::string,std::string>(view.objects.begin(),view.objects.end());
  EXPECT_TRUE(validate_strict("(and (cups_served request_group))",view.domain,names,grammar.goalPredicates).goal);
  EXPECT_TRUE(!validate_strict("(and (at robot_1 hall) (at robot_1 kitchen))",view.domain,names,grammar.goalPredicates).goal);
  EXPECT_TRUE(validate("(and (at robot_1 hall) (at robot_1 kitchen))",view.domain,names,grammar.goalPredicates).goal);
  EXPECT_TRUE(!validate_strict("(and (inspect request_group))",view.domain,names,grammar.goalPredicates).goal);
  EXPECT_TRUE(!validate_strict("(and (cups_served hall))",view.domain,names,grammar.goalPredicates).goal);
  const auto empty=make_translation_view(d,objects,"group",{{"cups_served","Recipients get cups"}},{});
  const auto empty_grammar=buildGrammar(empty.domain,empty.objects);
  EXPECT_TRUE(empty_grammar.ebnf.find("cups_served")==std::string::npos);
  auto rejects=[](auto fn){try{fn();return false;}catch(const std::invalid_argument&){return true;}};
  EXPECT_TRUE(rejects([&]{make_translation_view(d,objects,"location",{{"cups_served",""}},{"request_group"});}));
  EXPECT_TRUE(rejects([&]{make_translation_view(d,objects,"group",{{"at",""}},{"request_group"});}));
  EXPECT_TRUE(rejects([&]{make_translation_view(d,objects,"group",{{"cups_served",""}},{"hall"});}));
  EXPECT_TRUE(rejects([&]{make_translation_view(d,objects,"group",{{"cups_served",""}},{"bad syntax"});}));
  EXPECT_TRUE(rejects([&]{make_translation_view(d,objects,"group",{{"cups_served",""}},{"x","x"});}));
  EXPECT_TRUE(rejects([&]{make_translation_view(d,objects,"group",{{"hall",""}},{"request_group"});}));
}

#include "robot_planner/nl/translator.hpp"

TEST(TranslationView, TranslatorUsesOnlyAdmittedContextAndRejectsContradictions)
{
  Domain d;
  d.types={{"robot","object"},{"location","object"}};
  d.predicates={{"at",{{"?r","robot"},{"?l","location"}}}};
  d.achievable={"at"};
  d.functional={{"at",{1}}};
  const ObjectList objects={{"robot_1","robot"},{"hall","location"},{"kitchen","location"}};
  const std::vector<VirtualGoal> goals={{"cups_served","Serve current request recipients"}};
  std::string output="(and (cups_served request_group))";
  auto generate=[&](const std::vector<ChatMessage>&, const std::string&, int){
    return Generation{output,0.0};
  };
  Translator tr(generate, make_translation_view(d,objects,"group",goals,{"request_group"}), NlSpec{});
  EXPECT_NE(tr.systemPrompt().find("request_group - group"),std::string::npos);
  EXPECT_EQ(tr.translate("Принеси нам кружки").goal,output);
  EXPECT_THROW(tr.learn("everyone", "request_group"), std::invalid_argument);
  auto forged=objects;
  forged.emplace_back("other_group","group");
  EXPECT_THROW(tr.setObjects(forged),std::invalid_argument);
  auto duplicate=objects;
  duplicate.emplace_back("request_group","group");
  duplicate.emplace_back("request_group","group");
  EXPECT_THROW(tr.setObjects(duplicate),std::invalid_argument);
  output="(and (at robot_1 hall) (at robot_1 kitchen))";
  EXPECT_EQ(tr.translate("Go to hall and kitchen").kind,"invalid");
  Translator absent(generate,make_translation_view(d,objects,"group",goals,{}),NlSpec{});
  output="(and (cups_served request_group))";
  EXPECT_EQ(absent.translate("Принеси нам кружки").kind,"invalid");
}

TEST(TranslationView, RecipientPredicatesAndTypedRoster)
{
  Domain d;
  d.types={{"person","object"},{"zone","object"}};
  const ObjectList objects={{"p1","person"},{"p2","person"},{"p3","person"},{"room","zone"}};
  const std::vector<VirtualGoal> goals={{"cup_delivered_group","Group delivery",""},{"cup_delivered","Individual delivery","person"}};
  auto view=make_translation_view(d,objects,"person_group",goals,{"request_group"});
  view.roster={{"request_group",{"p1","p2"}}};
  view.speaker="p1";
  NlSpec spec; spec.labels["p1"]="bad\"label";
  Translator tr([](const auto&,const auto&,int){return Generation{"(and (cup_delivered p1))",0.};},view,spec);
  EXPECT_NE(tr.systemPrompt().find("Speaker p1."),std::string::npos);
  EXPECT_NE(tr.systemPrompt().find("Group request_group members: p1, p2."),std::string::npos);
  EXPECT_EQ(tr.translate("Bring me a cup").goal,"(and (cup_delivered p1))");
  auto invalid=view; invalid.roster["request_group"].push_back("missing");
  EXPECT_THROW(Translator([](const auto&,const auto&,int){return Generation{"NONE",0.};},invalid,NlSpec{}),std::invalid_argument);
  EXPECT_THROW(make_translation_view(d,objects,"person_group",{{"bad","bad","unknown_type"}},{"request_group"}),std::invalid_argument);
}

TEST(TranslationView, OnlyCurrentCapabilityBackedGoalsAreExposed)
{
  Domain d;
  d.types={{"robot","object"},{"zone","object"}};
  d.predicates={{"at",{{"?r","robot"},{"?z","zone"}}},{"ran_to",{{"?r","robot"},{"?z","zone"}}}};
  d.achievable={"at","ran_to"};
  const ObjectList objects={{"r","robot"},{"z","zone"}};
  auto view=make_translation_view(d,objects,"group",{{"serve_group","service"}},{"request_group"});
  std::vector<GoalExposureRule> rules={{"at",{{"can_walk","r"}}},{"ran_to",{{"can_run","r"}}},
    {"serve_group",{{"can_walk","r"},{"can_carry","r"}}}};
  auto limited=restrict_translation_goals(view,rules,{{"can_walk","r"}});
  auto grammar=buildGrammar(limited.domain,limited.objects);
  EXPECT_EQ(grammar.goalPredicates,(std::vector<std::string>{"at"}));
  EXPECT_TRUE(view.domain.achievable.count("ran_to"));
  limited=restrict_translation_goals(view,rules,{{"can_walk","r"},{"can_carry","r"}});
  EXPECT_EQ(buildGrammar(limited.domain,limited.objects).goalPredicates,(std::vector<std::string>{"at","serve_group"}));
  EXPECT_THROW(restrict_translation_goals(view,{{"unknown",{}}},{}),std::invalid_argument);
}
