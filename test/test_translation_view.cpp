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
