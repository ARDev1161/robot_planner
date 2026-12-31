#pragma once
#include <string>

namespace robot_planner::nl
{
// Genie accepts underscores in EBNF rule labels; llama.cpp GBNF does
// not. Encode both punctuation characters injectively in identifiers,
// without editing PDDL literals, escaped characters, classes or comments.
inline std::string normalize_gbnf_rule_names(const std::string &grammar)
{
  enum class State { normal, literal, char_class, comment };
  auto state=State::normal;
  std::string out;
  out.reserve(grammar.size());
  bool escaped=false;
  const auto identifier=[](char c){
    return (c>='a'&&c<='z')||(c>='A'&&c<='Z')||(c>='0'&&c<='9')||c=='_'||c=='-';
  };
  for(std::size_t i=0;i<grammar.size();++i) {
    const char c=grammar[i];
    if(state==State::comment) {
      out+=c;
      if(c=='\n')state=State::normal;
      continue;
    }
    if(state!=State::normal) {
      out+=c;
      if(escaped){escaped=false;continue;}
      if(c=='\\'){escaped=true;continue;}
      if((state==State::literal&&c=='"')||(state==State::char_class&&c==']'))state=State::normal;
      continue;
    }
    if(c=='"') {state=State::literal;out+=c;continue;}
    if(c=='[') {state=State::char_class;out+=c;continue;}
    if(c=='#') {state=State::comment;out+=c;continue;}
    if(identifier(c)) {
      while(i<grammar.size()&&identifier(grammar[i])) {
        const char k=grammar[i++];
        if(k=='_')out+="-u-";
        else if(k=='-')out+="-h-";
        else out+=k;
      }
      --i;
    } else out+=c;
  }
  return out;
}
}  // namespace robot_planner::nl
