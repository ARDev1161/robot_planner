#include "robot_planner/nl/gbnf.hpp"
#include <cassert>
#include <string>
using robot_planner::nl::normalize_gbnf_rule_names;
int main() {
  const std::string grammar=R"gbnf(root ::= p_item_at | p-item-at | p-u-item-u-at
p_item_at ::= "(item_at" " " t_item ")"
p-item-at ::= [a-z_\-]+ # comment p_item_at
p-u-item-u-at ::= "quoted_\"literal" 
t_item ::= "cup_1"
)gbnf";
  const std::string expected=R"gbnf(root ::= p-u-item-u-at | p-h-item-h-at | p-h-u-h-item-h-u-h-at
p-u-item-u-at ::= "(item_at" " " t-u-item ")"
p-h-item-h-at ::= [a-z_\-]+ # comment p_item_at
p-h-u-h-item-h-u-h-at ::= "quoted_\"literal" 
t-u-item ::= "cup_1"
)gbnf";
  assert(normalize_gbnf_rule_names(grammar)==expected);
  assert(normalize_gbnf_rule_names("root ::= \"NONE\"\n")=="root ::= \"NONE\"\n");
}
