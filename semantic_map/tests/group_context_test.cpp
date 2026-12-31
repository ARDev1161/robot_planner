#include "semantic_transport/group_context.hpp"
#include <cassert>
#include <iostream>
using namespace semantic_transport;
Batch group(std::uint64_t seq,std::vector<std::string> members) {
  Batch b{{"office",1,"map"},"dialogue",seq,10,100,{{"audience_a",Kind::other,"conversation_group",Point{{0,0,0}},.99,{}}},{}};
  for(auto &m:members)b.relations.push_back({"audience_a","has_member",m,.99});
  return b;
}
Batch people(std::uint64_t seq) {
  Batch b{{"office",1,"map"},"vision",seq,10,100,{},{}};
  for(auto id:{"p1","p2","p3"})b.observations.push_back({id,Kind::person,"person",Point{{0,0,0}},.9,{}});
  return b;
}
int main() {
  Store s({"office",1,"map"});
  assert(s.replace(group(1,{"p1","p2","p3"}),10)==Result::accepted);
  assert(s.replace(people(1),10)==Result::accepted);
  GroupConfig cfg{"dialogue","conversation_group","has_member",{{"vision",Kind::person,"person","person"}},.8};
  auto first=group_context(s.snapshot(10),cfg);
  assert(first.groups.at("audience_a").size()==3);
  auto bounded=cfg;bounded.max_members=2;
  assert(group_context(s.snapshot(10),bounded).groups.empty());
  auto macro=GroupMacro{"service_group","service_person"};
  auto goal=lower_group_goal("(and (service_group audience_a))",macro,first,s.snapshot(11),11);
  assert(goal=="(and (service_person p1) (service_person p2) (service_person p3))");
  auto rejects=[&](const std::string& raw,const GroupContext& c,Time t){
    try{(void)lower_group_goal(raw,macro,c,s.snapshot(t),t);return false;}catch(const std::invalid_argument&){return true;}
  };
  assert(rejects("(and (service_group unknown))",first,11));
  assert(rejects("(and (service_group audience_a) (service_person p1))",first,11));
  assert(s.replace(group(2,{"p1","p3"}),11)==Result::accepted);
  assert(rejects("(and (service_group audience_a))",first,11));
  auto second=group_context(s.snapshot(11),cfg);
  assert(lower_group_goal("(and (service_group audience_a))",macro,second,s.snapshot(11),11)=="(and (service_person p1) (service_person p3))");
  // Missing member is not silently excluded from a stale/ambiguous group.
  assert(s.replace(group(3,{"p1","unknown"}),12)==Result::accepted);
  auto invalid=group_context(s.snapshot(12),cfg);
  assert(invalid.groups.empty());
  assert(rejects("(and (service_group audience_a))",invalid,12));
  assert(s.replace(group(4,{"p1","p2"}),12)==Result::accepted);
  auto latest=group_context(s.snapshot(12),cfg);
  assert(rejects("(and (service_group audience_a))",latest,110));
  std::cout<<"Group goal scope, membership and expiry contracts passed\n";
}
