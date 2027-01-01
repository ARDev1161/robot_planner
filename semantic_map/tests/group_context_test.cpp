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
  Store two_groups({"office",1,"map"});
  auto dual=group(1,{"p1","p2","p3"});
  dual.observations.push_back({"audience_b",Kind::other,"conversation_group",Point{{0,0,0}},.99,{}});
  dual.relations.push_back({"audience_b","has_member","p3",.99});
  assert(two_groups.replace(dual,10)==Result::accepted);
  assert(two_groups.replace(people(1),10)==Result::accepted);
  auto multi=group_context(two_groups.snapshot(10),cfg);
  assert(multi.groups.size()==2);
  auto only_a=admit_group_request(multi,"audience_a","request_group",3);
  assert(only_a.groups.size()==1 && !only_a.groups.count("audience_b"));
  auto scoped=admit_group_request(first,"audience_a","request_group",3);
  assert(scoped.groups.size()==1 && scoped.groups.at("request_group")==first.groups.at("audience_a"));
  auto reject_scope=[&](std::string group_id,std::string alias,std::optional<std::size_t> count) {
    try{(void)admit_group_request(first,group_id,alias,count);return false;}
    catch(const std::invalid_argument&){return true;}
  };
  assert(reject_scope("audience_a","request_group",2));
  assert(reject_scope("audience_a","request_group",0));
  assert(reject_scope("unknown","request_group",{}));
  assert(reject_scope("audience_a","bad alias",3));
  assert(lower_group_goal("(and (service_group request_group))",macro,scoped,s.snapshot(11),11)==
    "(and (service_person p1) (service_person p2) (service_person p3))");
  auto goal=lower_group_goal("(and (service_group audience_a))",macro,first,s.snapshot(11),11);
  assert(goal=="(and (service_person p1) (service_person p2) (service_person p3))");

  // Request scope and the chosen service type are distinct: the resolver
  // identifies the recipient; the LLM selects one allowed service predicate.
  const std::vector<GroupMacro> services{{"service_group","service_person"},
    {"tea_group","tea_person"}};
  auto group_request=admit_service_group(first,"audience_a","request_group",3);
  auto individual=admit_service_individual(s.snapshot(11),cfg.member_classes,.8,"p2");
  assert(lower_service_goal("(and (tea_group request_group))",services,group_request,s.snapshot(11),11)==
    "(and (tea_person p1) (tea_person p2) (tea_person p3))");
  assert(lower_service_goal("(and (service_person p2))",services,individual,s.snapshot(11),11)==
    "(and (service_person p2))");
  auto reject_service=[&](const std::string& raw,const ServiceRequest& request,Time t){
    try{(void)lower_service_goal(raw,services,request,s.snapshot(t),t);return false;}
    catch(const std::invalid_argument&){return true;}
  };
  assert(reject_service("(and (service_person p2))",group_request,11));
  assert(reject_service("(and (service_group request_group))",individual,11));
  assert(reject_service("(and (tea_person p3))",individual,11));
  assert(reject_service("(and (tea_person p2) (service_person p2))",individual,11));
  assert(reject_service("(and (at p2 office))",individual,11));
  assert(reject_service("(and (tea_group request_group) (tea_person p1))",group_request,11));
  bool unknown_person=false;
  try{(void)admit_service_individual(s.snapshot(11),cfg.member_classes,.8,"unknown");}
  catch(const std::invalid_argument&){unknown_person=true;}
  assert(unknown_person);

  bool ambiguous_policy=false;
  try{(void)lower_service_goal("(and (tea_person p2))",
      {{"tea_group","tea_person"},{"another_group","tea_person"}},individual,s.snapshot(11),11);}
  catch(const std::invalid_argument&){ambiguous_policy=true;}
  assert(ambiguous_policy);
  auto low_confidence=cfg.member_classes;
  bool uncertain=false;
  try{(void)admit_service_individual(s.snapshot(11),low_confidence,.95,"p2");}
  catch(const std::invalid_argument&){uncertain=true;}
  assert(uncertain);
  auto wrong_map=individual;
  wrong_map.binding.map.revision++;
  assert(reject_service("(and (tea_person p2))",wrong_map,11));

  // A continuously updating unrelated audio producer must not cancel
  // a goal bound only to the dialogue and member-class producers.
  Batch audio{{"office",1,"map"},"audio",1,11,1,
      {{"direction",Kind::sound_source,"speech",Bearing{.2,0.,{}},.8,{}}},{}};
  Store changing({"office",1,"map"});
  assert(changing.replace(group(1,{"p1","p2","p3"}),10)==Result::accepted);
  assert(changing.replace(people(1),10)==Result::accepted);
  assert(changing.replace(audio,11)==Result::accepted);
  assert(lower_group_goal("(and (service_group audience_a))",macro,first,changing.snapshot(11),11)==goal);
  assert(lower_group_goal("(and (service_group audience_a))",macro,first,changing.snapshot(12),12)==goal);
  auto with_backup=cfg;
  with_backup.member_classes.push_back({"backup_vision",Kind::person,"person","person"});
  auto before_backup=group_context(changing.snapshot(12),with_backup);
  auto backup=people(1);backup.source="backup_vision";backup.stamp=12;
  assert(changing.replace(backup,12)==Result::accepted);
  bool rejected_backup=false;
  try{(void)lower_group_goal("(and (service_group audience_a))",macro,before_backup,changing.snapshot(12),12);}
  catch(const std::invalid_argument&){rejected_backup=true;}
  assert(rejected_backup); // a newly active relevant source changes identity eligibility


  auto rejects=[&](const std::string& raw,const GroupContext& c,Time t){
    try{(void)lower_group_goal(raw,macro,c,s.snapshot(t),t);return false;}catch(const std::invalid_argument&){return true;}
  };
  assert(rejects("(and (service_group unknown))",first,11));
  assert(rejects("(and (service_group audience_a))",scoped,11));
  assert(rejects("(and (service_group audience_a) (service_person p1))",first,11));
  assert(s.replace(group(2,{"p1","p3"}),11)==Result::accepted);
  assert(rejects("(and (service_group audience_a))",first,11));
  assert(rejects("(and (service_group request_group))",scoped,11));
  assert(reject_service("(and (tea_group request_group))",group_request,11));
  // Changing a group roster does not invalidate an individually resolved recipient.
  assert(lower_service_goal("(and (tea_person p2))",services,individual,s.snapshot(11),11)==
    "(and (tea_person p2))");
  assert(s.replace(people(2),11)==Result::accepted);
  assert(reject_service("(and (tea_person p2))",individual,11));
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

