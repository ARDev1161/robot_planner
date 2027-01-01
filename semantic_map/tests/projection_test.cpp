#include "semantic_transport/pddl_projection.hpp"
#include <algorithm>
#include <cassert>
#include <iostream>
using namespace semantic_transport;
using robot_planner::Fragment;

bool has(const std::vector<robot_planner::nl::Fact> &f, const robot_planner::nl::Fact &v) {
  return std::find(f.begin(),f.end(),v)!=f.end();
}
Batch roster(unsigned count, std::uint64_t seq, Time stamp) {
  Batch b{{"office",1,"map"},"vision",seq,stamp,100,{},{}};
  for(unsigned i=1;i<=count;++i) {
    const auto id="person_"+std::to_string(i);
    b.observations.push_back({id,Kind::person,"person",Point{{double(i),0,0}},.9,{}});
    b.relations.push_back({id,"located_in","zone_conf",.9});
    b.relations.push_back({id,"assigned_surface","seat_"+std::to_string(i),.9});
  }
  b.observations.push_back({"mystery",Kind::object,"unknown-book",Point{{1,2,3}},.9,{}});
  return b;
}
int main() {
  Store store({"office",1,"map"});
  ProjectionConfig cfg{
    {{"vision",Kind::person,"person","person"}},
    {{"vision","located_in","person_at",true},{"vision","assigned_surface","recipient_surface",true}},
    .8};
  Fragment world{"map",{{"zone_conf","zone"},{"seat_1","surface"},{"seat_2","surface"},
    {"seat_3","surface"},{"seat_4","surface"},{"seat_5","surface"},{"seat_alt","surface"}},{}};
  auto domain=robot_planner::nl::parseDomain("(define (domain office) (:requirements :typing) (:types person zone surface) (:predicates (person_at ?p - person ?z - zone) (recipient_surface ?p - person ?s - surface)))");
  assert(store.replace(roster(5,1,1),1)==Result::accepted);
  auto project=[&](Time now){return project_pddl(store.snapshot(now),{"office",1,"map"},cfg,world.objects);};
  auto p=project(1);
  assert(p.fragment.objects.size()==5 && p.fragment.facts.size()==10);
  auto merged=robot_planner::mergeFragments(domain,{world,p.fragment},{},"office","test");
  assert(merged.dropped.empty() && has(merged.facts,{"recipient_surface","person_5","seat_5"}));
  auto b=roster(4,2,2); b.relations.back().target="seat_alt";
  assert(store.replace(b,2)==Result::accepted);
  p=project(2);
  assert(p.fragment.objects.size()==4 && p.fragment.facts.size()==8);
  assert(has(p.fragment.facts,{"recipient_surface","person_4","seat_alt"}));
  assert(!has(p.fragment.facts,{"recipient_surface","person_4","seat_4"}));
  assert(!has(p.fragment.facts,{"person_at","person_5","zone_conf"}));
  b=roster(4,3,3); b.relations.push_back({"person_1","located_in","seat_1",.99});
  b.observations[1].id="bad) (";
  assert(store.replace(b,3)==Result::accepted);
  p=project(3);
  assert(p.fragment.objects.size()==3);
  assert(!has(p.fragment.facts,{"person_at","person_1","zone_conf"}));
  assert(!has(p.fragment.facts,{"person_at","person_1","seat_1"}));
  assert(!p.dropped.empty());
  auto wrong=project_pddl(store.snapshot(3),{"office",2,"map"},cfg,world.objects);
  assert(!wrong.current && wrong.fragment.objects.empty() && wrong.fragment.facts.empty());
  assert(project(103).fragment.objects.empty());
  Store dual({"office",1,"map"});
  cfg.classes.push_back({"second",Kind::person,"person","person"});
  assert(dual.replace(roster(5,1,1),1)==Result::accepted);
  auto other=roster(1,1,1); other.source="second";
  other.observations.pop_back();
  assert(dual.replace(other,1)==Result::accepted);
  auto conflict=project_pddl(dual.snapshot(1),{"office",1,"map"},cfg,world.objects);
  assert(conflict.fragment.objects.size()==4);
  assert(!has(conflict.fragment.facts,{"person_at","person_1","zone_conf"}));
  Store identities({"office",1,"map"});
  auto obs=roster(1,1,1);obs.observations.clear();obs.relations.clear();
  Observation tracked{"track_42",Kind::person,"person",Pose{{1,2,0},{1,0,0,0},{}},.95,{}};
  tracked.entity_id="person_42";
  obs.observations.push_back(tracked);
  obs.observations.push_back({"anonymous_bearing",Kind::person,"person",Bearing{.1,.2,{}},.95,{}});
  obs.relations.push_back({"person_42","located_in","zone_conf",.95});
  obs.relations.push_back({"anonymous_bearing","located_in","zone_conf",.95});
  assert(identities.replace(obs,1)==Result::accepted);
  auto mapped=project_pddl(identities.snapshot(1),{"office",1,"map"},cfg,world.objects);
  assert(mapped.fragment.objects.size()==1&&mapped.fragment.objects[0].first=="person_42");
  assert(mapped.fragment.facts.size()==1&&has(mapped.fragment.facts,{"person_at","person_42","zone_conf"}));
  const auto compact=identities.planning_snapshot(1);
  for(const auto &entry:compact.batches)for(const auto &o:entry->observations)
    assert(std::holds_alternative<Unknown>(o.geometry));
  const auto compact_projection=project_pddl(compact,{"office",1,"map"},cfg,world.objects);
  assert(compact_projection.fragment.objects==mapped.fragment.objects);
  assert(compact_projection.fragment.facts==mapped.fragment.facts);
  assert(compact.batches[0]->observations[0].id=="anonymous_bearing");
  assert(!reported_entity(compact.batches[0]->observations[0]));
  assert(reported_entity(compact.batches[0]->observations[1])=="person_42");

  std::cout<<"semantic PDDL projection: 5→4 recipients, seat change, rejection contracts passed\n";
}
