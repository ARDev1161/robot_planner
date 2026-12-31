#include "semantic_transport/store.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using namespace semantic_transport;

Observation person(std::string id = "p1") {
  return {std::move(id), Kind::person, "person", Point{{1,2,0}}, .9, std::nullopt};
}
Batch batch(std::string source = "camera", std::uint64_t seq = 1, Time stamp = 10) {
  return {{"office", 1, "map"}, std::move(source), seq, stamp, 20, {person()}, {}};
}
int main() {
  Store s({"office",1,"map"}, {3, 8, 16, 100});
  auto a = batch(); assert(s.replace(a,10)==Result::accepted);
  auto frozen=s.snapshot(10); assert(frozen.batches.size()==1);
  assert(frozen.batches[0]->observations[0].id=="p1");
  auto b=batch("audio"); b.observations={{"sound1",Kind::sound_source,"speech",Cloud{{{0,1,2},{1,2,3}}},.7,std::nullopt}};
  assert(s.replace(b,10)==Result::accepted);
  assert(s.snapshot(10).batches.size()==2);
  a.sequence=2; a.stamp=11; a.observations.clear();
  assert(s.replace(a,11)==Result::accepted);
  assert(frozen.batches[0]->observations.size()==1);
  assert(s.snapshot(11).batches.size()==2);
  assert(s.replace(a,11)==Result::out_of_order);
  assert(s.replace(batch("camera",3,10),11)==Result::out_of_order);
  auto wrong=batch("new"); wrong.map.revision=2; assert(s.replace(wrong,11)==Result::wrong_map);
  auto future=batch("new",1,12); assert(s.replace(future,11)==Result::invalid);
  auto expired=batch("new",1,0); expired.ttl=10; assert(s.replace(expired,11)==Result::expired);
  auto dup=batch("new"); dup.observations.push_back(person()); assert(s.replace(dup,11)==Result::invalid);
  auto invalid=batch("new"); invalid.observations[0].confidence=1.1; assert(s.replace(invalid,11)==Result::invalid);
  invalid=batch("new"); invalid.observations[0].geometry=Box{{2,0,0},{1,1,1}}; assert(s.replace(invalid,11)==Result::invalid);
  invalid=batch("new"); invalid.observations[0].geometry=Cloud{}; assert(s.replace(invalid,11)==Result::invalid);
  invalid=batch("new"); invalid.observations[0].covariance=Covariance{1,2,0,2,1,0,0,0,1}; assert(s.replace(invalid,11)==Result::invalid);
  auto good=batch("new"); good.observations[0].geometry=Box{{0,0,0},{1,1,1}};
  good.observations[0].covariance=Covariance{1,.5,0,.5,1,0,0,0,0};
  good.relations={{"p1","located_in","zone_4",.8}};
  assert(s.replace(good,11)==Result::accepted);
  assert(s.snapshot(11).batches.size()==3);
  auto canonical=s.canonical_snapshot(11);
  const auto &region=*canonical.observations.at({"new","p1"});
  assert(region.position_covariance==good.observations[0].covariance);
  assert(canonical.geometry.at("office")->map_revision==1);
  assert(region.stamp.provenance==::semantic_map::Provenance::Declared);
  const auto &sound=*canonical.observations.at({"audio","sound1"});
  assert(std::get<::semantic_map::WeightedCloud>(sound.spatial).points.size()==2);
  assert(std::get<::semantic_map::WeightedCloud>(sound.spatial).points[0].weight==1.);
  assert(s.active_keys(11).size()==3);
  assert(s.replace(batch("fourth"),11)==Result::capacity);
  assert(s.snapshot(30).batches.size()==1);  // camera stamp 11, expires at 31
  assert(s.snapshot(31).batches.empty());
  assert(s.replace(batch("audio",1,10),31)==Result::expired);
  assert(s.replace(batch("audio",1,31),31)==Result::out_of_order);
  assert(s.advance_map({"office",2,"map"}));
  assert(s.snapshot(31).batches.empty());
  assert(!s.advance_map({"office",1,"map"}));
  assert(s.replace(batch("camera",10,31),31)==Result::wrong_map);
  auto next=batch("camera",1,31); next.map.revision=2;
  assert(s.replace(next,31)==Result::accepted);
  assert(s.snapshot(31).map.revision==2);
  assert(s.canonical_snapshot(31).geometry.at("office")->map_revision==2);
  // Expiry releases stored payload (unless an external immutable snapshot owns it).
  Store memory({"office",1,"map"});
  assert(memory.replace(batch(),10)==Result::accepted);
  std::weak_ptr<const ::semantic_map::Observation> old=memory.canonical_snapshot(10).observations.at({"camera","p1"});
  assert(!old.expired());
  assert(memory.snapshot(30).batches.empty());
  assert(old.expired());
  assert(memory.replace(batch("camera",1,30),30)==Result::out_of_order);
  bool rollback=false; try { memory.snapshot(29); } catch(const std::invalid_argument &) { rollback=true; }
  assert(rollback);
  std::cout << "semantic map store contracts passed\n";
}
