#include "semantic_transport/wire.hpp"
#include <nlohmann/json.hpp>
#include <cassert>
#include <iostream>
using namespace semantic_transport;
int main() {
  Batch b{{"office",5,"map"},"audio",7,100,100,
    {{"sound",Kind::sound_source,"speech",Cloud{{{1,2,3},{3,2,1}}},.9,Covariance{1,0,0,0,1,0,0,0,1}}},{}};
  b.provenance=::semantic_map::Provenance::Simulated;
  auto text=encode_batch(b);
  auto round=decode_batch(text);
  assert(round.source=="audio" && round.map.revision==5 && round.sequence==7 && round.ttl==100);
  assert(std::get<Cloud>(round.observations[0].geometry).points.size()==2);
  assert(round.observations[0].covariance.has_value());
  assert(round.provenance==::semantic_map::Provenance::Simulated);
  Store store(b.map); assert(store.replace(b,100)==Result::accepted);
  auto snap=decode_snapshot(encode_snapshot(store.snapshot(100)));
  assert(snap.batches.size()==1 && snap.batches[0]->observations[0].id=="sound");
  assert(snap.batches[0]->provenance==::semantic_map::Provenance::Simulated);
  for(const auto &bad: {std::string("{}"),std::string("[]"),std::string("{\"map\":{}}")}) {
    bool rejected=false;try{decode_batch(bad);}catch(const std::exception&){rejected=true;}assert(rejected);
  }
  auto tampered=nlohmann::json::parse(text); tampered["sequence"]=-1;
  bool rejected=false;try{decode_batch(tampered.dump());}catch(const std::exception&){rejected=true;}assert(rejected);
  tampered=nlohmann::json::parse(text);tampered["observations"][0]["confidence"]=2.;
  rejected=false;try{decode_batch(tampered.dump());}catch(const std::exception&){rejected=true;}assert(rejected);
  // Schema 2 extends spatial evidence without silently reducing it to
  // an unweighted point cloud or inventing a source position.
  Batch weighted=b; weighted.sequence=8; weighted.stamp=101;
  weighted.observations={
    {"hypothesis",Kind::sound_source,"speech",WeightedCloud{
      {{{1,2,3},.25},{{3,2,1},.75}},::semantic_map::WeightSemantics::ProbabilityMass},.8,{}},
    {"bearing",Kind::sound_source,"speech",Bearing{.4,-.2,.08},.7,{}}};
  auto v2=encode_batch(weighted);
  assert(nlohmann::json::parse(v2)["schema"]==2);
  auto decoded=decode_batch(v2);
  assert(std::get<WeightedCloud>(decoded.observations[0].geometry).points[1].weight==.75);
  assert(std::get<Bearing>(decoded.observations[1].geometry).angular_stddev_rad==.08);
  assert(store.replace(decoded,101)==Result::accepted);
  auto snapshot=decode_snapshot(encode_snapshot(store.snapshot(101)));
  auto restored=snapshot.batches.at(0)->observations;
  assert(std::get<Bearing>(restored[0].geometry).azimuth_rad==.4);
  const auto &cloud=std::get<WeightedCloud>(restored[1].geometry);
  assert(cloud.semantics==::semantic_map::WeightSemantics::ProbabilityMass && cloud.points[0].weight==.25);
  const auto canonical=store.canonical_snapshot(101);
  assert(std::get<::semantic_map::WeightedCloud>(canonical.observations.at({"audio","hypothesis"})->spatial).points[1].weight==.75);
  auto badmass=decoded;badmass.sequence=9;badmass.stamp=102;
  std::get<WeightedCloud>(badmass.observations[0].geometry).points[1].weight=.5;
  assert(store.replace(badmass,102)==Result::invalid);
  assert(store.snapshot(102).batches.at(0)->sequence==8);
  auto badv1=nlohmann::json::parse(v2);badv1["schema"]=1;
  rejected=false;try{decode_batch(badv1.dump());}catch(const std::exception&){rejected=true;}assert(rejected);
  assert(nlohmann::json::parse(text)["schema"]==1);
  // Mixed snapshots keep older producers in schema 1; weight units are
  // explicit and non-mass density is intentionally not normalized.
  auto density=decoded;density.source="lidar";density.sequence=1;density.stamp=102;
  density.observations.resize(1);
  auto &samples=std::get<WeightedCloud>(density.observations[0].geometry);
  samples.semantics=::semantic_map::WeightSemantics::Density;
  samples.points[0].weight=2.;samples.points[1].weight=3.;
  assert(store.replace(density,102)==Result::accepted);
  auto legacy=b;legacy.source="legacy";legacy.stamp=102;assert(store.replace(legacy,102)==Result::accepted);
  auto mixed=nlohmann::json::parse(encode_snapshot(store.snapshot(102)));
  assert(mixed["schema"]==2);
  assert(mixed["batches"][1]["schema"]==1); // lexical source order: audio, legacy, lidar
  auto mixed_round=decode_snapshot(mixed.dump());
  assert(std::get<Cloud>(mixed_round.batches[1]->observations[0].geometry).points.size()==2);
  const auto &density_round=std::get<WeightedCloud>(mixed_round.batches[2]->observations[0].geometry);
  assert(density_round.semantics==::semantic_map::WeightSemantics::Density && density_round.points[1].weight==3.);
  auto invalid=decoded;invalid.sequence=9;invalid.stamp=102;
  std::get<Bearing>(invalid.observations[1].geometry).angular_stddev_rad=-.1;
  assert(store.replace(invalid,102)==Result::invalid);

  // Complete the canonical geometry vocabulary and keep observation
  // identity separate from explicitly associated entity identity.
  Batch spatial=b; spatial.source="tracker";spatial.sequence=1;spatial.stamp=103;
  Pose pose{{1,2,3},{1,0,0,0},{}};
  pose.covariance=std::array<double,36>{};
  pose.covariance->at(0)=.02;
  Observation tracked{"camera_track_123",Kind::person,"person",pose,.9,{}};
  tracked.entity_id="person_7";
  Observation unknown{"unknown_location",Kind::object,"object",Unknown{},.7,{}};
  unknown.entity_id="object_7";
  spatial.observations={tracked,unknown,
      {"area",Kind::other,"region",Polygon{{{0,0,0},{1,0,0},{1,1,0}}},.8,{}}};
  auto wire=encode_batch(spatial);assert(nlohmann::json::parse(wire)["schema"]==2);
  auto roundsp=decode_batch(wire);assert(roundsp.observations[0].entity_id=="person_7");
  assert(std::get<Pose>(roundsp.observations[0].geometry).covariance->at(0)==.02);
  assert(store.replace(roundsp,103)==Result::accepted);
  const auto all=store.canonical_snapshot(103);
  assert(all.observations.at({"tracker","camera_track_123"})->entity_id=="person_7");
  assert(!all.observations.at({"tracker","area"})->entity_id);
  assert(!all.observations.at({"audio","bearing"})->entity_id);
  assert(std::holds_alternative<::semantic_map::Pose>(all.observations.at({"tracker","camera_track_123"})->spatial));
  assert(std::holds_alternative<std::monostate>(all.observations.at({"tracker","unknown_location"})->spatial));
  assert(std::get<::semantic_map::Polygon>(all.observations.at({"tracker","area"})->spatial).vertices.size()==3);
  auto v2round=decode_snapshot(encode_snapshot(store.snapshot(103)));
  assert(v2round.batches.back()->observations[1].entity_id=="person_7");
  auto invalid_pose=roundsp;invalid_pose.sequence=2;invalid_pose.stamp=104;
  std::get<Pose>(invalid_pose.observations[0].geometry).quaternion_wxyz[0]=2;
  assert(store.replace(invalid_pose,104)==Result::invalid);
  auto invalid_area=roundsp;invalid_area.sequence=2;invalid_area.stamp=104;
  std::get<Polygon>(invalid_area.observations[2].geometry).vertices.pop_back();
  assert(store.replace(invalid_area,104)==Result::invalid);
  std::cout<<"wire round-trip and malformed input contracts passed\n";
}
