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
  std::cout<<"wire round-trip and malformed input contracts passed\n";
}
