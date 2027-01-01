#include "semantic_transport/wire.hpp"
#include <nlohmann/json.hpp>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <type_traits>

namespace semantic_transport {
namespace {
using Json=nlohmann::json;
Json parse(const std::string &s,std::size_t limit) {
  if(s.size()>limit) throw std::invalid_argument("semantic wire size exceeded");
  // Bound nesting before parser can allocate an unbounded stack.
  auto callback=[](int depth,Json::parse_event_t,Json&) {
    if(depth>24) throw std::invalid_argument("semantic wire nesting exceeded");
    return true;
  };
  auto j=Json::parse(s,callback);
  if(!j.is_object() || (j.at("schema")!=1&&j.at("schema")!=2)) throw std::invalid_argument("invalid semantic wire schema");
  return j;
}
std::uint64_t integer(const Json &j) {
  if(j.is_number_unsigned()) return j.get<std::uint64_t>();
  if(j.is_number_integer() && j.get<std::int64_t>()>=0) return j.get<std::uint64_t>();
  throw std::invalid_argument("invalid unsigned integer");
}
Time time_value(const Json &j) {
  auto n=integer(j);
  if(n>std::uint64_t(std::numeric_limits<Time>::max())) throw std::invalid_argument("time overflow");
  return static_cast<Time>(n);
}
double confidence(const Json &j) {
  if(!j.is_number()) throw std::invalid_argument("confidence is not numeric");
  auto v=j.get<double>();
  if(!std::isfinite(v)||v<0||v>1) throw std::invalid_argument("confidence out of range");
  return v;
}
std::string name(const Json &j) {
  auto s=j.get<std::string>();
  if(s.empty()||s.size()>256) throw std::invalid_argument("invalid label");
  return s;
}
const Json &array(const Json &j,std::size_t max) {
  if(!j.is_array()||j.size()>max) throw std::invalid_argument("invalid or oversized array");
  return j;
}
template<std::size_t N> std::array<double,N> numbers(const Json &j) {
  if(!j.is_array()||j.size()!=N) throw std::invalid_argument("invalid vector length");
  std::array<double,N> out{};
  for(std::size_t i=0;i<N;++i) {
    if(!j[i].is_number()) throw std::invalid_argument("vector requires numbers");
    out[i]=j[i].get<double>();
    if(!std::isfinite(out[i])) throw std::invalid_argument("nonfinite vector");
  }
  return out;
}
MapEpoch read_epoch(const Json &j) {
  return {name(j.at("id")),integer(j.at("revision")),name(j.at("frame"))};
}
Json epoch_json(const MapEpoch &m) {
  return {{"id",m.id},{"revision",m.revision},{"frame",m.frame}};
}
std::string kind_name(Kind k) {
  switch(k) {
    case Kind::person:return "person"; case Kind::robot:return "robot";
    case Kind::object:return "object"; case Kind::sound_source:return "sound_source";
    case Kind::other:return "other";
  }
  throw std::invalid_argument("unknown entity kind");
}
Kind read_kind(const Json &j) {
  auto s=name(j);
  for(auto kind:{Kind::person,Kind::robot,Kind::object,Kind::sound_source,Kind::other})
    if(s==kind_name(kind)) return kind;
  throw std::invalid_argument("unknown entity kind");
}
std::string weight_name(::semantic_map::WeightSemantics s) {
  using W=::semantic_map::WeightSemantics;
  switch(s) {
    case W::RelativeWeight:return "relative_weight";
    case W::ProbabilityMass:return "probability_mass";
    case W::Density:return "density";
  }
  throw std::invalid_argument("unknown weight semantics");
}
::semantic_map::WeightSemantics read_weight(const Json &j) {
  using W=::semantic_map::WeightSemantics;
  const auto v=name(j);
  for(auto s:{W::RelativeWeight,W::ProbabilityMass,W::Density})
    if(v==weight_name(s))return s;
  throw std::invalid_argument("unknown weight semantics");
}
double number(const Json &j) {
  if(!j.is_number())throw std::invalid_argument("expected numeric value");
  auto x=j.get<double>();
  if(!std::isfinite(x))throw std::invalid_argument("nonfinite value");
  return x;
}
Geometry read_geometry(const Json &j,bool v2) {
  auto type=name(j.at("type"));
  if(type=="point") return Point{numbers<3>(j.at("position"))};
  if(type=="box") return Box{numbers<3>(j.at("min")),numbers<3>(j.at("max"))};
  if(type=="cloud") {
    Cloud c;
    for(auto &p:array(j.at("points"),100000)) c.points.push_back(numbers<3>(p));
    return c;
  }
  if(v2&&type=="weighted_cloud") {
    WeightedCloud c;c.semantics=read_weight(j.at("weight_semantics"));
    for(const auto &p:array(j.at("points"),100000))
      c.points.push_back({numbers<3>(p.at("position")),number(p.at("weight"))});
    return c;
  }
  if(v2&&type=="bearing") {
    Bearing b{number(j.at("azimuth_rad")),number(j.at("elevation_rad")),{}};
    if(j.contains("angular_stddev_rad")&&!j.at("angular_stddev_rad").is_null())
      b.angular_stddev_rad=number(j.at("angular_stddev_rad"));
    return b;
  }
  if(v2&&type=="pose") {
    Pose p{numbers<3>(j.at("position")),numbers<4>(j.at("quaternion_wxyz")),{}};
    if(j.contains("covariance")&&!j.at("covariance").is_null())
      p.covariance=numbers<36>(j.at("covariance"));
    return p;
  }
  if(v2&&type=="polygon") {
    Polygon area;for(auto &v:array(j.at("vertices"),100000))area.vertices.push_back(numbers<3>(v));
    return area;
  }
  if(v2&&type=="unknown")return Unknown{};
  throw std::invalid_argument("unknown geometry or incompatible wire schema");
}
Json geometry_json(const Geometry &g) {
  return std::visit([](const auto &v)->Json {
    using T=std::decay_t<decltype(v)>;
    if constexpr(std::is_same_v<T,Point>) return {{"type","point"},{"position",v.position}};
    else if constexpr(std::is_same_v<T,Box>) return {{"type","box"},{"min",v.min},{"max",v.max}};
    else if constexpr(std::is_same_v<T,Cloud>) return {{"type","cloud"},{"points",v.points}};
    else if constexpr(std::is_same_v<T,WeightedCloud>) {
      Json points=Json::array();
      for(const auto &p:v.points)points.push_back({{"position",p.position},{"weight",p.weight}});
      return {{"type","weighted_cloud"},{"weight_semantics",weight_name(v.semantics)},{"points",std::move(points)}};
    } else if constexpr(std::is_same_v<T,Bearing>) {
      Json b={{"type","bearing"},{"azimuth_rad",v.azimuth_rad},{"elevation_rad",v.elevation_rad}};
      if(v.angular_stddev_rad)b["angular_stddev_rad"]=*v.angular_stddev_rad;
      return b;
    } else if constexpr(std::is_same_v<T,Pose>) {
      Json p={{"type","pose"},{"position",v.position},{"quaternion_wxyz",v.quaternion_wxyz}};
      if(v.covariance)p["covariance"]=*v.covariance;
      return p;
    } else if constexpr(std::is_same_v<T,Polygon>)return {{"type","polygon"},{"vertices",v.vertices}};
    else return {{"type","unknown"}};
  },g);
}
std::string provenance_name(::semantic_map::Provenance p) {
  using P=::semantic_map::Provenance;
  switch(p) {
    case P::Observed:return "observed";case P::Estimated:return "estimated";
    case P::Simulated:return "simulated";case P::Declared:return "declared";
  }
  throw std::invalid_argument("unknown provenance");
}
::semantic_map::Provenance read_provenance(const Json &j) {
  using P=::semantic_map::Provenance;
  const auto s=name(j);
  for(auto p:{P::Observed,P::Estimated,P::Simulated,P::Declared})
    if(s==provenance_name(p))return p;
  throw std::invalid_argument("unknown provenance");
}
Batch read_batch(const Json &j) {
  if(j.at("schema")!=1&&j.at("schema")!=2) throw std::invalid_argument("unknown batch schema");
  const bool v2=j.at("schema")==2;
  Batch b{read_epoch(j.at("map")),name(j.at("source")),integer(j.at("sequence")),
    time_value(j.at("stamp_ns")),time_value(j.at("ttl_ns")),{},{}};
  if(j.contains("provenance"))b.provenance=read_provenance(j.at("provenance"));
  for(const auto &o:array(j.at("observations"),4096)) {
    Observation item{name(o.at("id")),read_kind(o.at("kind")),name(o.at("label")),
      read_geometry(o.at("geometry"),v2),confidence(o.at("confidence")),{}};
    if(o.contains("covariance")&&!o.at("covariance").is_null())
      item.covariance=numbers<9>(o.at("covariance"));
    if(o.contains("entity_id")) {
      if(!v2)throw std::invalid_argument("explicit entity association requires schema 2");
      if(o.at("entity_id").is_null())item.anonymous=true;
      else item.entity_id=name(o.at("entity_id"));
    }
    b.observations.push_back(std::move(item));
  }
  for(const auto &r:array(j.at("relations"),8192))
    b.relations.push_back({name(r.at("subject")),name(r.at("predicate")),name(r.at("target")),confidence(r.at("confidence"))});
  return b;
}
Json batch_json(const Batch &b) {
  Json obs=Json::array(),relations=Json::array();bool v2=false;
  for(const auto &o:b.observations) {
    v2=v2||extended_geometry(o.geometry)||o.entity_id.has_value()||o.anonymous;
    Json j={{"id",o.id},{"kind",kind_name(o.kind)},{"label",o.label},{"geometry",geometry_json(o.geometry)},{"confidence",o.confidence}};
    if(o.covariance) j["covariance"]=*o.covariance;
    if(o.anonymous) {
      if(o.entity_id)throw std::invalid_argument("contradictory entity association");
      j["entity_id"]=nullptr;
    } else if(o.entity_id)j["entity_id"]=*o.entity_id;
    obs.push_back(std::move(j));
  }
  for(const auto &r:b.relations)
    relations.push_back({{"subject",r.subject},{"predicate",r.predicate},{"target",r.target},{"confidence",r.confidence}});
  return {{"schema",v2?2:1},{"map",epoch_json(b.map)},{"source",b.source},{"sequence",b.sequence},
          {"stamp_ns",b.stamp},{"ttl_ns",b.ttl},{"provenance",provenance_name(b.provenance)},{"observations",std::move(obs)},{"relations",std::move(relations)}};
}
std::string dump(const Json &j,std::size_t limit) {
  auto s=j.dump();
  if(s.size()>limit) throw std::invalid_argument("semantic wire output limit exceeded");
  return s;
}
}  // namespace

std::string encode_batch(const Batch &b) {return dump(batch_json(b),batch_wire_limit);}
Batch decode_batch(const std::string &s) {return read_batch(parse(s,batch_wire_limit));}
std::string encode_epoch(const MapEpoch &m) {return dump({{"schema",1},{"map",epoch_json(m)}},4096);}
MapEpoch decode_epoch(const std::string &s) {auto j=parse(s,4096);if(j.at("schema")!=1)throw std::invalid_argument("unknown epoch schema");return read_epoch(j.at("map"));}
std::string encode_snapshot(const Snapshot &s) {
  Json b=Json::array();bool v2=false;
  for(const auto &entry:s.batches) {
    if(!entry) throw std::invalid_argument("null batch");
    auto encoded=batch_json(*entry);v2=v2||encoded.at("schema")==2;b.push_back(std::move(encoded));
  }
  return dump({{"schema",v2?2:1},{"map",epoch_json(s.map)},{"stamp_ns",s.at},{"batches",std::move(b)}},snapshot_wire_limit);
}
Snapshot decode_snapshot(const std::string &s) {
  const auto j=parse(s,snapshot_wire_limit);
  const auto now=time_value(j.at("stamp_ns"));
  Store validator(read_epoch(j.at("map")));
  std::set<std::string> sources;
  for(const auto &entry:array(j.at("batches"),32)) {
    if(j.at("schema")==1&&entry.at("schema")!=1)throw std::invalid_argument("incompatible snapshot batch schema");
    auto b=read_batch(entry);
    if(!sources.insert(b.source).second||validator.replace(std::move(b),now)!=Result::accepted)
      throw std::invalid_argument("invalid snapshot batch");
  }
  return validator.snapshot(now);
}
}  // namespace semantic_transport
