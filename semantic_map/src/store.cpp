#include "semantic_transport/store.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace semantic_transport {
namespace {
bool name(const std::string &v) { return !v.empty() && v.size() <= 256; }
bool probability(double v) { return std::isfinite(v) && 0 <= v && v <= 1; }
bool vector(const Vec3 &v) {
  return std::all_of(v.begin(),v.end(),[](double x){return std::isfinite(x);});
}
bool epoch(const MapEpoch &a) {
  return name(a.id) && name(a.frame) && a.revision > 0;
}
bool same(const MapEpoch &a,const MapEpoch &b) {
  return a.id==b.id && a.frame==b.frame && a.revision==b.revision;
}
bool covariance(const Covariance &c) {
  double scale=0;
  for (double x:c) {
    if (!std::isfinite(x)) return false;
    scale=std::max(scale,std::abs(x));
  }
  if (scale==0) return true;
  // Normalize to avoid overflow when checking all principal minors (PSD).
  Covariance m;
  for (std::size_t i=0;i<m.size();++i) m[i]=c[i]/scale;
  constexpr double eps=1e-12;
  if (std::abs(m[1]-m[3])>eps || std::abs(m[2]-m[6])>eps ||
      std::abs(m[5]-m[7])>eps || m[0]<0 || m[4]<0 || m[8]<0) return false;
  if (m[0]*m[4]-m[1]*m[3]<-eps ||
      m[0]*m[8]-m[2]*m[6]<-eps ||
      m[4]*m[8]-m[5]*m[7]<-eps) return false;
  return m[0]*(m[4]*m[8]-m[5]*m[7])-m[1]*(m[3]*m[8]-m[5]*m[6])+
         m[2]*(m[3]*m[7]-m[4]*m[6]) >= -eps;
}
bool valid_kind(Kind k) {
  switch(k) {
    case Kind::person: case Kind::robot: case Kind::object:
    case Kind::sound_source: case Kind::other: return true;
  }
  return false;
}
bool geometry(const Geometry &g,std::size_t &remaining) {
  return std::visit([&](const auto &v) {
    using T=std::decay_t<decltype(v)>;
    if constexpr(std::is_same_v<T,Point>) return vector(v.position);
    else if constexpr(std::is_same_v<T,Box>) {
      return vector(v.min) && vector(v.max) &&
        v.min[0]<=v.max[0] && v.min[1]<=v.max[1] && v.min[2]<=v.max[2];
    } else if constexpr(std::is_same_v<T,Cloud>) {
      if(v.points.empty() || v.points.size()>remaining) return false;
      remaining-=v.points.size();
      return std::all_of(v.points.begin(),v.points.end(),vector);
    } else if constexpr(std::is_same_v<T,WeightedCloud>) {
      if(v.points.empty() || v.points.size()>remaining) return false;
      remaining-=v.points.size();
      return std::all_of(v.points.begin(),v.points.end(),[](const auto &p){
        return vector(p.position)&&std::isfinite(p.weight)&&p.weight>=0;
      }); // canonical store also checks declared weight semantics/normalization
    } else if constexpr(std::is_same_v<T,Bearing>) {
      return std::isfinite(v.azimuth_rad)&&std::isfinite(v.elevation_rad)&&
          (!v.angular_stddev_rad||(std::isfinite(*v.angular_stddev_rad)&&*v.angular_stddev_rad>=0));
    } else if constexpr(std::is_same_v<T,Pose>) {
      return vector(v.position); // canonical validator checks quaternion and covariance
    } else if constexpr(std::is_same_v<T,Polygon>) {
      if(v.vertices.size()<3||v.vertices.size()>remaining)return false;
      remaining-=v.vertices.size();
      return std::all_of(v.vertices.begin(),v.vertices.end(),vector);
    } else return true; // explicitly unknown geometry
  },g);
}
bool fresh(const Batch &b,Time now) {
  return now>=b.stamp && now-b.stamp<b.ttl;
}
}  // namespace

Store::Store(MapEpoch map, Limits limits):map_(std::move(map)),limits_(limits),
  records_(std::make_unique<::semantic_map::Store>()) {
  if (!epoch(map_) || !limits_.sources || !limits_.observations_per_source ||
      !limits_.points_per_source || !limits_.relations_per_source || limits_.max_ttl<=0)
    throw std::invalid_argument("invalid map epoch or limits");
  records_->put(::semantic_map::GeometryReference{map_.id,map_.revision,map_.frame,{},{}});
}

Result Store::replace(Batch batch,Time now) {
  std::lock_guard<std::mutex> g(mutex_);
  if(now<0 || now<high_water_) return Result::invalid;
  high_water_=now;
  prune_expired(now);
  if(!same(batch.map,map_)) return Result::wrong_map;
  if(!name(batch.source) || !batch.sequence || batch.stamp<0 ||
      batch.stamp>now || batch.ttl<=0 || batch.ttl>limits_.max_ttl ||
      batch.stamp>std::numeric_limits<Time>::max()-batch.ttl) return Result::invalid;
  if(!fresh(batch,now)) return Result::expired;
  const auto old=batches_.find(batch.source);
  if(old!=batches_.end() && (batch.sequence<=old->second.sequence ||
                             batch.stamp<old->second.stamp)) return Result::out_of_order;
  if((old==batches_.end() && batches_.size()>=limits_.sources) ||
     batch.observations.size()>limits_.observations_per_source ||
     batch.relations.size()>limits_.relations_per_source) return Result::capacity;
  std::set<std::string> ids;
  auto remaining=limits_.points_per_source;
  for(const auto &o:batch.observations) {
    if(!name(o.id) || !name(o.label) || !valid_kind(o.kind) || !probability(o.confidence) ||
       !ids.insert(o.id).second || !geometry(o.geometry,remaining) ||
       (o.covariance && !covariance(*o.covariance)) ||
       (o.entity_id && (!name(*o.entity_id) || o.anonymous))) return Result::invalid;
  }
  for(const auto &r:batch.relations) {
    if(!name(r.subject) || !name(r.predicate) || !name(r.target) ||
       !probability(r.confidence)) return Result::invalid;
  }
  namespace core=::semantic_map;
  const auto &source=batch.source;
  core::Stamp stamp{source,batch.map.frame,"ros",batch.stamp,batch.stamp+batch.ttl,batch.provenance};
  core::SourceRecords replacement; replacement.source=source;
  auto xyz=[](const Vec3& p){return core::Vec3{p[0],p[1],p[2]};};
  for(auto &o:batch.observations) {
    core::SpatialValue spatial=std::visit([&](const auto &v)->core::SpatialValue {
      using T=std::decay_t<decltype(v)>;
      if constexpr(std::is_same_v<T,Point>) return core::Point{xyz(v.position),{}};
      else if constexpr(std::is_same_v<T,Box>) return core::Aabb{xyz(v.min),xyz(v.max)};
      else if constexpr(std::is_same_v<T,Cloud>) {
        core::WeightedCloud cloud;cloud.points.reserve(v.points.size());
        for(const auto &p:v.points) cloud.points.push_back({xyz(p),1.});
        return cloud; // relative weights; v1 wire has no measured weights
      } else if constexpr(std::is_same_v<T,WeightedCloud>) {
        core::WeightedCloud cloud;cloud.semantics=v.semantics;cloud.points.reserve(v.points.size());
        for(const auto &p:v.points) cloud.points.push_back({xyz(p.position),p.weight});
        return cloud;
      } else if constexpr(std::is_same_v<T,Bearing>) return core::Bearing{v.azimuth_rad,v.elevation_rad,v.angular_stddev_rad};
      else if constexpr(std::is_same_v<T,Pose>) return core::Pose{xyz(v.position),v.quaternion_wxyz,v.covariance};
      else if constexpr(std::is_same_v<T,Polygon>) {
        core::Polygon area;area.vertices.reserve(v.vertices.size());
        for(const auto &p:v.vertices)area.vertices.push_back(xyz(p));
        return area;
      } else return std::monostate{};
    },o.geometry);
    // A sensor's reported identity is not authoritative entity ownership.
    // No fusion or implicit declaration; multiple sources may report the
    // same identity in independently owned observations.
    const bool extended=extended_geometry(o.geometry)||o.entity_id.has_value()||o.anonymous;
    replacement.observations.push_back({o.id,stamp,extended?"semantic_transport_v2":"semantic_transport_v1",reported_entity(o),
        std::move(spatial),o.confidence,{{"reported_kind",static_cast<std::int64_t>(o.kind)},
        {"reported_label",std::move(o.label)},{"explicit_cloud_weights",std::holds_alternative<WeightedCloud>(o.geometry)}},o.covariance});
  }
  std::size_t index=0;
  for(auto &r:batch.relations)
    replacement.relations.push_back({std::to_string(index++),std::move(r.predicate),
      std::move(r.subject),std::move(r.target),stamp,r.confidence,{}});
  // Stage the small transport watermark index before mutating the core.
  auto next=batches_;
  next[source]={batch.sequence,batch.stamp,batch.ttl,batch.provenance,true};
  try {records_->replace_source(std::move(replacement));}
  catch(const std::invalid_argument&) {return Result::invalid;}
  batches_.swap(next);
  return Result::accepted;
}

void Store::prune_expired(Time now) const {
  for(auto &entry:batches_) {
    auto &state=entry.second;
    if(state.active && now-state.stamp>=state.ttl) {
      ::semantic_map::SourceRecords empty;empty.source=entry.first;
      records_->replace_source(std::move(empty));
      state.active=false;
    }
  }
}

void Store::advance_clock(Time now) const {
  if(now<0 || now<high_water_) throw std::invalid_argument("clock moved backwards; use a new session");
  high_water_=now;
  prune_expired(now);
}

::semantic_map::Snapshot Store::canonical_snapshot(Time now) const {
  std::lock_guard<std::mutex> g(mutex_);advance_clock(now);
  return records_->snapshot();
}
std::vector<std::pair<std::string,std::uint64_t>> Store::active_keys(Time now) const {
  std::lock_guard<std::mutex> g(mutex_);advance_clock(now);
  std::vector<std::pair<std::string,std::uint64_t>> keys;
  for(const auto &entry:batches_) if(entry.second.active) keys.emplace_back(entry.first,entry.second.sequence);
  return keys;
}

Snapshot Store::snapshot(Time now) const {return snapshot_impl(now,true);}
Snapshot Store::planning_snapshot(Time now) const {return snapshot_impl(now,false);}

Snapshot Store::snapshot_impl(Time now,bool include_geometry) const {
  std::lock_guard<std::mutex> g(mutex_);advance_clock(now);
  namespace core=::semantic_map;
  const auto records=records_->snapshot();
  Snapshot result{map_,now,{}};
  auto xyz=[](const core::Vec3& p){return Vec3{p.x,p.y,p.z};};
  for(const auto &entry:batches_) {
    const auto &source=entry.first;const auto &state=entry.second;
    if(!state.active)continue;
    Batch b{map_,source,state.sequence,state.stamp,state.ttl,{},{},state.provenance};
    for(auto it=records.observations.lower_bound({source,""});
        it!=records.observations.end()&&it->first.first==source;++it) {
      const auto &o=*it->second;
      if(!include_geometry) {
        Observation observation{o.id,static_cast<Kind>(std::get<std::int64_t>(o.attributes.at("reported_kind"))),
          std::get<std::string>(o.attributes.at("reported_label")),Unknown{},o.confidence.value(),{}};
        observation.entity_id=o.entity_id;
        b.observations.push_back(std::move(observation));
        continue;
      }
      auto geometry=std::visit([&](const auto &v)->Geometry {
        using T=std::decay_t<decltype(v)>;
        if constexpr(std::is_same_v<T,core::Point>)return Point{xyz(v.position)};
        else if constexpr(std::is_same_v<T,core::Aabb>)return Box{xyz(v.min),xyz(v.max)};
        else if constexpr(std::is_same_v<T,core::WeightedCloud>) {
          if(std::get<bool>(o.attributes.at("explicit_cloud_weights"))) {
            WeightedCloud cloud;cloud.semantics=v.semantics;cloud.points.reserve(v.points.size());
            for(const auto &p:v.points)cloud.points.push_back({xyz(p.position),p.weight});
            return cloud;
          }
          Cloud cloud;cloud.points.reserve(v.points.size());
          for(const auto &p:v.points)cloud.points.push_back(xyz(p.position));
          return cloud;
        } else if constexpr(std::is_same_v<T,core::Bearing>) {
          return Bearing{v.azimuth_rad,v.elevation_rad,v.angular_stddev_rad};
        } else if constexpr(std::is_same_v<T,core::Pose>)return Pose{xyz(v.position),v.quaternion_wxyz,v.covariance};
        else if constexpr(std::is_same_v<T,core::Polygon>) {
          Polygon area;area.vertices.reserve(v.vertices.size());
          for(const auto &p:v.vertices)area.vertices.push_back(xyz(p));
          return area;
        } else return Unknown{};
      },o.spatial);
      Observation observation{o.id,static_cast<Kind>(std::get<std::int64_t>(o.attributes.at("reported_kind"))),
        std::get<std::string>(o.attributes.at("reported_label")),std::move(geometry),o.confidence.value(),o.position_covariance};
      if(o.entity_id&&(extended_geometry(observation.geometry)||*o.entity_id!=o.id)) observation.entity_id=o.entity_id;
      if(!o.entity_id&&!extended_geometry(observation.geometry)) observation.anonymous=true;
      b.observations.push_back(std::move(observation));
    }
    for(auto it=records.relations.lower_bound({source,""});
        it!=records.relations.end()&&it->first.first==source;++it) {
      const auto &r=*it->second;b.relations.push_back({r.subject_id,r.predicate,r.target_id,r.confidence.value()});
    }
    result.batches.push_back(std::make_shared<const Batch>(std::move(b)));
  }
  return result;
}

bool Store::advance_map(MapEpoch map) {
  std::lock_guard<std::mutex> g(mutex_);
  if(!epoch(map) || map.id!=map_.id || map.frame!=map_.frame ||
      map.revision<=map_.revision) return false;
  auto next=std::make_unique<::semantic_map::Store>();
  next->put(::semantic_map::GeometryReference{map.id,map.revision,map.frame,{},{}});
  map_=std::move(map);
  records_=std::move(next);
  batches_.clear();
  return true;
}

}  // namespace semantic_transport
