#include "semantic_map/store.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace semantic_map {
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
    } else {
      if(v.points.empty() || v.points.size()>remaining) return false;
      remaining-=v.points.size();
      return std::all_of(v.points.begin(),v.points.end(),vector);
    }
  },g);
}
bool fresh(const Batch &b,Time now) {
  return now>=b.stamp && now-b.stamp<b.ttl;
}
}  // namespace

Store::Store(MapEpoch map, Limits limits):map_(std::move(map)),limits_(limits) {
  if (!epoch(map_) || !limits_.sources || !limits_.observations_per_source ||
      !limits_.points_per_source || !limits_.relations_per_source || limits_.max_ttl<=0)
    throw std::invalid_argument("invalid map epoch or limits");
}

Result Store::replace(Batch batch,Time now) {
  std::lock_guard<std::mutex> g(mutex_);
  if(now<0 || now<high_water_) return Result::invalid;
  high_water_=now;
  prune_expired(now);
  if(!same(batch.map,map_)) return Result::wrong_map;
  if(!name(batch.source) || !batch.sequence || batch.stamp<0 ||
      batch.stamp>now || batch.ttl<=0 || batch.ttl>limits_.max_ttl) return Result::invalid;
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
       (o.covariance && !covariance(*o.covariance))) return Result::invalid;
  }
  for(const auto &r:batch.relations) {
    if(!name(r.subject) || !name(r.predicate) || !name(r.target) ||
       !probability(r.confidence)) return Result::invalid;
  }
  auto source=batch.source;
  const auto seq=batch.sequence; const auto stamp=batch.stamp;
  batches_[source]={seq,stamp,std::make_shared<const Batch>(std::move(batch))};
  return Result::accepted;
}

void Store::prune_expired(Time now) const {
  for(auto &entry:batches_) if(entry.second.payload && !fresh(*entry.second.payload,now))
    entry.second.payload.reset();
}

Snapshot Store::snapshot(Time now) const {
  std::lock_guard<std::mutex> g(mutex_);
  if(now<0 || now<high_water_) throw std::invalid_argument("clock moved backwards; use a new session");
  high_water_=now;
  prune_expired(now);
  Snapshot result{map_,now,{}};
  for(const auto &entry:batches_) if(entry.second.payload) result.batches.push_back(entry.second.payload);
  return result;
}

bool Store::advance_map(MapEpoch map) {
  std::lock_guard<std::mutex> g(mutex_);
  if(!epoch(map) || map.id!=map_.id || map.frame!=map_.frame ||
      map.revision<=map_.revision) return false;
  map_=std::move(map);
  batches_.clear();
  return true;
}

}  // namespace semantic_map
