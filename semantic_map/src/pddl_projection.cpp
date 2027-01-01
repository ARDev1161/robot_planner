#include "semantic_transport/pddl_projection.hpp"

#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>

namespace semantic_transport {
namespace {
bool symbol(const std::string &s) {
  if(s.empty() || s.size()>256 || s.front()<'a' || s.front()>'z') return false;
  for(char c:s) if(!((c>='a'&&c<='z')||(c>='0'&&c<='9')||c=='_'||c=='-')) return false;
  return true;
}
bool epoch_matches(const MapEpoch &a,const MapEpoch &b) {
  return a.id==b.id && a.revision==b.revision && a.frame==b.frame;
}
bool qualified(double c,double minimum) {
  return std::isfinite(c) && c>=minimum && c<=1.;
}
}  // namespace

Projection project_pddl(const Snapshot &snapshot,const MapEpoch &expected,
    const ProjectionConfig &cfg,const robot_planner::nl::ObjectList &external_objects) {
  Projection out;
  if(!epoch_matches(snapshot.map,expected) || snapshot.at<0) {
    out.dropped.emplace_back("map epoch mismatch"); return out;
  }
  if(!qualified(cfg.min_confidence,0.)) throw std::invalid_argument("invalid confidence threshold");
  using ClassKey=std::tuple<std::string,Kind,std::string>;
  std::map<ClassKey,std::string> types;
  using RelationKey=std::pair<std::string,std::string>;
  std::map<RelationKey,RelationRule> relations;
  std::map<std::string,bool> functionality;
  for(const auto &r:cfg.classes) {
    if(!symbol(r.pddl_type) || !types.emplace(ClassKey{r.source,r.kind,r.label},r.pddl_type).second)
      throw std::invalid_argument("invalid or duplicate class mapping");
  }
  for(const auto &r:cfg.relations) {
    if(!symbol(r.pddl_predicate) || !relations.emplace(RelationKey{r.source,r.predicate},r).second)
      throw std::invalid_argument("invalid or duplicate relation mapping");
    auto previous=functionality.emplace(r.pddl_predicate,r.single_target);
    if(!previous.second && previous.first->second!=r.single_target)
      throw std::invalid_argument("inconsistent predicate functionality");
  }
  std::set<std::string> ext;
  for(const auto &pair:external_objects) {
    if(!symbol(pair.first) || !symbol(pair.second) || !ext.insert(pair.first).second)
      throw std::invalid_argument("invalid or ambiguous external object");
  }
  for(const auto &b:snapshot.batches) {
    if(!b || !epoch_matches(b->map,expected) || b->stamp<0 || b->ttl<=0 ||
       snapshot.at<b->stamp || snapshot.at-b->stamp>=b->ttl) {
      out.dropped.emplace_back("stale or mismatched batch"); return out;
    }
  }
  out.current=true;
  std::map<std::string,std::string> accepted;
  std::set<std::string> ambiguous;
  for(const auto &b:snapshot.batches) for(const auto &o:b->observations) {
    const auto type=types.find({b->source,o.kind,o.label});
    const auto entity=reported_entity(o);
    if(type==types.end() || !qualified(o.confidence,cfg.min_confidence) ||
       !entity || !symbol(*entity) || ext.count(*entity)) {
      out.dropped.push_back(b->source+": unqualified entity "+o.id); continue;
    }
    if(!accepted.emplace(*entity,type->second).second) ambiguous.insert(*entity);
  }
  // No automatic cross-source identity fusion. Ambiguity removes the entity.
  for(const auto &id:ambiguous) {
    accepted.erase(id); out.dropped.push_back("ambiguous entity "+id);
  }
  for(const auto &o:accepted) out.fragment.objects.push_back(o);
  std::set<robot_planner::nl::Fact> facts;
  std::map<RelationKey,std::set<std::string>> targets;
  for(const auto &b:snapshot.batches) for(const auto &r:b->relations) {
    const auto mapping=relations.find({b->source,r.predicate});
    if(mapping==relations.end() || !qualified(r.confidence,cfg.min_confidence) ||
       !accepted.count(r.subject) || (!accepted.count(r.target) && !ext.count(r.target))) {
      out.dropped.push_back(b->source+": unqualified relation "+r.predicate); continue;
    }
    const auto &pred=mapping->second.pddl_predicate;
    facts.insert({pred,r.subject,r.target});
    if(mapping->second.single_target) targets[{pred,r.subject}].insert(r.target);
  }
  for(const auto &f:facts) {
    const auto conflict=targets.find({f[0],f[1]});
    if(conflict!=targets.end() && conflict->second.size()>1) {
      out.dropped.push_back("conflicting target for "+f[0]+" "+f[1]); continue;
    }
    out.fragment.facts.push_back(f);
  }
  return out;
}

}  // namespace semantic_transport
