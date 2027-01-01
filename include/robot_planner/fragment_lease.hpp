#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>
#include <set>
#include <tuple>
#include <vector>
#include <limits>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

namespace robot_planner {

// A bounded freshness envelope for dynamic PDDL fragments; the original
// unleased topic contract is unchanged. All timestamps are nanoseconds.
inline constexpr std::int64_t fragment_lease_max_ns = 1'000'000'000;
inline constexpr std::size_t fragment_lease_wire_limit = 1024 * 1024;

// Optional schema-2 provenance. This identifies the exact projected
// semantic snapshot, not a claim that all other PDDL producers are current.
using ProjectionSourceVersion=std::tuple<std::string,std::uint64_t,std::int64_t,std::int64_t>;
struct ProjectionBinding {
  std::string map_id,frame;
  std::uint64_t map_revision{};
  std::int64_t context_stamp{},context_until{};
  std::vector<std::string> sources; // configured relevant sources, including absent ones
  std::vector<ProjectionSourceVersion> source_versions; // active relevant versions
};
struct FragmentLease {
  std::int64_t issued{}, until{};
  std::string fragment;
  std::optional<ProjectionBinding> projection{};
};

inline std::uint64_t leaseNatural(const nlohmann::json &v) {
  if(v.is_number_unsigned())return v.get<std::uint64_t>();
  if(v.is_number_integer()&&v.get<std::int64_t>()>=0)
    return static_cast<std::uint64_t>(v.get<std::int64_t>());
  throw std::invalid_argument("invalid lease integer");
}
inline std::int64_t leaseTime(const nlohmann::json &v) {
  const auto n=leaseNatural(v);
  if(n>static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()))
    throw std::invalid_argument("invalid lease timestamp");
  return static_cast<std::int64_t>(n);
}

inline nlohmann::json projectionBindingJson(const ProjectionBinding &p) {
  return {{"map",{{"id",p.map_id},{"revision",p.map_revision},{"frame",p.frame}}},
    {"context_stamp_ns",p.context_stamp},{"context_valid_until_ns",p.context_until},
    {"sources",p.sources},{"source_versions",p.source_versions}};
}
inline void validateProjectionBinding(const ProjectionBinding &p,std::int64_t issued,std::int64_t until) {
  const auto valid_name=[](const std::string &s){return !s.empty()&&s.size()<=256;};
  if(!valid_name(p.map_id)||!valid_name(p.frame)||!p.map_revision||
    issued<0||until<=issued||p.context_stamp<0||p.context_stamp>issued||
    p.context_until<until||p.sources.empty()||p.sources.size()>32||
    p.source_versions.size()>p.sources.size()||!std::is_sorted(p.sources.begin(),p.sources.end())||
    std::adjacent_find(p.sources.begin(),p.sources.end())!=p.sources.end())
    throw std::invalid_argument("invalid semantic projection binding");
  for(const auto &name:p.sources)if(!valid_name(name))throw std::invalid_argument("invalid projection source");
  std::set<std::string> seen;
  for(const auto &[name,sequence,stamp,ttl]:p.source_versions) {
    (void)sequence;
    if(!std::binary_search(p.sources.begin(),p.sources.end(),name)||!seen.insert(name).second||
      stamp<0||stamp>issued||ttl<=0||stamp>std::numeric_limits<std::int64_t>::max()-ttl||stamp+ttl<until)
      throw std::invalid_argument("invalid or stale projection source version");
  }
  if(!std::is_sorted(p.source_versions.begin(),p.source_versions.end()))
    throw std::invalid_argument("unsorted projection source versions");
}
inline ProjectionBinding parseProjectionBinding(const nlohmann::json &j,std::int64_t issued,std::int64_t until) {
  const auto &m=j.at("map");
  const auto &sources=j.at("sources"),&versions=j.at("source_versions");
  if(!sources.is_array()||sources.size()>32||!versions.is_array()||versions.size()>32)
    throw std::invalid_argument("oversize projection metadata");
  ProjectionBinding p{m.at("id"),m.at("frame"),leaseNatural(m.at("revision")),
    leaseTime(j.at("context_stamp_ns")),leaseTime(j.at("context_valid_until_ns")),
    sources.get<std::vector<std::string>>(),{}};
  for(const auto &x:versions) {
    if(!x.is_array()||x.size()!=4)throw std::invalid_argument("invalid projection version tuple");
    p.source_versions.emplace_back(x.at(0).get<std::string>(),leaseNatural(x.at(1)),leaseTime(x.at(2)),leaseTime(x.at(3)));
  }
  validateProjectionBinding(p,issued,until);
  return p;
}

inline std::string encodeFragmentLease(const std::string &fragment, std::int64_t issued,
                                       std::int64_t until,
                                       const std::optional<ProjectionBinding> &projection=std::nullopt) {
  nlohmann::json wire{{"schema",projection?2:1},{"issued_ns",issued},
    {"valid_until_ns",until},{"fragment",fragment}};
  if(projection) {
    validateProjectionBinding(*projection,issued,until);
    wire["projection"]=projectionBindingJson(*projection);
  }
  return wire.dump();
}

inline FragmentLease decodeFragmentLease(const std::string &wire) {
  if(wire.size()>fragment_lease_wire_limit)throw std::invalid_argument("lease exceeds wire limit");
  const auto j=nlohmann::json::parse(wire);
  const auto schema=leaseNatural(j.at("schema"));
  if(schema!=1&&schema!=2)throw std::invalid_argument("unsupported lease schema");
  FragmentLease out{leaseTime(j.at("issued_ns")),leaseTime(j.at("valid_until_ns")),j.at("fragment").get<std::string>(),{}};
  if(schema==2)out.projection=parseProjectionBinding(j.at("projection"),out.issued,out.until);
  else if(j.contains("projection"))throw std::invalid_argument("projection requires schema 2");
  return out;
}

class FragmentLeaseClock {
public:
  bool accept(std::int64_t issued,std::int64_t until,std::int64_t ros_now,std::int64_t steady_now) {
    if(!observe(ros_now,steady_now)||issued<0||issued<=issued_||issued>ros_now||
       until<=ros_now||until-issued>fragment_lease_max_ns||
       steady_now>std::numeric_limits<std::int64_t>::max()-(until-ros_now))return false;
    issued_=issued;until_=until;steady_until_=steady_now+(until-ros_now);
    return true;
  }
  bool active(std::int64_t ros_now,std::int64_t steady_now) {
    return observe(ros_now,steady_now)&&issued_>=0&&ros_now<until_&&steady_now<steady_until_;
  }
private:
  bool observe(std::int64_t ros_now,std::int64_t steady_now) {
    if(ros_now<0||steady_now<0||ros_now<last_ros_||steady_now<last_steady_)fault_=true;
    last_ros_=ros_now;last_steady_=steady_now;
    return !fault_;
  }
  std::int64_t issued_=-1,until_=0,steady_until_=0,last_ros_=-1,last_steady_=-1;
  bool fault_=false;
};

} // namespace robot_planner

