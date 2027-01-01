#pragma once

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

namespace robot_planner {

// A bounded freshness envelope for dynamic PDDL fragments; the original
// unleased topic contract is unchanged. All timestamps are nanoseconds.
inline constexpr std::int64_t fragment_lease_max_ns = 1'000'000'000;
inline constexpr std::size_t fragment_lease_wire_limit = 1024 * 1024;

struct FragmentLease {
  std::int64_t issued{}, until{};
  std::string fragment;
};

inline std::string encodeFragmentLease(const std::string &fragment, std::int64_t issued,
                                       std::int64_t until) {
  return nlohmann::json{{"schema",1},{"issued_ns",issued},
    {"valid_until_ns",until},{"fragment",fragment}}.dump();
}

inline FragmentLease decodeFragmentLease(const std::string &wire) {
  if(wire.size()>fragment_lease_wire_limit)throw std::invalid_argument("lease exceeds wire limit");
  const auto j=nlohmann::json::parse(wire);
  auto time=[](const nlohmann::json &v) -> std::int64_t {
    if(v.is_number_unsigned()) {
      auto n=v.get<std::uint64_t>();
      if(n<=static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()))
        return static_cast<std::int64_t>(n);
    } else if(v.is_number_integer()) {
      auto n=v.get<std::int64_t>();
      if(n>=0)return n;
    }
    throw std::invalid_argument("invalid lease timestamp");
  };
  if(time(j.at("schema"))!=1)throw std::invalid_argument("unsupported lease schema");
  return {time(j.at("issued_ns")),time(j.at("valid_until_ns")),j.at("fragment").get<std::string>()};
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
