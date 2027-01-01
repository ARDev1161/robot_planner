#pragma once
#include <semantic_map/store.hpp>

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace semantic_transport {

// Nanoseconds in one explicitly selected clock/session. Never mix epochs.
using Time = std::int64_t;
using Vec3 = std::array<double, 3>;
using Covariance = std::array<double, 9>;  // row-major positional covariance
struct MapEpoch {
  std::string id;
  std::uint64_t revision;
  std::string frame;
};
struct Point { Vec3 position; };
struct Box { Vec3 min, max; };
struct Cloud { std::vector<Vec3> points; };
struct WeightedPoint { Vec3 position; double weight; };
struct WeightedCloud {
  std::vector<WeightedPoint> points;
  ::semantic_map::WeightSemantics semantics{::semantic_map::WeightSemantics::RelativeWeight};
};
struct Bearing {
  double azimuth_rad, elevation_rad;
  std::optional<double> angular_stddev_rad;
};
using Geometry = std::variant<Point, Box, Cloud, WeightedCloud, Bearing>;
enum class Kind { person, robot, object, sound_source, other };

struct Observation {
  std::string id;  // producer-provided persistent identity (not a PDDL symbol)
  Kind kind;
  std::string label;
  Geometry geometry;
  double confidence;
  std::optional<Covariance> covariance;
};
struct Relation {
  std::string subject, predicate, target;
  double confidence;
};
struct Batch {
  MapEpoch map;
  std::string source;
  std::uint64_t sequence;
  Time stamp;
  Time ttl;
  std::vector<Observation> observations;
  std::vector<Relation> relations;
  ::semantic_map::Provenance provenance{::semantic_map::Provenance::Declared};
};
struct Limits {
  std::size_t sources = 32;
  std::size_t observations_per_source = 4096;
  std::size_t points_per_source = 1'000'000;
  Time max_ttl = 60'000'000'000LL;
  std::size_t relations_per_source = 8192;
};
enum class Result { accepted, invalid, wrong_map, out_of_order, expired, capacity };
struct Snapshot {
  MapEpoch map;
  Time at;
  std::vector<std::shared_ptr<const Batch>> batches;
};

// Full replacement per source; no inference, classification or identity fusion.
// Canonical shared record snapshots are immutable; compatibility DTOs are
// reconstructed only for transport/projection, not retained as a second store.
// One Store per map/clock session; advance_map invalidates all old batches.
class Store {
public:
  explicit Store(MapEpoch map, Limits limits = {});
  Result replace(Batch batch, Time now);
  Snapshot snapshot(Time now) const;
  ::semantic_map::Snapshot canonical_snapshot(Time now) const;
  std::vector<std::pair<std::string,std::uint64_t>> active_keys(Time now) const;
  bool advance_map(MapEpoch map);

private:
  MapEpoch map_;
  Limits limits_;
  mutable std::mutex mutex_;
  struct SourceState {
    std::uint64_t sequence;
    Time stamp;
    Time ttl;
    ::semantic_map::Provenance provenance;
    bool active;
  };
  void prune_expired(Time now) const;
  void advance_clock(Time now) const;
  std::unique_ptr<::semantic_map::Store> records_;
  mutable std::map<std::string, SourceState> batches_;
  mutable Time high_water_ = 0;
};

}  // namespace semantic_transport
