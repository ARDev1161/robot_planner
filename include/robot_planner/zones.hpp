// Zones of the map as published by mapannotator (/mapannotator/rc_agent_zones JSON):
// polygon and centre in the map frame, named like the PDDL objects (zone_<id>).
#pragma once

#include <optional>
#include <string>
#include <vector>

namespace robot_planner
{

struct Zone
{
  int id = 0;
  std::string name;     // PDDL object name, e.g. "zone_4"
  std::string label;    // human name set on the map (mapannotator "name"), may be empty
  double cx = 0.0;      // centre (map frame, metres) - a navigation target inside the zone
  double cy = 0.0;
  std::vector<std::pair<double, double>> polygon;
};

// name_format: "{id}" is replaced by the zone id (mapannotator with tracking: "zone_{id}").
std::vector<Zone> parseZonesJson(const std::string & json, const std::string & name_format = "zone_{id}");

bool contains(const Zone & zone, double x, double y);

// Zone containing (x, y); else the zone with the nearest centre within max_distance metres.
std::optional<Zone> zoneAt(const std::vector<Zone> & zones, double x, double y, double max_distance = 1.0);

std::optional<Zone> zoneByName(const std::vector<Zone> & zones, const std::string & name);

}  // namespace robot_planner
