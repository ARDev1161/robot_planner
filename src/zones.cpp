#include "robot_planner/zones.hpp"

#include <cmath>
#include <limits>

#include <nlohmann/json.hpp>

#include "robot_planner/nl/text.hpp"

namespace robot_planner
{

std::vector<Zone> parseZonesJson(const std::string & json, const std::string & name_format)
{
  std::vector<Zone> out;
  const auto doc = nlohmann::json::parse(json);
  if (!doc.contains("zones")) {
    return out;
  }
  for (const auto & z : doc.at("zones")) {
    Zone zone;
    zone.id = z.at("id").get<int>();
    zone.name = name_format;
    const auto pos = zone.name.find("{id}");
    if (pos != std::string::npos) {
      zone.name.replace(pos, 4, std::to_string(zone.id));
    }
    zone.name = nl::toLower(zone.name);
    if (z.contains("name") && z.at("name").is_string()) {
      zone.label = z.at("name").get<std::string>();
    }
    zone.cx = z.at("centroid").at("x").get<double>();
    zone.cy = z.at("centroid").at("y").get<double>();
    if (z.contains("chain_code")) {
      for (const auto & p : z.at("chain_code")) {
        zone.polygon.emplace_back(p.at("x").get<double>(), p.at("y").get<double>());
      }
    }
    out.push_back(std::move(zone));
  }
  return out;
}

bool contains(const Zone & zone, double x, double y)
{
  bool inside = false;
  const auto & p = zone.polygon;
  for (std::size_t i = 0, j = p.size() ? p.size() - 1 : 0; i < p.size(); j = i++) {
    const auto [xi, yi] = p[i];
    const auto [xj, yj] = p[j];
    if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi) {
      inside = !inside;
    }
  }
  return inside;
}

std::optional<Zone> zoneAt(const std::vector<Zone> & zones, double x, double y, double max_distance)
{
  for (const auto & z : zones) {
    if (contains(z, x, y)) {
      return z;
    }
  }
  std::optional<Zone> best;
  double best_d = max_distance;
  for (const auto & z : zones) {
    const double d = std::hypot(z.cx - x, z.cy - y);
    if (d <= best_d) {
      best_d = d;
      best = z;
    }
  }
  return best;
}

std::optional<Zone> zoneByName(const std::vector<Zone> & zones, const std::string & name)
{
  const auto n = nl::toLower(name);
  for (const auto & z : zones) {
    if (z.name == n) {
      return z;
    }
  }
  return std::nullopt;
}

}  // namespace robot_planner
