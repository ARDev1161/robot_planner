// Problem fragments merged against the domain; zones from mapannotator JSON.
#include <gtest/gtest.h>

#include <fstream>
#include <sstream>

#include "robot_planner/problem_merge.hpp"
#include "robot_planner/zones.hpp"

using namespace robot_planner;

namespace
{
std::string readFile(const std::string & path)
{
  std::ifstream in(path);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

// What mapannotator (tracking on) publishes on /pddl/map.
const char * kMap = R"((define (problem map_problem)
  (:domain map_domain)
  (:objects
    robot               - robot
    zone_4   - zone
    zone_7   - zone
  )
  (:init
    (room zone_4)
    (room zone_7)
    (connected zone_4 zone_7)
    (connected zone_7 zone_4)
    (at robot ROBOT_CUR_ZONE)
  )
  (:goal (and (at robot ROBOT_GOAL_ZONE) ))
))";

const char * kZones = R"({"zones":[
  {"id":4,"type":"Room","name":"","centroid":{"x":-3.0,"y":-1.6},
   "chain_code":[{"x":-6,"y":-4},{"x":0,"y":-4},{"x":0,"y":1},{"x":-6,"y":1}],"passages":[]},
  {"id":7,"type":"Room","name":"","centroid":{"x":-4.6,"y":-6.5},
   "chain_code":[{"x":-9,"y":-9},{"x":-1,"y":-9},{"x":-1,"y":-4},{"x":-9,"y":-4}],"passages":[]}]})";
}  // namespace

TEST(Merge, MapAndRobotStateAgainstDomain)
{
  const auto domain = nl::parseDomain(readFile(std::string(TEST_SOURCE_DIR) + "/pddl/domain.pddl"));
  const std::vector<Fragment> parts = {
    Fragment::fromPddl("/pddl/map", kMap),
    Fragment::fromPddl("/pddl/robot_state", "(:objects robot - robot) (:init (at robot zone_4))"),
  };
  const auto m = mergeFragments(domain, parts, parseTypeMap({"zone:location"}), "mobile_robot_extended", "world");
  EXPECT_EQ(m.objects, (nl::ObjectList{{"robot", "robot"}, {"zone_4", "location"}, {"zone_7", "location"}}));
  ASSERT_EQ(m.facts.size(), 1u);
  EXPECT_EQ(factToString(m.facts[0]), "(at robot zone_4)");
  // room/connected are not in the domain; the placeholder names an unknown object
  EXPECT_EQ(m.dropped.size(), 5u);
  EXPECT_NE(m.pddl.find("(:goal (and))"), std::string::npos);
  EXPECT_EQ(m.pddl.find("ROBOT_GOAL_ZONE"), std::string::npos);
  // the merged problem parses back to the same content
  const auto back = nl::parseProblemPart(m.pddl);
  EXPECT_EQ(back.objects, m.objects);
  EXPECT_EQ(back.facts, m.facts);
}

TEST(Merge, UnknownTypesAndWrongArguments)
{
  const auto domain = nl::parseDomain(readFile(std::string(TEST_SOURCE_DIR) + "/pddl/domain.pddl"));
  const auto m = mergeFragments(domain, {Fragment::fromPddl("x",
    "(:objects k - zone ivan - person cup - mug) (:init (at ivan k) (following robot ivan) (person_at ivan k))")},
    {}, "d", "p");
  // without a type map "zone" is unknown -> k dropped -> facts on k dropped too
  EXPECT_EQ(m.objects, (nl::ObjectList{{"ivan", "person"}}));
  EXPECT_TRUE(m.facts.empty());
}

TEST(Zones, ParseLocateAndName)
{
  const auto zones = parseZonesJson(kZones);
  ASSERT_EQ(zones.size(), 2u);
  EXPECT_EQ(zones[0].name, "zone_4");
  EXPECT_EQ(zoneAt(zones, -3.0, 0.0)->name, "zone_4");
  EXPECT_EQ(zoneAt(zones, -5.0, -8.0)->name, "zone_7");
  EXPECT_FALSE(zoneAt(zones, 20.0, 20.0).has_value());              // far from everything
  EXPECT_EQ(zoneAt(zones, 0.5, -1.6, 4.0)->name, "zone_4");          // just outside: nearest centre
  EXPECT_DOUBLE_EQ(zoneByName(zones, "ZONE_7")->cx, -4.6);
  EXPECT_EQ(parseZonesJson(kZones, "room_{id}")[1].name, "room_7");
}
