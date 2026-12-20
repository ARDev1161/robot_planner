/// @file move_action_node.cpp
/// @brief PlanSys2 action (move ?r ?from ?to): drive to the centre of zone ?to with Nav2.
#include "robot_planner/nav_to_zone_action.hpp"

int main(int argc, char ** argv)
{
  return robot_planner::runNavToZoneAction(argc, argv, "move", 2);
}
