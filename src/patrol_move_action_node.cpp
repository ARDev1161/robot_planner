/// @file patrol_move_action_node.cpp
/// @brief PlanSys2 action (patrol_move ?r ?current ?next): drive to the centre of zone ?next with Nav2.
#include "robot_planner/nav_to_zone_action.hpp"

int main(int argc, char ** argv)
{
  return robot_planner::runNavToZoneAction(argc, argv, "patrol_move", 2);
}
