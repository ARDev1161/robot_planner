cmake_minimum_required(VERSION 3.5)
project(robot_planner)

# Устанавливаем стандарт C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Поиск необходимых пакетов
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(plansys2_executor REQUIRED)
find_package(plansys2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(plansys2_upf_plan_solver REQUIRED)
find_package(plansys2_problem_expert REQUIRED)
find_package(plansys2_pddl_parser REQUIRED)
find_package(plansys2_planner REQUIRED)
find_package(plansys2_domain_expert REQUIRED)
find_package(pluginlib REQUIRED)
find_package(CURL REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

# Собираем единое приложение со всеми нодами
add_executable(robot_planner
  src/main.cpp
  src/plan_executor.cpp
  src/bt_converter.cpp
  src/pddl_template_receiver.cpp
)
ament_target_dependencies(robot_planner
  rclcpp
  std_msgs
  yaml-cpp
  behaviortree_cpp_v3
  plansys2_executor
  rclcpp_action
  nav2_msgs
)
target_link_libraries(robot_planner nlohmann_json::nlohmann_json)

# Action nodes
add_executable(ask_charge_action_node src/ask_charge_action_node.cpp)
ament_target_dependencies(ask_charge_action_node
  rclcpp
  plansys2_executor
  rclcpp_action
  nav2_msgs
  lifecycle_msgs
)

add_executable(charge_action_node src/charge_action_node.cpp)
ament_target_dependencies(charge_action_node
  rclcpp
  plansys2_executor
  rclcpp_action
  nav2_msgs
  lifecycle_msgs
)

add_executable(drop_action_node src/drop_action_node.cpp)
ament_target_dependencies(drop_action_node
  rclcpp
  plansys2_executor
  rclcpp_action
  nav2_msgs
  lifecycle_msgs
)

add_executable(follow_person_action_node src/follow_person_action_node.cpp)
ament_target_dependencies(follow_person_action_node
  rclcpp
  plansys2_executor
  rclcpp_action
  nav2_msgs
  lifecycle_msgs
)

add_executable(move_action_node src/move_action_node.cpp)
target_link_libraries(move_action_node robot_planner_nl)
ament_target_dependencies(move_action_node
  rclcpp
  std_msgs
  plansys2_executor
  rclcpp_action
  nav2_msgs
  lifecycle_msgs
)

add_executable(patrol_move_action_node src/patrol_move_action_node.cpp)
target_link_libraries(patrol_move_action_node robot_planner_nl)
ament_target_dependencies(patrol_move_action_node
  rclcpp
  std_msgs
  plansys2_executor
  rclcpp_action
  nav2_msgs
  lifecycle_msgs
)

add_executable(pickup_action_node src/pickup_action_node.cpp)
ament_target_dependencies(pickup_action_node
  rclcpp
  plansys2_executor
  rclcpp_action
  nav2_msgs
  lifecycle_msgs
)

add_executable(search_action_node src/search_action_node.cpp)
ament_target_dependencies(search_action_node
  rclcpp
  plansys2_executor
  rclcpp_action
  nav2_msgs
  lifecycle_msgs
)

add_executable(visit_action_node src/visit_action_node.cpp)
ament_target_dependencies(visit_action_node
  rclcpp
  plansys2_executor
  rclcpp_action
  nav2_msgs
  lifecycle_msgs
)

add_executable(wait_action_node src/wait_action_node.cpp)
ament_target_dependencies(wait_action_node
  rclcpp
  plansys2_executor
  rclcpp_action
  nav2_msgs
  lifecycle_msgs
)

add_executable(wait_and_watch_action_node src/wait_and_watch_action_node.cpp)
ament_target_dependencies(wait_and_watch_action_node
  rclcpp
  plansys2_executor
  rclcpp_action
  nav2_msgs
  lifecycle_msgs
)

add_executable(goal_gateway src/goal_gateway.cpp)
ament_target_dependencies(goal_gateway
  rclcpp
  std_msgs
  plansys2_problem_expert
  plansys2_domain_expert
  plansys2_planner
  plansys2_executor
  plansys2_pddl_parser
)

add_executable(pddl_aggregator pddl_aggregator/src/pddl_aggregator.cpp)
target_link_libraries(pddl_aggregator robot_planner_nl)
ament_target_dependencies(pddl_aggregator
  rclcpp
  std_msgs
  std_srvs
  ament_index_cpp
  plansys2_msgs
  plansys2_problem_expert
)

# The robot's own facts (zone it stands in) as a PDDL fragment for pddl_aggregator.
add_executable(robot_state_node src/robot_state_node.cpp)
target_link_libraries(robot_state_node robot_planner_nl)
ament_target_dependencies(robot_state_node rclcpp std_msgs tf2 tf2_ros)

# Установка исполняемых файлов
install(TARGETS
  robot_planner
  pddl_aggregator
  robot_state_node
  goal_gateway
  ask_charge_action_node
  charge_action_node
  drop_action_node
  follow_person_action_node
  move_action_node
  patrol_move_action_node
  pickup_action_node
  search_action_node
  visit_action_node
  wait_action_node
  wait_and_watch_action_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install public headers
install(DIRECTORY include/
  DESTINATION include
)

# Установка launch-файлов, конфигурации и PDDL файлов
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)
install(DIRECTORY pddl_aggregator/launch/
  DESTINATION share/${PROJECT_NAME}/launch/pddl_aggregator
)
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)
install(DIRECTORY pddl/
  DESTINATION share/${PROJECT_NAME}/pddl
)

# Operator phrases -> PDDL goals (nl_goal_node). The LLM is a pluginlib plugin
# (base robot_planner::nl::LlmBackend); llama.cpp server is built in, others live elsewhere.
add_library(robot_planner_nl SHARED
  src/nl/text.cpp
  src/nl/pddl.cpp
  src/nl/llm_types.cpp
  src/nl/translator.cpp
  src/nl/talk.cpp
  src/problem_merge.cpp
  src/zones.cpp
)
target_include_directories(robot_planner_nl PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(robot_planner_nl nlohmann_json::nlohmann_json)

add_library(robot_planner_llama_cpp_backend SHARED src/nl/llama_cpp_server_backend.cpp)
target_link_libraries(robot_planner_llama_cpp_backend robot_planner_nl nlohmann_json::nlohmann_json CURL::libcurl)
ament_target_dependencies(robot_planner_llama_cpp_backend rclcpp pluginlib)
pluginlib_export_plugin_description_file(robot_planner nl_backends.xml)

add_executable(nl_goal_node src/nl/nl_goal_node.cpp)
target_link_libraries(nl_goal_node robot_planner_nl)
ament_target_dependencies(nl_goal_node rclcpp std_msgs std_srvs sensor_msgs pluginlib ament_index_cpp)

install(TARGETS robot_planner_nl robot_planner_llama_cpp_backend
  EXPORT export_robot_planner_nl
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS nl_goal_node DESTINATION lib/${PROJECT_NAME})

# Training-data helper: the exact nl_goal prompt for a world + command (no ROS needed).
add_executable(nl_prompt src/nl/nl_prompt_tool.cpp)
target_link_libraries(nl_prompt robot_planner_nl)
ament_export_targets(export_robot_planner_nl HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp pluginlib nlohmann_json)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 QUIET COMPONENTS Interpreter)
  if(Python3_Interpreter_FOUND)
    add_test(NAME nl_prompt_context COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_nl_prompt_context.py $<TARGET_FILE:nl_prompt>)
  endif()
  add_executable(test_llama_chat_contract test/test_llama_chat_contract.cpp)
  target_link_libraries(test_llama_chat_contract nlohmann_json::nlohmann_json)
  add_test(NAME llama_chat_contract COMMAND test_llama_chat_contract)
  if(Python3_Interpreter_FOUND)
    add_executable(llama_chat_http_probe test/llama_chat_http_probe.cpp)
    target_link_libraries(llama_chat_http_probe nlohmann_json::nlohmann_json CURL::libcurl)
    add_test(NAME llama_chat_http COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/test_llama_chat_http.py $<TARGET_FILE:llama_chat_http_probe>)
  endif()
  ament_add_gtest(test_nl test/test_nl.cpp)
  if(TARGET test_nl)  # not created when gtest is missing
    target_compile_definitions(test_nl PRIVATE TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(test_nl robot_planner_nl)
  endif()
  ament_add_gtest(test_translation_view test/test_translation_view.cpp)
  if(TARGET test_translation_view)
    target_link_libraries(test_translation_view robot_planner_nl)
  endif()
  ament_add_gtest(test_world test/test_world.cpp)
  if(TARGET test_world)
    target_compile_definitions(test_world PRIVATE TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(test_world robot_planner_nl)
  endif()
endif()

option(ROBOT_PLANNER_ENABLE_SEMANTIC_MAP "Build optional Semantic Map transport and PDDL projection" OFF)
if(ROBOT_PLANNER_ENABLE_SEMANTIC_MAP)
  add_subdirectory(semantic_map)
  install(TARGETS semantic_map_pddl ARCHIVE DESTINATION lib)
  install(DIRECTORY semantic_map/include/ DESTINATION include)
endif()

ament_package()



