cmake_minimum_required(VERSION 3.16)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(semantic_map LANGUAGES CXX)
  include(CTest)
endif()
find_package(semantic_map CONFIG REQUIRED)
add_library(semantic_transport STATIC src/store.cpp)
target_include_directories(semantic_transport PUBLIC include)
target_compile_features(semantic_transport PUBLIC cxx_std_17)
target_link_libraries(semantic_transport PUBLIC semantic_map::semantic_map)

# PDDL is a consumer of the independent store, not a core dependency.
add_library(semantic_map_pddl STATIC src/pddl_projection.cpp src/group_context.cpp)
target_include_directories(semantic_map_pddl PUBLIC include ../include)
target_link_libraries(semantic_map_pddl PUBLIC semantic_transport)
if(TARGET robot_planner_nl)
  target_link_libraries(semantic_map_pddl PUBLIC robot_planner_nl)
else()
  target_sources(semantic_map_pddl PRIVATE ../src/problem_merge.cpp ../src/nl/pddl.cpp ../src/nl/text.cpp)
endif()
if(BUILD_TESTING)
  add_executable(robot_planner_gbnf_test ../test/test_gbnf.cpp)
  target_compile_features(robot_planner_gbnf_test PRIVATE cxx_std_17)
  target_include_directories(robot_planner_gbnf_test PRIVATE ../include)
  add_test(NAME robot_planner_gbnf COMMAND robot_planner_gbnf_test)
  if(MSVC)
    target_compile_options(robot_planner_gbnf_test PRIVATE /UNDEBUG)
  else()
    target_compile_options(robot_planner_gbnf_test PRIVATE -UNDEBUG)
  endif()
  foreach(test store projection group_context)
    add_executable(semantic_map_${test}_test tests/${test}_test.cpp)
    if(test STREQUAL "store")
      target_link_libraries(semantic_map_${test}_test PRIVATE semantic_transport)
    else()
      target_link_libraries(semantic_map_${test}_test PRIVATE semantic_map_pddl)
    endif()
    add_test(NAME semantic_map_${test} COMMAND semantic_map_${test}_test)
    if(MSVC)
      target_compile_options(semantic_map_${test}_test PRIVATE /UNDEBUG)
    else()
      target_compile_options(semantic_map_${test}_test PRIVATE -UNDEBUG)
    endif()
  endforeach()
endif()

# JSON/ROS transport is optional for standalone container builds.
if(NOT TARGET nlohmann_json::nlohmann_json)
  find_package(nlohmann_json QUIET)
endif()
if(TARGET nlohmann_json::nlohmann_json)
  add_library(semantic_service_translation STATIC src/service_translation.cpp)
  target_link_libraries(semantic_service_translation PUBLIC semantic_map_pddl nlohmann_json::nlohmann_json)
  if(NOT TARGET robot_planner_nl)
    target_sources(semantic_service_translation PRIVATE ../src/nl/translator.cpp ../src/nl/llm_types.cpp)
  endif()
  if(BUILD_TESTING)
    add_executable(semantic_service_translation_test tests/service_translation_test.cpp)
    target_link_libraries(semantic_service_translation_test PRIVATE semantic_service_translation)
    add_test(NAME semantic_service_translation COMMAND semantic_service_translation_test)
  endif()

  add_library(semantic_map_wire STATIC src/wire.cpp)
  target_link_libraries(semantic_map_wire PUBLIC semantic_transport nlohmann_json::nlohmann_json)
  option(SEMANTIC_MAP_BUILD_BENCHMARKS "Build standalone planning view benchmark" OFF)
  if(SEMANTIC_MAP_BUILD_BENCHMARKS)
    add_executable(semantic_map_planning_benchmark tests/benchmark_planning_view.cpp)
    target_link_libraries(semantic_map_planning_benchmark PRIVATE semantic_map_wire)
  endif()

  if(BUILD_TESTING)
    add_executable(semantic_group_context_probe tests/group_context_probe.cpp)
    target_link_libraries(semantic_group_context_probe PRIVATE semantic_map_wire semantic_map_pddl)
    add_executable(semantic_map_fragment_lease_test tests/fragment_lease_test.cpp)
    target_compile_features(semantic_map_fragment_lease_test PRIVATE cxx_std_17)
    target_include_directories(semantic_map_fragment_lease_test PRIVATE ../include)
    target_link_libraries(semantic_map_fragment_lease_test PRIVATE nlohmann_json::nlohmann_json)
    add_test(NAME semantic_map_fragment_lease COMMAND semantic_map_fragment_lease_test)
    if(MSVC)
      target_compile_options(semantic_map_fragment_lease_test PRIVATE /UNDEBUG)
    else()
      target_compile_options(semantic_map_fragment_lease_test PRIVATE -UNDEBUG)
    endif()
    add_executable(semantic_map_wire_test tests/wire_test.cpp)
    target_link_libraries(semantic_map_wire_test PRIVATE semantic_map_wire)
    add_test(NAME semantic_map_wire COMMAND semantic_map_wire_test)
    if(MSVC)
      target_compile_options(semantic_map_wire_test PRIVATE /UNDEBUG)
    else()
      target_compile_options(semantic_map_wire_test PRIVATE -UNDEBUG)
    endif()
  endif()
endif()

if(TARGET robot_planner_nl)
  add_executable(semantic_map_node ros/semantic_map_node.cpp)
  target_link_libraries(semantic_map_node semantic_map_wire)
  ament_target_dependencies(semantic_map_node rclcpp std_msgs std_srvs)
  add_executable(semantic_pddl_node ros/semantic_pddl_node.cpp)
  target_link_libraries(semantic_pddl_node semantic_map_wire semantic_map_pddl)
  ament_target_dependencies(semantic_pddl_node rclcpp std_msgs)
  add_executable(semantic_service_probe ros/service_translation_probe.cpp)
  target_link_libraries(semantic_service_probe semantic_service_translation semantic_map_wire CURL::libcurl)
  ament_target_dependencies(semantic_service_probe rclcpp std_srvs)
  install(TARGETS semantic_map_node semantic_pddl_node semantic_service_probe DESTINATION lib/robot_planner)
  install(TARGETS semantic_transport semantic_map_wire semantic_service_translation ARCHIVE DESTINATION lib)
  option(SEMANTIC_MAP_ROS_TESTS "Run isolated ROS2 semantic map integration test" OFF)
  if(BUILD_TESTING AND SEMANTIC_MAP_ROS_TESTS)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(NAME semantic_map_ros_snapshot_service COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/tests/ros_snapshot_service.py --store $<TARGET_FILE:semantic_map_node>)
    set_tests_properties(semantic_map_ros_snapshot_service PROPERTIES TIMEOUT 30
      ENVIRONMENT "ROS_DOMAIN_ID=164")
    add_test(NAME semantic_map_ros_service_translation COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/tests/ros_service_translation.py
      --store $<TARGET_FILE:semantic_map_node>
      --projection $<TARGET_FILE:semantic_pddl_node>
      --aggregator $<TARGET_FILE:pddl_aggregator>
      --probe $<TARGET_FILE:semantic_service_probe>
      --output ${CMAKE_CURRENT_BINARY_DIR}/ros-service-translation)
    set_tests_properties(semantic_map_ros_service_translation PROPERTIES TIMEOUT 120
      ENVIRONMENT "ROS_DOMAIN_ID=165")
    add_test(NAME semantic_map_ros_contract COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/tests/ros_contract.py
      --store $<TARGET_FILE:semantic_map_node>
      --projection $<TARGET_FILE:semantic_pddl_node>
      --aggregator $<TARGET_FILE:pddl_aggregator>
      --group-probe $<TARGET_FILE:semantic_group_context_probe>
      --output ${CMAKE_CURRENT_BINARY_DIR}/ros-contract)
    add_test(NAME semantic_map_ros_lease_crash COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/tests/ros_lease_contract.py
      --store $<TARGET_FILE:semantic_map_node>
      --projection $<TARGET_FILE:semantic_pddl_node>
      --aggregator $<TARGET_FILE:pddl_aggregator>
      --output ${CMAKE_CURRENT_BINARY_DIR}/ros-lease-crash --leased --crash)
    set_tests_properties(semantic_map_ros_lease_crash PROPERTIES TIMEOUT 45
      ENVIRONMENT "ROS_DOMAIN_ID=162")
    add_test(NAME semantic_map_ros_lease_problem_expert COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/tests/ros_lease_contract.py
      --store $<TARGET_FILE:semantic_map_node>
      --projection $<TARGET_FILE:semantic_pddl_node>
      --aggregator $<TARGET_FILE:pddl_aggregator>
      --output ${CMAKE_CURRENT_BINARY_DIR}/ros-lease-problem-expert --leased --crash --sync)
    set_tests_properties(semantic_map_ros_lease_problem_expert PROPERTIES TIMEOUT 60
      ENVIRONMENT "ROS_DOMAIN_ID=163")
    set_tests_properties(semantic_map_ros_contract PROPERTIES TIMEOUT 90
      ENVIRONMENT "ROS_DOMAIN_ID=161")
  endif()
endif()


