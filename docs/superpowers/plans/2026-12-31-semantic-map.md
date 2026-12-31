# Semantic Map Implementation Plan

**Goal:** Store independent spatial observation batches for any robot and project qualified evidence into PDDL.

**Architecture:** A portable C++17 container publishes immutable source batches to readers. Separate transport and PDDL projection are consumers, not the container's responsibility.

**Tech Stack:** C++17, CMake/CTest, ROS 2 Jazzy adapters, existing robot_planner fragment merge.

**Spec:** docs/superpowers/specs/2026-12-31-semantic-map-design.md

- [x] Stage 1: Write standalone native tests for update ordering, geometry, covariance, TTL, immutable snapshots, map changes and source isolation. Watch fail. Implement semantic_map/include/semantic_map/store.hpp and semantic_map/src/store.cpp; run CTest.
- [ ] Stage 2: Add separate projection from fresh snapshot to typed PDDL fragment, using explicit mappings and relation evidence. Verify using the existing problem_merge parser with positive and rejected input. Add ROS transport with bounded input and expiry updates.
- [ ] Stage 3: Use measured office map facts, explicit simulated sensor roster, and real solver to test the same request for five/four recipients; preserve goals, domain, problem and verified plan. Physical G1 remains a separate qualification.
