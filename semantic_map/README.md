# Semantic Map

A robot-independent C++17 **observation container**. Sensors and perception
nodes retain ownership of transforms, identity tracking, classification and
fusion. The map does not contain a neural network or infer affordances.

```mermaid
flowchart LR
  Vision["Vision / tracker"] -->|"Batch: entities, regions, relations"| Store["Semantic Map store"]
  Audio["Audio / DoA"] -->|"Batch: sound-source point cloud"| Store
  Lidar["Lidar / spatial perception"] -->|"Batch: geometric evidence"| Store
  Map["MapAnnotator / map owner"] -->|"Map epoch + authoritative zone IDs"| Store
  Store -->|"Immutable fresh snapshot"| Projector["Separate PDDL projection"]
  Map -->|"PDDL map fragment"| Aggregator["Existing pddl_aggregator"]
  Projector -->|"Typed object / init facts"| Aggregator
  Aggregator -->|"PDDL problem"| Planner["PlanSys2 / NL goal pipeline"]
```

A batch is a complete replacement for one producer. It includes source,
monotonic sequence, observation timestamp and TTL (nanoseconds in one clock
session), exact map identity/revision/frame, entities, and explicit relations.
Entity geometry supports a point, axis-aligned 3D box or point cloud, with
confidence and optional positional covariance. Unknown classes are retained.
Expired payloads are freed when the container is serviced; the bounded
source watermark remains, preventing replays. Snapshots own immutable data.

The separate PDDL projector uses an explicit producer/class mapping and
relation allowlist. It never derives support, location, grasp capability or
recipient status from geometric resemblance. Conflicting single-target
relations and ambiguous duplicate identities are omitted. External IDs are
taken from the authoritative map/capability fragments, and the existing
aggregator performs final domain validation. Affordance estimation belongs
in an independent producer.

## Native build/test

```sh
cmake -S semantic_map -B build/semantic_map -DCMAKE_BUILD_TYPE=Release
cmake --build build/semantic_map
ctest --test-dir build/semantic_map --output-on-failure
```

The tests compile the real existing PDDL merger/parser, without ROS, GPU or
robot hardware. The roster regression uses mocked upstream observations:
five people become four, and one recipient changes seat. Invalid,
ambiguous, stale and wrong-map observations are excluded. The native
contract is verified; a ROS transport, live PlanSys2 execution and a
physical five-cup demonstration remain separate milestones.
