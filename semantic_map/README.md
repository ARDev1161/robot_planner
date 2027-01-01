# Semantic Map

A ROS/PDDL transport adapter for the independent C++17 **semantic_map** observation container. Sensors and perception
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
Entity geometry supports a point, axis-aligned 3D box, polygon, 6D pose, legacy point cloud, explicit weighted point cloud, direction/bearing or explicitly unknown geometry. Observations carry confidence and optional positional covariance. Pose carries optional intrinsic six-dimensional covariance; orientation is a unit quaternion (scalar first). Bearing also preserves angular standard deviation. Unknown classes are retained.
The independent canonical library owns immutable observations and relations. The transport retains only source sequence/TTL/provenance metadata and reconstructs compatibility DTOs transiently on publication. The canonical identity field is a reported reference, not an implicit declaration of entity ownership. A legacy schema-1 observation uses its ID as the reported entity identity. Schema-2 extended geometries default to unassociated observations; producers may explicitly provide a separate stable entity_id or null for an anonymous measurement. The observation ID remains producer-local and does not become a PDDL object by itself. Unweighted v1 point clouds retain each point with equal relative weight; this does not claim probability mass. Schema 2 weighted clouds preserve explicit weight semantics (relative weight, probability mass, or density) and each sample weight. Probability masses must sum to one; relative weights and density are not silently normalized. Bearings retain azimuth, elevation and optional angular standard deviation, not an invented source position. Optional batch provenance (observed/estimated/simulated/declared) defaults to declared for older producers. Expired payloads are freed when the container is serviced; the bounded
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
cmake -S semantic_map -B build/semantic_map -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH=/path/to/installed/semantic_map
cmake --build build/semantic_map
ctest --test-dir build/semantic_map --output-on-failure
```

The tests compile the real existing PDDL merger/parser, without ROS, GPU or
robot hardware. The roster regression uses mocked upstream observations:
five people become four, and one recipient changes seat. Invalid,
ambiguous, stale and wrong-map observations are excluded. The native
contract and ROS transport/aggregator contract are verified; live physical
five-cup execution remains a separate milestone.

## ROS 2 transport (Jazzy)

Install the canonical package at commit `24ff61812fb31a2243860967d3a95186decbbc49` and configure Robot Planner with `-DROBOT_PLANNER_ENABLE_SEMANTIC_MAP=ON`. The default build stays usable without this optional package. The ROS-enabled Robot Planner build adds two distinct nodes. Neither starts
a classifier or controls actuators.

| Topic | Type | Direction and contract |
|---|---|---|
| /semantic_map/batch | std_msgs/msg/String | Input, reliable volatile; a complete source-owned schema-1 or schema-2 JSON batch |
| /semantic_map/epoch | std_msgs/msg/String | Input, reliable transient-local; explicit map owner epoch |
| /semantic_map/snapshot | std_msgs/msg/String | Output, reliable transient-local; complete spatial snapshot serialized only after a batch/expiry/epoch change |
| /semantic_map/planning_snapshot | std_msgs/msg/String | Output, reliable transient-local; same versioned sources, explicit identities and relations, without spatial payload (default projector input) |
| /semantic_map/planning_context | std_msgs/msg/String | Input to projector, reliable transient-local; exact map epoch, stamp, TTL, authoritative external object/type IDs |
| /pddl/semantic_map | std_msgs/msg/String | Output from projector; configured PDDL objects and init facts, including replacement with an empty fragment when expired |

Use the node with an explicit map ID and allowlist, e.g.:

```sh
ros2 run robot_planner semantic_map_node --ros-args \
  -p map_id:=office_a -p allowed_sources:="[camera, audio, lidar]"
ros2 run robot_planner semantic_pddl_node --ros-args -p config_file:=/path/to/projection.json
```

Add `/pddl/semantic_map` to the aggregator's `fragment_topics`.
The projector defaults to `/semantic_map/planning_snapshot`; configure
`-p snapshot_topic:=/semantic_map/snapshot` for a legacy publisher or
recording without the compact view. The full spatial snapshot remains
available to visualization, perception and VLM consumers. The compact
view is not a spatial map and must not be used for navigation or
geometric reasoning.
Do not run the projector until the map owner emits a matching planning
context. This is an explicit integration contract, not an automatic
MapAnnotator epoch publisher. The context must be refreshed within its TTL.
All timing is in the same ROS clock session; a clock reset needs restart.
Producers must publish periodically, with a new sequence and current stamp.

Example batch (stamp_ns must be actual ROS time, not this illustrative value):

```json
{"schema":1,"map":{"id":"office_a","revision":1,"frame":"map"},"source":"camera","sequence":1,"stamp_ns":123,"ttl_ns":2000000000,"observations":[{"id":"person_1","kind":"person","label":"person","geometry":{"type":"box","min":[1,2,0],"max":[1.5,2.5,1.8]},"confidence":0.93}],"relations":[{"subject":"person_1","predicate":"located_in","target":"zone_19","confidence":0.95}]}
```

### Explicit audio evidence (schema 2)

The new geometry discriminants are opt-in. Legacy messages and
snapshots containing only legacy batches remain schema 1. A snapshot
with schema-2 evidence is schema 2 and may contain unchanged schema-1
producer batches. The epoch and planning-context messages remain schema 1.
Consumers must accept both versions before receiving new data.
Example geometry values:

```json
{"type":"bearing","azimuth_rad":0.4,"elevation_rad":-0.2,"angular_stddev_rad":0.08}
{"type":"weighted_cloud","weight_semantics":"probability_mass","points":[{"position":[1,2,3],"weight":0.25},{"position":[3,2,1],"weight":0.75}]}
```

The adapter does not infer speaker identity, resolve sound localization,
or convert anonymous observations to PDDL objects, even if their source
and class match a mapping. A qualified explicitly associated identity
may be projected by an allowlisted consumer. Bearing angles are in the
declared common frame; a bearing alone does not claim an origin or a
three-dimensional source position. Additional schema-2 geometry examples:

```json
{"type":"pose","position":[1,2,0],"quaternion_wxyz":[1,0,0,0]}
{"type":"polygon","vertices":[[0,0,0],[1,0,0],[1,1,0]]}
{"type":"unknown"}
```

A producer may add `"entity_id":"person_7"` to an observation to associate
it with a stable entity, or `"entity_id":null` to explicitly mark it
anonymous (including a point/box/cloud). Absent entity_id defaults to the
legacy observation ID for point/box/cloud, otherwise unknown identity.
The adapter preserves the canonical pose covariance when supplied.
Covariance is validated structurally; calibration is a producer concern.

The transport is a bounded interoperability layer (1 MiB/batch, 16 MiB/snapshot,
up to eight configured producers), not a high-rate raw point cloud transport.
It preserves geometric clouds as observations, but a typed binary or
shared-memory transport can replace JSON without changing the container or
projection. The source names are claims, not cryptographic authentication.
A crashed projector cannot retract its last latched raw PDDL fragment.
Use the optional bounded dynamic-fragment lease described below to remove
expired fragments from the aggregator independently of the producer.
In-process expiration and map-revision handling are tested with actual ROS 2
and the aggregator; complete execution admission is a separate gate.

Enable the optional ROS test with `-DSEMANTIC_MAP_ROS_TESTS=ON` in a sourced
Jazzy build. The test assumes an isolated ROS domain (161); no hardware.
The standalone wire codec test is enabled when nlohmann_json is available.

Verification on 31 December 2026: standalone CTest 3/3 (GCC 14.2,
-Wall -Wextra -Wpedantic -Werror), live Jazzy test with actual aggregator
and simulated observations passed five-to-four recipients, changed seat,
source replay rejection, batch expiry, context expiry, old-map rejection
and new-revision admission. The aggregator was built from the exact
feature/map-planning source with the G1 integration's existing PlanSys2 v4
constructor compatibility change (`ProblemExpertClient(ClientNode::Interfaces(*this))`);
the unmodified older constructor does not compile against that installed
PlanSys2. The entire legacy Robot Planner package was not rebuilt here.

## Backend grammar compatibility

The llama.cpp server backend encodes underscores and hyphens in nonterminal rule names without changing quoted PDDL literals, character classes or comments. This leaves the Genie grammar generator unchanged. The two generated group-service diagnostics match byte-for-byte the grammar text already accepted by the pinned llama.cpp parser. The native regression also checks distinct rule names do not collide.

## Explicit semantic groups and goal macros (experimental consumer)

The canonical map remains a passive container. A separate producer (e.g.
dialogue context) may publish a group identity as an observation with a
configured label, and explicit membership relations with confidence.
The consumer-side group context has an independent source/class allowlist,
an authoritative membership relation, a bounded configurable roster size,
and exact map epoch/source sequence/time binding for only the configured group and member-class producers. It excludes a whole group
when any stated member is unqualified, ambiguous, duplicated or absent.
No group is inferred from spatial proximity, and expiry/revision/replacement of a relevant source invalidates old macro references. Unrelated audio or lidar updates cannot invalidate an otherwise unchanged group. A newly active configured member producer does invalidate the old binding. The group macro predicate and the member
predicate are configurable; the lowering stage accepts a single exact group
goal and emits a conjunction of member goals for ordinary execution-domain
validation. It neither creates PDDL actions nor chooses the transport method.
The group context is not automatically injected into the execution problem.

The native contract tests group replacement, mismatched relevant source versions, unrelated source arrival/expiry, newly active relevant producer, invalid members, unknown group, malformed/mixed goals, expiry and capacity.
The ROS contract can exercise the actual store with a declared, simulated
dialogue producer and a group-probe executable. The G1 staged test consumes
recorded Qwen outputs on the actual canonical ROS snapshots, then the actual
PDDL aggregator and Kairos planner. This is not yet a live LLM ROS node:
the runtime must pass the exact admitted snapshot binding into the
translator, revalidate on goal admission, and implement consumer-specific
item/recipient grounding and the physical skills.

### 2027-01-01 verification

Native store, wire, projection, group context and GBNF contracts passed
with GCC 14.2 and strict warnings; the canonical core's three tests passed.
The live Jazzy store/projector/actual aggregator contract passed with both
legacy vision/dialogue and schema-2 simulated audio evidence. The snapshot
retained exact weights and bearing uncertainty; no audio observation was
converted into an unsupported PDDL identity or recipient. The 5-to-4
recipient/group change and expiration/revision checks remained valid.

### 2027-01-01 complete spatial/identity contract

Schema-2 pose, polygon, unknown geometry and explicit entity association
round-trip through the canonical store and real ROS 2 nodes. The live
aggregator projected a named person from a tracked pose using the reported
entity ID rather than the observation ID. Anonymous audio and polygons were
not projected even with a matching class rule. The group dependency scope
is tested against unrelated audio updates and a newly active configured
member producer. Legacy producer schema-1 semantics remain compatible.

### Planning-view resource measurement (synthetic)

The PDDL projector needs identity, type, confidence, explicit relations
and freshness, not point-cloud coordinates. The compact view is derived
directly from the canonical immutable records, not from a second stored
world map. Anonymous identity stays anonymous, and the same projection
validation applies. The node still publishes the complete snapshot for
spatial consumers. The actual ROS contract checks both topics and the
resulting identical PDDL facts.

Native x86-64 Linux, GCC 14.2, -O2, eight producers, 60 update/serialize/
parse iterations at each size. Each producer reports one synthetic
weighted cloud. Times are wall-clock averages, not ROS end-to-end or
embedded-device benchmarks. Peak RSS includes the original store in
both modes, so it is not a measurement of the standalone projector.

| Points per producer | Full bytes | Compact bytes | Full encode/decode ms | Compact encode/decode ms | Full/compact peak RSS KiB |
|---:|---:|---:|---:|---:|---:|
| 128 | 46,246 | 2,438 | 1.30 / 1.75 | 0.126 / 0.155 | 2,488 / 1,976 |
| 1,024 | 352,798 | 2,438 | 11.28 / 18.76 | 0.080 / 0.103 | 6,564 / 2,232 |
| 4,096 | 1,425,614 | 2,438 | 43.86 / 131.30 | 0.080 / 0.094 | 20,572 / 3,260 |

Build the optional benchmark with `-DSEMANTIC_MAP_BUILD_BENCHMARKS=ON`
and run `semantic_map_planning_benchmark 4096 full` and
`semantic_map_planning_benchmark 4096 compact`. The benchmark is not a
CI timing gate. The original store and full spatial snapshot have not
been discarded; the improvement applies specifically to the planning
view and downstream parser.


### Optional bounded freshness for dynamic PDDL fragments

The raw `/pddl/semantic_map` topic intentionally remains compatible with
existing deployments. A live projector retracts its own expired data, but a
crashed projector cannot publish that retraction. The aggregator's raw
fragment cache consequently retains the last fragment until replaced.

For dynamic semantic sources, opt into an independent freshness lease:

```sh
ros2 run robot_planner semantic_pddl_node --ros-args \
  -p config_file:=/path/to/projection.json \
  -p lease_output_topic:=/pddl/semantic_map_lease
# Set these parameters on pddl_aggregator (retain other required static topics):
# fragment_topics: [/pddl/map, /pddl/robot_state]
# leased_fragment_topics: [/pddl/semantic_map_lease]
```

Do **not** also subscribe to the raw semantic fragment or a duplicate legacy
entity topic in that configuration. Each leased topic carries a schema-1
JSON envelope (`issued_ns`, `valid_until_ns`, and `fragment`) with an
absolute lifetime no longer than one second. The projector renews unchanged content after a 250 ms heartbeat interval,
checked on its existing 100 ms timer; changed content is sent immediately. Its deadline is also capped by the earliest active batch or
planning-context expiry. No geometry is retransmitted with the lease.
The receiver rejects expired, future, replayed, malformed and oversized
envelopes; a local monotonic deadline bounds retention even if ROS time
stalls. A backward clock jump invalidates that lease clock until restart.
The aggregator prunes before merging, serving the current problem and
synchronizing its existing Problem Expert connection; a 100 ms timer
also prunes when no producer messages arrive. An unchanged heartbeat only
renews the lease, without parsing the PDDL or re-merging the static map.
Static/unleased fragments
remain unchanged. The lease is liveness/freshness, not producer authentication
or a substitute for application-level goal admission.

The live ROS failure-injection contract kills the projector after a person
fact was admitted, checks that the aggregator removes it within the bounded
lease window, and replays the expired positive envelope to verify rejection.
It also verifies that the static map remains. Legacy source expiry is
tested separately; a raw producer crash still has the old behavior.
The lease does not cancel a plan already in execution, does not establish
an atomic snapshot-to-goal transaction, and does not guarantee a hard real-time
deadline if the aggregator or Problem Expert is unresponsive. PlanSys2
synchronization remains periodic. These are separate execution-layer gates.

The fault-injection fixture also passed with the actual PlanSys2 domain and
problem experts: the aggregator fact disappeared 0.888 s after SIGKILL, and
the synchronized Problem Expert no longer contained the person 1.291 s after
SIGKILL. The expired positive replay was rejected and the map stayed present.
This is one measured run, not a worst-case guarantee. Local Jazzy used the
previously documented PlanSys2 v4 constructor compatibility adjustment.
