# Semantic Map: observation container and planning boundary

The semantic map is a container, not a perception or inference engine.
Camera, lidar, audio, human-input and other producer nodes own their
classifiers, transforms, tracking and fusion. Subjects (people, robots),
objects, sound-source observations and other spatial evidence may coexist.
Unknown classes are legitimate observations, not inferred affordances.

## Decisions

- A generic C++17 library, no ROS, machine-learning, planner or device
  dependency. A ROS transport adapter can be replaced independently.
- Source-owned complete observation batches replace only that source;
  sequence and observation time establish ordering. Map identity, revision
  and frame must match; advancing the map epoch invalidates old batches.
  Explicit validity interval and confidence accompany every batch/entry.
  Snapshot readers own immutable shared references, not mutable pointers.
- Point, bounded region (axis-aligned 3D box), and point cloud; optional
  position covariance. Source ID, entity ID, arbitrary class label and
  explicitly reported relations are preserved. No implicit association or
  conflict resolution across sources. IDs used for planning require an
  upstream persistent identity.
- The separate PDDL bridge consumes fresh, revision-matched evidence,
  applies configured class-to-type and relation-to-predicate mappings,
  and leaves the existing aggregator in charge of domain validation.
  A pose alone does not establish a room, support, grasp target or a
  person's seat. The corresponding producer must assert that relation.
- A ROS clock reset needs an explicitly new epoch/session; stale messages,
  expired observations and out-of-order batches fail closed. No safety
  capability or authority can be inferred merely from a label.

## Alternatives

A PDDL-only database loses spatial uncertainty and cannot serve audio
or perception consumers. A world-model engine that also classifies and
fuses observations couples independent components and contradicts the
requested container role. Choose the independent typed container plus
separate transport and projection, initially inside robot_planner.

## Validation

Native tests verify transactional replacement, expired and replayed
batches, map revision mismatch, geometry and covariance validation,
duplicate IDs, source isolation and immutable snapshots. The next layer
must prove typed facts via the existing aggregator and real planner,
using explicitly simulated observations with changed recipient counts
and seating. A symbolic planning test is not evidence of physical
manipulation or navigation.
