# Context-bound translation view
The executable domain and object inventory remain authoritative. A request-specific
translation-only copy may expose configured unary virtual goal predicates and an
explicit set of admitted virtual context identifiers. It must not add executable
actions or alter the executable domain. The caller owns request admission,
freshness and virtual-goal lowering; this first component does not publish goals.
Unknown/colliding symbols are errors. With no admitted context the grammar cannot
produce virtual goals. Strict validation rejects conflicting atoms rather than
silently retaining just the last one. Existing ordinary translator behavior is
unchanged.

The new C++ `TranslationView` constructor path in `Translator` retains the
existing prompt format and typed grammar. Its isolated virtual type cannot match
even an executable parameter of type `object`; learned aliases for these
request-bound identifiers cannot persist. The trusted caller can supply a
request-bound identifier without requiring it to be spelled in the utterance,
but cannot add another virtual identifier to the translator while processing
that request. A real context adapter must check recipient scope independently
of model output, snapshot revision and expiry, lower the result, and then verify
against the executable domain. Only ordinary executable goals may reach the
gateway. Do not enable the view in the existing NL node before that adapter
exists. For ordinary callers the original constructor and conflict behavior are
unchanged. A separate scope/cardinality/intent gate, final current-problem
validation and model/token budget remain integration requirements.

Verification (2027-01-01): native C++17 test suite compiled directly from
the production NL, merge and zone sources with GoogleTest; 26/26 passed
including the two new view/translator tests. Existing talk.cpp precedence
warning unchanged. Model generation in these unit tests is explicitly scripted;
this checks the runtime contract, not model accuracy or physical execution.

The semantic transport now exposes `admit_group_request`. An independent
request resolver supplies the chosen real group ID and optional explicit
recipient count. It rejects missing membership and count conflicts (including
zero); only the chosen group's roster is bound to the local alias. The
existing post-inference freshness gate continues to reject changed relevant
source versions/map epochs. Other groups in the same snapshot remain outside
the request. This is a typed admission step, not a language/group resolver.
All six standalone native semantic/grammar contracts passed.

Unary virtual goals may alternatively use a known executable type (e.g.
individual recipients), without adding an executable predicate. The
request-bound view can carry an already-resolved speaker and group roster;
the translator renders their checked IDs using its exact model labels.
An absent or duplicate member, non-admitted group, unknown type, or
unsafe grammar label is rejected or falls back to the original safe ID.
The translated response is a candidate only: being a known speaker/group
does not prove that the command actually addresses it. Scope admission
after inference remains mandatory. 27/27 native NL/merge/zone tests passed
after these additions.

The offline `nl_prompt` exporter accepts optional `translation_context`
with `type`, `goals` (predicate/description/optional parameter_type),
`roster` and `speaker`. It emits the exact inference prompt and grammar
from the production Translator; this is for training/evaluation only.
It preserves the first translation prompt even when a later clarification
call happens. The ordinary no-context output format is unchanged.

Process-level test passed 6/6: exact group prompt/grammar, invalid roster,
absent group, individual request with no group, original navigation path,
and original first-pass prompt for an unknown multi-location utterance.

Capability-aware goal exposure: deployment supplies a configurable list of
goal predicates, each with grounded positive required facts. Rules for
the same predicate are alternatives. Unlisted goals and rules with missing
facts are not exposed; a non-achievable configured predicate is a
configuration error. This filters only the translation view (not the
executable model). The offline exporter accepts `goal_exposure` and
`positive_facts` in its `translation_context`. The caller must source
these from the current authoritative snapshot and recheck before execution.

Recorded G1 office aggregates: full vocabulary 48/47 objects and
613/603 tokens (5/4 recipients) offered `ran_to` even without can_run;
the applied profile removes that predicate and reduces the exact Qwen
prompt to 495/485 tokens. Selected goals are navigation, placement and
individual/group cup delivery, with walk and measured hand capability
facts required. No actual new inference or execution asserted.

Scoped service admission now supports either a separately resolved group or
individual. `admit_service_group` binds the selected group, local alias and
optional explicit count. `admit_service_individual` requires an independently
resolved identifier qualified by the configured observation classes; it binds
the relevant identity sources, not unrelated group updates. These bindings are
created from trusted snapshots in the consumer, never supplied by the LLM.
`lower_service_goal` rechecks source versions, epoch and expiry, requires one
configured unary service and the exact resolved target/scope, and expands a
group into individual facts. It refuses a well-typed individual answer for a
group request, a different known individual, a mixed conjunction and an
ambiguous service mapping. The selected service type is still the model's
responsibility. Returned individual service predicates may remain virtual:
concrete world grounding and execution-domain validation are mandatory. Native
C++ group test exercised these cases and retained the earlier group tests;
no live model use or execution is implied.

### Scoped service orchestration and live snapshot read

The optional semantic service translation library uses the real Translator, a
caller-provided authoritative PDDL/semantic world, and a mandatory refresh
callback for every positive candidate. It validates the admitted scope and
source leases before running the model, filters the vocabulary by live
capability facts, and revalidates the candidate against refreshed types,
capabilities, epoch and source versions after generation. Invalid results
clear the candidate goal field; the raw output may remain for audit. A
successful `recipient_goal` is still an intermediate representation: no
executable publication or automatic perception is performed here. This route
accepts one unary service and refuses mixed service requests rather than
silently executing a subset. The legacy NL node is unchanged. Native test:
22 checks with a controlled generator, including recipient type removal,
capability loss, expired/changed leases, failed refresh, NONE, and stale
initial state. These are not model accuracy results.

The semantic map also exposes `/semantic_map/get_planning_snapshot`
(std_srvs/Trigger), returning a compact snapshot generated from the store at
service time rather than a cached topic message. Empty valid maps are
successful; clock/session failures fail closed and invalidate the topics.
A real ROS2 loopback test passed with advancing timestamps, compact current
observation and automatic expiry. No new physical service run is implied.


An optional one-shot `semantic_service_probe PROFILE.json REQUEST.json` now
reads the actual map snapshot service and PDDL Aggregator domain/problem
services before inference, and repeats the read after a positive candidate.
Each aggregate read is bracketed by two compact snapshot service responses;
a changed map epoch or relevant source version rejects the read. The request
must come from the independent resolver and contains the map epoch, scoped
target, expected count (optional), issued time and exact source versions;
the probe reconstructs and compares the binding rather than accepting a
model-generated roster. It uses the existing guarded llama-server HTTP client
with explicit context capacity and produces only a JSON intermediate result
plus the actual domain/problem used. It has no goal publisher.

Ten live ROS2 cases with real map, projector, aggregator, Translator and curl
passed: five recipients, four recipients, individual, wrong scope, count
conflict, membership changing during generation, stale old resolution,
same-count stale source revision, capability revoked during generation and
no capability before generation. Generation itself was a controlled HTTP
fixture, not Qwen inference. The current physical executor still requires
concrete grounding and final admission before a goal can be submitted.


### Atomic aggregate provenance (semantic projection)

An earlier live regression demonstrated the gap between a fresh map snapshot
and the asynchronously projected PDDL aggregate: the resolver had vision
sequence 2 (a person moved), while the aggregator still had sequence 1
facts. The old probe produced a positive intermediate goal using the old
location. Merely reading the current map before and after reading PDDL did
not prove that the PDDL came from that map.

The optional projector parameter `versioned_lease: true` adds schema-2
provenance to its existing leased fragment stream. Schema 1 remains the
default and is still accepted. Schema 2 declares map epoch, context lease,
configured projection sources (including absent sources) and their current
ordered source versions. The aggregator associates provenance with exactly
the accepted fragment, updates it even on an unchanged-PDDL heartbeat
without re-merging the map, and removes it on expiry. Its new
`/pddl/get_world` Trigger returns domain, problem and active projection
metadata atomically in one callback.

The strict service probe profile specifies `required_projection_topic`
and `required_projection_sources`. The two map snapshots bracketing the
atomic aggregate must match both the declared projection versions and
the independent resolver context. Required sources must be actively
represented. Missing, expired or older projection metadata refuses
inference or subsequent lowering, including changed inventory sources
that are not recipient-identity sources. Legacy profiles are unchanged.
The one-shot probe still never publishes to the goal gateway.

The test deliberately stopped the projection process while a person moved:
old unversioned route returned a positive goal; the versioned route
refused with the source-version mismatch. It recovered after projection
resumed; even unchanged PDDL at a new vision revision has refreshed
provenance. A separate inventory update during inference is rejected.
15 live cases pass with real ROS nodes and controlled HTTP generation,
as do the original fragment lease tests and genuine PlanSys2
problem-expert crash-retirement test. Stable identity/semantic-equivalence
refresh across continuously changing perception revisions remains a
separate policy decision; current admission is deliberately conservative.

### Optional equivalent refresh for continuously updated perception

The strict exact-version policy remains the default. Continuous perception
may advance source versions even when the symbolic situation is unchanged.
For a deployment whose identity tracker guarantees that entity/group IDs
are stable and never reused within a map epoch, an explicitly enabled
`equivalent_refresh` profile may use a fresh equivalent binding:

```json
{"equivalent_refresh":{"stable_identity_within_epoch":true,"max_elapsed_ns":10000000000}}
```

This requires versioned aggregate provenance. Before inference, a stale
resolver version can be refreshed only when the independently supplied
`resolved_recipients` roster exactly matches the currently re-resolved
original group/individual, map epoch and active source set, and source
versions advance monotonically. The command age is bounded from resolver
issue to final admission. No roster is accepted from model output.

After inference, if the original recipient version binding is no longer
current, the candidate may be re-bound only after fresh authoritative
projection, exact unchanged domain text, identical typed object and
positive fact sets (order independent), the same original physical group
or individual and exact roster, identical relevant source set and
monotonic source versions. The new admitted binding and expiry are
returned, never the old expired lease. A real change in location, inventory,
capability, roster, map epoch or a source rollback cannot be treated as
equivalence. This policy relies on the stated upstream stable-ID contract;
do not turn it on for a tracker that recycles IDs or silently changes
identity, and never bypass the final execution-world check.

Native tests now cover 38 controlled-generator checks. 21 live ROS cases
pass, including a resolver version refreshed before generation, refusal
when its original roster is missing or different, fresh equivalent
vision update while generation is outstanding, and refusal when location
or group members actually change. All strict/default cases still pass.
HTTP responses remain controlled test data, not trained model results.
