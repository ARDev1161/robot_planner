"""Actual ROS 2 failure injection for a dynamic PDDL fragment (no robot motion)."""
import argparse
import json
import pathlib
import re
import subprocess
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser()
    for name in ("store", "projection", "aggregator", "output"):
        parser.add_argument("--" + name, type=pathlib.Path, required=True)
    parser.add_argument("--leased", action="store_true")
    parser.add_argument("--crash", action="store_true")
    parser.add_argument("--sync", action="store_true",
                        help="Also run actual PlanSys2 domain/problem experts")
    args = parser.parse_args()
    if args.sync and not (args.leased and args.crash):
        parser.error("--sync requires --leased --crash")
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    domain = out / "domain.pddl"
    domain.write_text("(define (domain office) (:requirements :typing) (:types person zone) "
                      "(:predicates (person_at ?p - person ?z - zone)))")
    cfg = out / "config.json"
    cfg.write_text(json.dumps({
        "classes": [{"source": "mock_vision", "kind": "person", "label": "person", "pddl_type": "person"}],
        "relations": [{"source": "mock_vision", "predicate": "located_in",
                       "pddl_predicate": "person_at", "single_target": True}],
        "min_confidence": .8}))
    rclpy.init()
    node = rclpy.create_node("semantic_lease_contract")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publishers = {name: node.create_publisher(String, name, qos) for name in
                  ("/semantic_map/batch", "/semantic_map/planning_context", "/pddl/map")}
    seen, leases = [], []
    subscriptions = [
        node.create_subscription(String, "/pddl/problem", lambda m: seen.append(m.data), qos),
        node.create_subscription(String, "/pddl/semantic_map_lease", lambda m: leases.append(m.data), qos)]
    cli = node.create_client(Trigger, "/pddl/get_problem")
    procs, logs = [], []
    fact = "(person_at person_1 zone_conf)"

    def stamp():
        return node.get_clock().now().nanoseconds

    def send(name, data):
        publishers[name].publish(String(data=data if isinstance(data, str) else json.dumps(data)))

    def call(client, request, timeout=3):
        assert client.wait_for_service(timeout_sec=timeout), "service unavailable"
        fut = client.call_async(request)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
        assert fut.done() and fut.result().success, "service failed"
        return fut.result()

    def query():
        return call(cli, Trigger.Request()).message

    def spawn(name, executable, *params):
        log = (out / (name + ".log")).open("w")
        logs.append(log)
        child = subprocess.Popen([str(executable.resolve()), "--ros-args",
                                  *sum((["-p", p] for p in params), [])],
                                 stdout=log, stderr=subprocess.STDOUT)
        procs.append(child)
        return child

    def start_expert(kind):
        from ament_index_python.packages import get_package_prefix
        from lifecycle_msgs.srv import ChangeState
        from lifecycle_msgs.msg import Transition
        package = "plansys2_" + kind + "_expert"
        exe = pathlib.Path(get_package_prefix(package)) / "lib" / package / (kind + "_expert_node")
        spawn(kind + "_expert", exe, f"model_file:={domain}")
        client = node.create_client(ChangeState, "/" + kind + "_expert/change_state")
        for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            request = ChangeState.Request()
            request.transition.id = transition
            call(client, request, timeout=6)

    try:
        expert_query = None
        if args.sync:
            from plansys2_msgs.srv import GetProblem
            start_expert("domain")
            start_expert("problem")
            expert_cli = node.create_client(GetProblem, "/problem_expert/get_problem")

            def expert_query():
                raw = call(expert_cli, GetProblem.Request()).problem
                return re.sub(r"\(\s+", "(", re.sub(r"\s+\)", ")", " ".join(raw.split())))

        spawn("store", args.store, "map_id:=test_office", "allowed_sources:=[mock_vision]")
        projection = spawn("projection", args.projection, f"config_file:={cfg}",
                           *(["lease_output_topic:=/pddl/semantic_map_lease"] if args.leased else []))
        topics = (["fragment_topics:=[/pddl/map]", "leased_fragment_topics:=[/pddl/semantic_map_lease]"]
                  if args.leased else ["fragment_topics:=[/pddl/map,/pddl/semantic_map]"])
        aggregator = spawn("aggregator", args.aggregator,
                           f"domain_file:={domain}", "type_map:=[zone:zone]",
                           "sync_problem_expert:=" + str(args.sync).lower(), *topics,
                           f"problem_output_file:={out / 'problem.pddl'}")
        epoch = {"id": "test_office", "revision": 1, "frame": "map"}
        sent = stamp()
        ttl = (10 if args.sync else 5) * 1_000_000_000
        ctx = {"schema": 1, "map": epoch, "stamp_ns": sent, "ttl_ns": ttl,
               "objects": [["zone_conf", "zone"]]}
        batch = {"schema": 1, "map": epoch, "source": "mock_vision", "sequence": 1,
                 "stamp_ns": sent, "ttl_ns": ttl, "provenance": "simulated",
                 "observations": [{"id": "person_1", "kind": "person", "label": "person",
                                   "confidence": .95, "geometry": {"type": "point", "position": [1, 0, 0]}}],
                 "relations": [{"subject": "person_1", "predicate": "located_in",
                                "target": "zone_conf", "confidence": .95}]}
        until = time.monotonic() + 4
        while time.monotonic() < until:
            send("/pddl/map", "(:objects zone_conf - zone) (:init)")
            send("/semantic_map/planning_context", ctx)
            send("/semantic_map/batch", batch)
            rclpy.spin_once(node, timeout_sec=.05)
            if seen and fact in seen[-1]:
                break
        else:
            raise RuntimeError("never saw admitted person")
        before = query()
        assert fact in before
        (out / "before.pddl").write_text(before)
        if expert_query:
            until = time.monotonic() + 4
            while time.monotonic() < until:
                eb = expert_query()
                if fact in eb:
                    break
                time.sleep(.1)
            else:
                raise RuntimeError("PlanSys2 expert did not synchronize admitted fact")
            (out / "expert-before.pddl").write_text(eb)

        retirement, expert_retirement, replay_rejected = None, None, None
        if args.crash:
            if args.leased:
                until = time.monotonic() + .5
                while time.monotonic() < until and not any(fact in x for x in leases):
                    rclpy.spin_once(node, timeout_sec=.05)
                positive = [x for x in leases if fact in x]
                assert positive, "no positive lease captured"
                captured = positive[-1]
                (out / "captured-lease.json").write_text(captured)
            projection.kill()
            projection.wait(timeout=5)
            killed_at = time.monotonic()
            if args.leased:
                until = killed_at + 1.4
                while time.monotonic() < until:
                    if fact not in query():
                        retirement = time.monotonic() - killed_at
                        break
                    time.sleep(.025)
                assert retirement is not None, "expired fact survived crash window"
                replay_pub = node.create_publisher(String, "/pddl/semantic_map_lease", qos)
                until = time.monotonic() + .4
                while time.monotonic() < until:
                    replay_pub.publish(String(data=captured))
                    rclpy.spin_once(node, timeout_sec=.05)
                replay_rejected = fact not in query()
                assert replay_rejected, "expired positive lease was resurrected"

        if expert_query:
            until = killed_at + 3.5
            while time.monotonic() < until:
                ep = expert_query()
                if "person_1" not in ep:
                    expert_retirement = time.monotonic() - killed_at
                    break
                time.sleep(.1)
            assert expert_retirement is not None and "zone_conf" in ep, "Problem Expert retained person or lost map"
            (out / "expert-after.pddl").write_text(ep)

        while stamp() < sent + ttl + 400_000_000:
            rclpy.spin_once(node, timeout_sec=.1)
        after = query()
        (out / "after.pddl").write_text(after)
        assert aggregator.poll() is None
        result = {"crashed": args.crash, "leased": args.leased, "sync": args.sync,
                  "crash_retirement_s": retirement, "expert_retirement_after_crash_s": expert_retirement,
                  "expired_replay_rejected": replay_rejected, "projector_exit": projection.poll(),
                  "ttl_s": ttl / 1e9, "age_s": (stamp() - sent) / 1e9,
                  "stale_person_still_in_aggregator_service": fact in after,
                  "map_retained": "zone_conf - zone" in after,
                  "scope": "actual Jazzy ROS2 nodes and aggregator, no motion, simulated perception"}
        print(json.dumps(result, indent=2), flush=True)
        (out / "result.json").write_text(json.dumps(result, indent=2))
        assert result["map_retained"]
        assert result["stale_person_still_in_aggregator_service"] == (args.crash and not args.leased)
    finally:
        for child in reversed(procs):
            if child.poll() is None:
                child.terminate()
        for child in procs:
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        for log in logs:
            log.close()
        subscriptions.clear()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
