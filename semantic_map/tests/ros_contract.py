"""Live ROS2 transport/aggregator contract, no perception or robot motion."""
import argparse, json, pathlib, subprocess, time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String

def main():
    p=argparse.ArgumentParser()
    for k in ("store","projection","aggregator","output"):
        p.add_argument("--"+k,type=pathlib.Path,required=True)
    p.add_argument("--group-probe",type=pathlib.Path)
    p.add_argument("--legacy-projector",action="store_true")
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    epoch={"id":"test_office","revision":1,"frame":"map"}
    domain="(define (domain office) (:requirements :typing) (:types person zone surface) (:predicates (person_at ?p - person ?z - zone) (recipient_surface ?p - person ?s - surface)))"
    d=a.output/"domain.pddl";d.write_text(domain)
    classes=[{"source":"mock_vision","kind":"person","label":"person","pddl_type":"person"},{"source":"mock_audio","kind":"sound_source","label":"speech","pddl_type":"person"},{"source":"mock_tracker","kind":"person","label":"person","pddl_type":"person"}]
    relations=[{"source":"mock_vision","predicate":"located_in","pddl_predicate":"person_at","single_target":True},
               {"source":"mock_vision","predicate":"assigned_surface","pddl_predicate":"recipient_surface","single_target":True},{"source":"mock_tracker","predicate":"located_in","pddl_predicate":"person_at","single_target":True}]
    config=a.output/"projection.json";config.write_text(json.dumps({"classes":classes,"relations":relations,"min_confidence":.8}))
    static=[["zone_conf","zone"]]+[[f"seat_{i}","surface"] for i in range(1,6)]+[["seat_alt","surface"]]
    fragment="(:objects "+" ".join(f"{n} - {t}" for n,t in static)+") (:init)"
    rclpy.init();node=rclpy.create_node("semantic_map_contract")
    q=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs={name:node.create_publisher(String,name,q) for name in ("/semantic_map/batch","/semantic_map/epoch","/semantic_map/planning_context","/pddl/map")}
    seen=[]; snapshots=[]; planning_snapshots=[]; sub=node.create_subscription(String,"/pddl/problem",lambda m:seen.append(m.data),q)
    sub2=node.create_subscription(String,"/semantic_map/snapshot",lambda m:snapshots.append(json.loads(m.data)),q)
    sub3=node.create_subscription(String,"/semantic_map/planning_snapshot",lambda m:planning_snapshots.append(json.loads(m.data)),q)
    params=lambda *args:["--ros-args",*sum((["-p",v] for v in args),[])]
    commands=[
        [str(a.store.resolve()),*params("map_id:=test_office","allowed_sources:=[mock_vision,mock_dialogue,mock_audio,mock_tracker]")],
        [str(a.projection.resolve()),*params(f"config_file:={config.resolve()}",*([ "snapshot_topic:=/semantic_map/snapshot"] if a.legacy_projector else []))],
        [str(a.aggregator.resolve()),*params(f"domain_file:={d.resolve()}","type_map:=[zone:zone]",
                "sync_problem_expert:=false","fragment_topics:=[/pddl/map,/pddl/semantic_map]",f"problem_output_file:={a.output.resolve()/'problem.pddl'}")]]
    procs=[];logs=[]
    def send(topic,data):pubs[topic].publish(String(data=data if isinstance(data,str) else json.dumps(data)))
    def now():return node.get_clock().now().nanoseconds
    def context():return {"schema":1,"map":epoch,"stamp_ns":now(),"ttl_ns":30_000_000_000,"objects":static}
    def batch(n,seq,ttl=10_000_000_000,move=False):
        obs=[];rels=[]
        for i in range(1,n+1):
            id=f"person_{i}"
            obs.append({"id":id,"kind":"person","label":"person","confidence":.95,
                        "geometry":{"type":"point","position":[i,0,0]}})
            rels.extend([{"subject":id,"predicate":"located_in","target":"zone_conf","confidence":.95},
                         {"subject":id,"predicate":"assigned_surface","target":"seat_alt" if move and i==4 else f"seat_{i}","confidence":.95}])
        return {"schema":1,"map":epoch.copy(),"source":"mock_vision","provenance":"simulated","sequence":seq,"stamp_ns":now(),"ttl_ns":ttl,"observations":obs,"relations":rels}
    def dialogue(n,seq,ttl=10_000_000_000):
        return {"schema":1,"map":epoch.copy(),"source":"mock_dialogue","provenance":"simulated",
                "sequence":seq,"stamp_ns":now(),"ttl_ns":ttl,
                "observations":[{"id":"request_group","kind":"other","label":"conversation_group","confidence":.95,
                    "geometry":{"type":"point","position":[0,0,0]}}],
                "relations":[{"subject":"request_group","predicate":"has_member","target":f"person_{i}","confidence":.95}
                    for i in range(1,n+1)]}
    def check_group(n,seq):
        if not a.group_probe:return
        b=dialogue(n,seq)
        end=time.monotonic()+4
        while time.monotonic()<end:
            send("/semantic_map/batch",b);rclpy.spin_once(node,timeout_sec=.05)
            if not snapshots:continue
            snap=snapshots[-1]
            versions={r["source"]:r["sequence"] for r in snap["batches"]}
            if versions.get("mock_dialogue")==seq and versions.get("mock_vision")==seq:
                p=a.output/f"group-{n}-snapshot.json";p.write_text(json.dumps(snap,indent=2))
                goal=subprocess.check_output([str(a.group_probe.resolve()),str(p),"(and (tea_served_group request_group))"],text=True).strip()
                assert goal=="(and "+" ".join(f"(tea_served person_{i})" for i in range(1,n+1))+")",goal
                (a.output/f"group-{n}-goal.pddl").write_text(goal+"\n")
                return
        raise RuntimeError("group observation snapshot unavailable")
    def wait(test,timeout=12, republish=None):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            for child in procs:
                if child.poll() is not None:raise RuntimeError(f"child exited {child.args[0]}")
            if republish:republish()
            rclpy.spin_once(node,timeout_sec=.1)
            if seen and test(seen[-1]):return seen[-1]
        raise RuntimeError("contract timeout; last problem: "+str(seen[-1:] ))
    try:
        for i,cmd in enumerate(commands):
            log=(a.output/f"node-{i}.log").open("w");logs.append(log)
            procs.append(subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT))
        send("/pddl/map",fragment)
        send("/semantic_map/planning_context",context())
        b=batch(5,1,ttl=15_000_000_000)
        r=wait(lambda s:"(recipient_surface person_5 seat_5)" in s,republish=lambda:send("/semantic_map/batch",b))
        (a.output/"five.pddl").write_text(r)
        (a.output/"five-observations.json").write_text(json.dumps(b,indent=2))
        assert "(person_at person_1 zone_conf)" in r
        check_group(5,1)
        # Audio may report uncertainty independently without asserting a person
        # identity, location, or recipient fact. Preserve weights and bearings.
        audio={"schema":2,"map":epoch.copy(),"source":"mock_audio","provenance":"simulated",
               "sequence":1,"stamp_ns":now(),"ttl_ns":15_000_000_000,
               "observations":[
                   {"id":"sound_hypothesis","kind":"sound_source","label":"speech","confidence":.8,
                    "geometry":{"type":"weighted_cloud","weight_semantics":"probability_mass",
                                "points":[{"position":[1,2,3],"weight":.25},{"position":[3,2,1],"weight":.75}]}},
                   {"id":"direction","kind":"sound_source","label":"speech","confidence":.9,
                    "geometry":{"type":"bearing","azimuth_rad":.4,"elevation_rad":-.2,"angular_stddev_rad":.08}}],
               "relations":[]}
        end=time.monotonic()+4; audio_checked=False
        while time.monotonic()<end:
            send("/semantic_map/batch",audio);rclpy.spin_once(node,timeout_sec=.05)
            if not snapshots:continue
            snap=snapshots[-1]
            matches=[v for v in snap["batches"] if v["source"]=="mock_audio"]
            if not matches:continue
            assert snap["schema"]==2 and matches[0]["schema"]==2
            by_id={v["id"]:v["geometry"] for v in matches[0]["observations"]}
            assert by_id["sound_hypothesis"]["points"][1]["weight"]==.75
            assert by_id["direction"]["angular_stddev_rad"]==.08
            (a.output/"audio-snapshot.json").write_text(json.dumps(snap,indent=2))
            audio_checked=True;break
        assert audio_checked
        assert "sound_hypothesis" not in seen[-1] and "direction" not in seen[-1]
        b2=batch(4,2,move=True,ttl=3_000_000_000)
        r=wait(lambda s:"(recipient_surface person_4 seat_alt)" in s and "person_5" not in s,republish=lambda:send("/semantic_map/batch",b2))
        assert "sound_hypothesis" not in r and "direction" not in r
        (a.output/"four.pddl").write_text(r)
        (a.output/"four-observations.json").write_text(json.dumps(b2,indent=2))
        check_group(4,2)
        # A stale sequence cannot resurrect an older fifth recipient.
        send("/semantic_map/batch",b);end=time.monotonic()+.5
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
        assert "person_5" not in seen[-1]
        r=wait(lambda s:"person_1" not in s and "zone_conf - zone" in s)
        (a.output/"expired.pddl").write_text(r)
        epoch["revision"]=2
        send("/semantic_map/epoch",{"schema":1,"map":epoch})
        send("/semantic_map/planning_context",context())
        b3=batch(5,1);b3["map"]["revision"]=1
        send("/semantic_map/batch",b3);end=time.monotonic()+.5
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.1)
        assert "person_5" not in seen[-1]
        b4=batch(1,1)
        wait(lambda s:"(person_at person_1 zone_conf)" in s,republish=lambda:send("/semantic_map/batch",b4))
        # Even a still-valid observation must not survive expired map context.
        c=context();c["ttl_ns"]=1_000_000_000
        send("/semantic_map/planning_context",c)
        wait(lambda s:"person_1" not in s and "zone_conf - zone" in s)
        send("/semantic_map/planning_context",context())
        wait(lambda s:"(person_at person_1 zone_conf)" in s)
        # A reported observation ID is not automatically a person ID.
        # The pose producer explicitly associates one stable person while
        # the polygon is anonymous and the unknown position remains unknown.
        shape_batch={"schema":2,"map":epoch.copy(),"source":"mock_tracker","sequence":1,"stamp_ns":now(),"ttl_ns":10_000_000_000,
            "provenance":"simulated","observations":[
                {"id":"track_42","entity_id":"person_extra","kind":"person","label":"person","confidence":.95,
                 "geometry":{"type":"pose","position":[1,2,0],"quaternion_wxyz":[1,0,0,0],"covariance":[0]*36}},
                {"id":"anonymous_region","kind":"person","label":"person","confidence":.95,
                 "geometry":{"type":"polygon","vertices":[[0,0,0],[1,0,0],[1,1,0]]}},
                {"id":"unknown_observation","entity_id":"object_7","kind":"object","label":"unknown","confidence":.8,"geometry":{"type":"unknown"}}],
            "relations":[{"subject":"person_extra","predicate":"located_in","target":"zone_conf","confidence":.95},
                         {"subject":"anonymous_region","predicate":"located_in","target":"zone_conf","confidence":.95}]}
        r=wait(lambda s:"(person_at person_extra zone_conf)" in s,republish=lambda:send("/semantic_map/batch",shape_batch))
        assert "track_42" not in r and "anonymous_region" not in r and "unknown_observation" not in r
        end=time.monotonic()+3; geometry_checked=False
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.05)
            matches=[v for v in snapshots[-1]["batches"] if v["source"]=="mock_tracker"] if snapshots else []
            if not matches:continue
            by_id={v["id"]:v for v in matches[0]["observations"]}
            assert by_id["track_42"]["entity_id"]=="person_extra"
            assert by_id["track_42"]["geometry"]["quaternion_wxyz"]==[1,0,0,0]
            assert len(by_id["anonymous_region"]["geometry"]["vertices"])==3
            assert by_id["unknown_observation"]["geometry"]["type"]=="unknown"
            (a.output/"spatial-snapshot.json").write_text(json.dumps(snapshots[-1],indent=2))
            (a.output/"spatial.pddl").write_text(r)
            geometry_checked=True;break
        assert geometry_checked
        end=time.monotonic()+3;compact_checked=False
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.05)
            if not planning_snapshots:continue
            snap=planning_snapshots[-1]
            batch=[v for v in snap["batches"] if v["source"]=="mock_tracker"]
            if not batch:continue
            assert all(o["geometry"]=={"type":"unknown"} for b in snap["batches"] for o in b["observations"])
            by_id={v["id"]:v for v in batch[0]["observations"]}
            assert by_id["track_42"]["entity_id"]=="person_extra"
            assert "entity_id" not in by_id["anonymous_region"] or by_id["anonymous_region"]["entity_id"] is None
            (a.output/"planning-snapshot.json").write_text(json.dumps(snap,indent=2))
            compact_checked=True;break
        assert compact_checked
        (a.output/"result.json").write_text(json.dumps({"legacy_projector":a.legacy_projector,"compact_planning_view_checked":compact_checked,"explicit_identity_and_geometry":geometry_checked,"weighted_audio_roundtrip":audio_checked,"context_expiry_removed":True,"group_context_checked":bool(a.group_probe),"scope":"live ROS2, actual aggregator, mocked perception; no physical motion","five":5,"four":4,"seat_changed":True,"expired_removed":True,"old_revision_rejected":True,"new_revision_accepted":True},indent=2))
        print("LIVE SEMANTIC MAP ROS CONTRACT PASSED",flush=True)
    finally:
        for child in reversed(procs):child.terminate()
        for child in procs:
            try:child.wait(timeout=5)
            except subprocess.TimeoutExpired:child.kill();child.wait()
        for log in logs:log.close()
        node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
