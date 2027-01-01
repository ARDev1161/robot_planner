"""Live ROS store/projector/aggregator and real C++ Translator + HTTP fixture.
No trained LLM, no people recognition, no execution-topic publication.
"""
import argparse
import http.server
import json
import pathlib
import subprocess
import signal
import threading
import time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

class ReplyFixture(http.server.BaseHTTPRequestHandler):
    def do_POST(self):
        body=json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        self.server.calls.append((self.path,body))
        if self.path.endswith("/input_tokens"):
            result={"input_tokens":500}
        else:
            self.server.requested.set()
            if not self.server.release.wait(10):
                result={"error":"fixture timeout"}
            else:
                result={"choices":[{"finish_reason":"stop","message":{"content":self.server.output}}],
                        "usage":{"completion_tokens":15}}
        self.send_response(200);self.send_header("Content-Type","application/json")
        self.end_headers();self.wfile.write(json.dumps(result).encode())
    def log_message(self,*args):pass

def main():
    p=argparse.ArgumentParser()
    for key in ("store","projection","aggregator","probe","output"):
        p.add_argument("--"+key,type=pathlib.Path,required=True)
    p.add_argument("--legacy-red",action="store_true",help="negative demonstration with old unversioned nodes")
    a=p.parse_args();out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
    d=out/"domain.pddl"
    d.write_text("""(define (domain office) (:requirements :typing)
      (:types person robot zone item)
      (:predicates (person_at ?p - person ?z - zone) (can_carry ?r - robot)
        (can_brew ?r - robot) (at ?r - robot ?z - zone) (item_at ?i - item ?z - zone)))""")
    classes=[dict(source="vision",kind="person",label="person",pddl_type="person"),
      dict(source="inventory",kind="object",label="cup",pddl_type="item")]
    (out/"projection.json").write_text(json.dumps(dict(classes=classes,relations=[
        dict(source="vision",predicate="located_in",pddl_predicate="person_at",single_target=True),
        dict(source="inventory",predicate="located_in",pddl_predicate="item_at",single_target=True)],min_confidence=.8)))
    epoch=dict(id="office",revision=1,frame="map")
    rclpy.init();node=rclpy.create_node("live_scoped_service_fixture")
    q=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    bq=QoSProfile(depth=16,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs={t:node.create_publisher(String,t,bq if t.endswith("/batch") else q) for t in
          ("/semantic_map/batch","/semantic_map/planning_context","/pddl/map","/pddl/capabilities")}
    cli={k:node.create_client(Trigger,k) for k in ("/semantic_map/get_planning_snapshot","/pddl/get_problem")+(() if a.legacy_red else ("/pddl/get_world",))}
    goals=[];goal_sub=node.create_subscription(String,"/robot_planner/goal",lambda m:goals.append(m.data),10)
    def send(t,v):pubs[t].publish(String(data=v if isinstance(v,str) else json.dumps(v)))
    def now():return node.get_clock().now().nanoseconds
    def read(t):
        f=cli[t].call_async(Trigger.Request());rclpy.spin_until_future_complete(node,f,timeout_sec=2)
        assert f.done() and f.result().success,(t,"service unavailable")
        return f.result().message
    def snapshot():return json.loads(read("/semantic_map/get_planning_snapshot"))
    def batch(source,seq,members):
        stamp=now()
        if source=="vision":
            obs=[dict(id=x,kind="person",label="person",confidence=.95,
              geometry=dict(type="point",position=[i,0,0])) for i,x in enumerate(members)]
            rel=[dict(subject=x,predicate="located_in",target="conference",confidence=.95) for x in members]
        else:
            obs=[dict(id="audience",kind="other",label="conversation_group",confidence=.95,
                geometry=dict(type="point",position=[0,0,0]))]
            rel=[dict(subject="audience",predicate="has_member",target=x,confidence=.95) for x in members]
        return dict(schema=1,map=epoch,source=source,sequence=seq,stamp_ns=stamp,ttl_ns=30_000_000_000,
                    provenance="simulated",observations=obs,relations=rel)
    def inventory(seq,zone):
        return dict(schema=1,map=epoch,source="inventory",sequence=seq,stamp_ns=now(),ttl_ns=30_000_000_000,
          provenance="simulated",observations=[dict(id="cup_1",kind="object",label="cup",
          confidence=.95,geometry=dict(type="point",position=[0,0,0]))],
          relations=[dict(subject="cup_1",predicate="located_in",target=zone,confidence=.95)])
    def wait_snapshot(source,seq):
        end=time.monotonic()+5
        while time.monotonic()<end:
            snap=snapshot()
            if any(b["source"]==source and b["sequence"]==seq for b in snap["batches"]):return snap
            time.sleep(.02)
        raise RuntimeError("snapshot not updated")
    def wait_problem(test):
        end=time.monotonic()+5
        while time.monotonic()<end:
            s=read("/pddl/get_problem")
            if test(s):return s
            time.sleep(.02)
        raise RuntimeError("aggregate not updated")
    def wait_projection(seq,source="vision"):
        if a.legacy_red:return
        end=time.monotonic()+5
        while time.monotonic()<end:
            world=json.loads(read("/pddl/get_world"))
            metadata=world["projection_bindings"].get("/pddl/semantic_map_lease")
            if metadata and any(v[0]==source and v[1]==seq for v in metadata["projection"]["source_versions"]):
                return world
            time.sleep(.02)
        raise RuntimeError("versioned aggregate not updated")
    def resolution(snap,scope,member,count=None):
        relevant={"vision","dialogue"} if scope=="group" else {"vision"}
        request=dict(schema=1,text="Bring us cups" if scope=="group" else "Bring me a cup",
            scope=scope,target=member,speaker="person_1",map=snap["map"],
            source_versions=sorted([[b["source"],b["sequence"],b["stamp_ns"],b["ttl_ns"]]
                for b in snap["batches"] if b["source"] in relevant]),issued_ns=now())
        if scope=="group":request.update(alias="request_group",expected_members=count)
        return request
    def params(*vals):return ["--ros-args",*sum((["-p",v] for v in vals),[])]
    commands=[
        [str(a.store.resolve()),*params("map_id:=office","allowed_sources:=[vision,dialogue,inventory]")],
        [str(a.projection.resolve()),*params(f"config_file:={out/'projection.json'}",*(() if a.legacy_red else ("lease_output_topic:=/pddl/semantic_map_lease","versioned_lease:=true")))],
        [str(a.aggregator.resolve()),*params(f"domain_file:={d}","type_map:=[zone:zone]",
            "sync_problem_expert:=false",*(("fragment_topics:=[/pddl/map,/pddl/capabilities,/pddl/semantic_map]",) if a.legacy_red else ("fragment_topics:=[/pddl/map,/pddl/capabilities]","leased_fragment_topics:=[/pddl/semantic_map_lease]")))]]
    processes=[];logs=[]
    with http.server.ThreadingHTTPServer(("127.0.0.1",0),ReplyFixture) as server:
        server.calls=[];server.requested=threading.Event();server.release=threading.Event()
        th=threading.Thread(target=server.serve_forever,daemon=True);th.start()
        policy=dict(group=dict(source="dialogue",label="conversation_group",membership_predicate="has_member",
                member_classes=[classes[0]],min_confidence=.8),
            translation=dict(context_type="person_group",recipient_type="person",services=[
                dict(group_predicate="cup_delivered_group",individual_predicate="cup_delivered",
                     group_description="Deliver empty cups to group",individual_description="Deliver empty cup"),
                dict(group_predicate="tea_served_group",individual_predicate="tea_served",
                     group_description="Serve tea to group",individual_description="Serve tea")],
                goal_exposure=[dict(predicate=g,required_facts=[["can_carry","robot"]]+
                    ([["can_brew","robot"]] if g.startswith("tea") else []))
                    for g in ("cup_delivered_group","cup_delivered","tea_served_group","tea_served")]),
            required_projection_topic="/pddl/semantic_map_lease",required_projection_sources=["vision","inventory"],llm=dict(url=f"http://127.0.0.1:{server.server_port}",context_tokens=2048,timeout=12,qwen_no_think=True,
                     extra={"chat_template_kwargs":{"enable_thinking":False}}),language="en")
        (out/"policy.json").write_text(json.dumps(policy))
        cases=[]
        def run(name,req,output,expected,mutation=None,expect_inference=True):
            server.calls.clear();server.requested.clear();server.release.clear();server.output=output
            if not expect_inference:server.release.set()
            (out/f"{name}-request.json").write_text(json.dumps(req))
            log=(out/f"{name}.stderr").open("w")
            child=subprocess.Popen([str(a.probe.resolve()),str(out/"policy.json"),
                str(out/f"{name}-request.json")],stdout=subprocess.PIPE,stderr=log,text=True)
            try:
                if expect_inference:
                    assert server.requested.wait(15),name+" did not reach real HTTP client"
                    if mutation:mutation()
                    server.release.set()
                raw=child.communicate(timeout=20)[0]
                result=json.loads(raw);(out/f"{name}-outcome.json").write_text(json.dumps(result,indent=2))
                assert result.get("recipient_goal")==expected,(name,result)
                assert not result.get("executable",False)
                if expect_inference:
                    assert len(server.calls)==2 and server.calls[0][1]==server.calls[1][1]
                    assert "tea_served_group" not in server.calls[1][1]["grammar"]
                    assert server.calls[1][1]["messages"][-1]["content"].endswith(" /no_think")
                else:assert not server.calls,name+" unexpectedly inferred"
                assert not goals
                cases.append(name)
            finally:
                server.release.set()
                if child.poll() is None:child.kill();child.wait()
                log.close()
        try:
            for i,cmd in enumerate(commands):
                log=(out/f"ros-{i}.log").open("w");logs.append(log)
                processes.append(subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT))
            for c in cli.values():assert c.wait_for_service(timeout_sec=10)
            send("/pddl/map","(:objects conference kitchen - zone robot - robot) (:init (at robot conference))")
            send("/pddl/capabilities","(:objects) (:init (can_carry robot))")
            send("/semantic_map/planning_context",dict(schema=1,map=epoch,stamp_ns=now(),ttl_ns=60_000_000_000,
                objects=[["conference","zone"],["kitchen","zone"],["robot","robot"]]))
            persons=[f"person_{i}" for i in range(1,6)]
            v=batch("vision",1,persons+["outsider"]);g=batch("dialogue",1,persons)
            send("/semantic_map/batch",v);send("/semantic_map/batch",g);send("/semantic_map/batch",inventory(1,"kitchen"))
            snap=wait_snapshot("dialogue",1);wait_snapshot("vision",1)
            wait_problem(lambda x:"(person_at outsider conference)" in x and "(can_carry robot)" in x)
            wait_snapshot("inventory",1);wait_projection(1);wait_projection(1,"inventory")
            gp=resolution(snapshot(),"group","audience",5)
            expected="(and "+" ".join("(cup_delivered "+x+")" for x in persons)+")"
            run("five",gp,"(and (cup_delivered_group request_group))",expected)
            run("wrong-scope",gp,"(and (cup_delivered person_1))",None)
            ip=resolution(snapshot(),"individual","person_1")
            run("individual",ip,"(and (cup_delivered person_1))","(and (cup_delivered person_1))")
            mismatch=dict(gp,expected_members=4)
            run("count-conflict",mismatch,"(and (cup_delivered_group request_group))",None,expect_inference=False)
            def move_group():
                send("/semantic_map/batch",batch("dialogue",2,persons[:4]));wait_snapshot("dialogue",2)
            run("changed-during-inference",gp,"(and (cup_delivered_group request_group))",None,move_group)
            run("stale-resolution",gp,"(and (cup_delivered_group request_group))",None,expect_inference=False)
            four=resolution(snapshot(),"group","audience",4)
            expected4="(and "+" ".join("(cup_delivered "+x+")" for x in persons[:4])+")"
            run("four",four,"(and (cup_delivered_group request_group))",expected4)
            send("/semantic_map/batch",batch("dialogue",3,persons[:4]))
            wait_snapshot("dialogue",3)
            run("same-count-stale-resolution",four,"(and (cup_delivered_group request_group))",None,expect_inference=False)
            four=resolution(snapshot(),"group","audience",4)
            # The map has moved a person, but the frozen projector still
            # advertises its earlier aggregate. A current resolver binding
            # alone is insufficient; no inference may start from this world.
            processes[1].send_signal(signal.SIGSTOP)
            try:
                changed=batch("vision",2,persons+["outsider"])
                changed["relations"][0]["target"]="kitchen"
                send("/semantic_map/batch",changed);wait_snapshot("vision",2)
                fresh_resolution=resolution(snapshot(),"group","audience",4)
                run("projection-stale",fresh_resolution,"(and (cup_delivered_group request_group))",None,expect_inference=False)
            finally:
                processes[1].send_signal(signal.SIGCONT)
            wait_projection(2)
            wait_problem(lambda x:"(person_at person_1 kitchen)" in x)
            four=resolution(snapshot(),"group","audience",4)
            run("projection-recovered",four,"(and (cup_delivered_group request_group))",expected4)
            # An identical semantic fragment at a new source revision must
            # update the provenance without a PDDL re-merge.
            same=dict(changed,sequence=3,stamp_ns=now())
            send("/semantic_map/batch",same);wait_snapshot("vision",3);wait_projection(3)
            four=resolution(snapshot(),"group","audience",4)
            run("same-fragment-new-version",four,"(and (cup_delivered_group request_group))",expected4)
            def change_inventory_during_inference():
                processes[1].send_signal(signal.SIGSTOP)
                send("/semantic_map/batch",inventory(2,"conference"))
                wait_snapshot("inventory",2)
            try:
                run("inventory-stale-during-inference",four,"(and (cup_delivered_group request_group))",
                    None,change_inventory_during_inference)
            finally:
                processes[1].send_signal(signal.SIGCONT)
            wait_projection(2,"inventory")
            wait_problem(lambda x:"(item_at cup_1 conference)" in x)
            run("inventory-projection-recovered",four,"(and (cup_delivered_group request_group))",expected4)
            # Optional stable-ID contract: a new source revision is not itself
            # a semantic change. Only fresh, identical world and roster may refresh.
            policy["equivalent_refresh"]=dict(stable_identity_within_epoch=True,max_elapsed_ns=10_000_000_000)
            (out/"policy.json").write_text(json.dumps(policy))
            old_resolved=dict(four,resolved_recipients=persons[:4])
            send("/semantic_map/batch",dict(changed,sequence=4,stamp_ns=now()))
            wait_snapshot("vision",4);wait_projection(4)
            run("equivalent-before-inference-no-roster",four,"(and (cup_delivered_group request_group))",None,
                expect_inference=False)
            run("equivalent-before-inference",old_resolved,"(and (cup_delivered_group request_group))",expected4)
            accepted=json.loads((out/"equivalent-before-inference-outcome.json").read_text())
            assert accepted["resolver_refresh"] and not accepted["semantic_refresh"]
            four=resolution(snapshot(),"group","audience",4)
            def same_semantic_vision():
                refreshed=dict(changed,sequence=5,stamp_ns=now())
                send("/semantic_map/batch",refreshed);wait_snapshot("vision",5);wait_projection(5)
            run("equivalent-vision-refresh",four,"(and (cup_delivered_group request_group))",expected4,same_semantic_vision)
            accepted=json.loads((out/"equivalent-vision-refresh-outcome.json").read_text())
            assert accepted["semantic_refresh"] and accepted["source_versions"]!=four["source_versions"]
            four=resolution(snapshot(),"group","audience",4)
            def changed_location():
                different=batch("vision",6,persons+["outsider"])
                send("/semantic_map/batch",different);wait_snapshot("vision",6);wait_projection(6)
                wait_problem(lambda x:"(person_at person_1 conference)" in x)
            run("equivalent-but-location-changed",four,"(and (cup_delivered_group request_group))",None,changed_location)
            four=resolution(snapshot(),"group","audience",4)
            def changed_members():
                send("/semantic_map/batch",batch("dialogue",4,persons[:3]+["outsider"]))
                wait_snapshot("dialogue",4)
            run("equivalent-but-roster-changed",four,"(and (cup_delivered_group request_group))",None,changed_members)
            run("equivalent-before-inference-roster-changed",dict(four,resolved_recipients=persons[:4]),
                "(and (cup_delivered_group request_group))",None,expect_inference=False)
            send("/semantic_map/batch",batch("dialogue",5,persons[:4]));wait_snapshot("dialogue",5)
            four=resolution(snapshot(),"group","audience",4)
            policy.pop("equivalent_refresh")
            (out/"policy.json").write_text(json.dumps(policy))
            def revoke():
                send("/pddl/capabilities","(:objects) (:init)")
                wait_problem(lambda x:"(can_carry robot)" not in x)
            run("capability-revoked",four,"(and (cup_delivered_group request_group))",None,revoke)
            run("no-capability",four,"(and (cup_delivered_group request_group))",None,expect_inference=False)
            (out/"result.json").write_text(json.dumps(dict(passed=cases,model="HTTP fixture",executable_goals=goals),indent=2))
            print(f"{len(cases)} live scoped service cases passed (actual ROS/Translator/HTTP; fixture generation)")
        finally:
            for child in processes:child.terminate()
            for child in processes:
                try:child.wait(timeout=5)
                except subprocess.TimeoutExpired:child.kill();child.wait()
            for log in logs:log.close()
            server.release.set();server.shutdown();th.join()
            node.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()

