"""Fresh compact snapshot service contract against the real ROS2 map node."""
import argparse
import json
import subprocess
import time
import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--store",required=True)
    args=p.parse_args()
    rclpy.init()
    node=rclpy.create_node("fresh_snapshot_contract")
    pub=node.create_publisher(String,"/semantic_map/batch",16)
    client=node.create_client(Trigger,"/semantic_map/get_planning_snapshot")
    child=subprocess.Popen([args.store,"--ros-args","-p","map_id:=office","-p","allowed_sources:=[vision]"])
    try:
        assert client.wait_for_service(timeout_sec=5.0),"fresh planning snapshot service unavailable"
        def snapshot():
            f=client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node,f,timeout_sec=2)
            assert f.done() and f.result().success
            return json.loads(f.result().message)
        first=snapshot()
        time.sleep(.06)
        second=snapshot()
        assert second["stamp_ns"]>first["stamp_ns"] and not second["batches"]
        epoch={"id":"office","revision":1,"frame":"map"}
        end=time.monotonic()+5
        while pub.get_subscription_count()==0 and time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.05)
        assert pub.get_subscription_count()>0
        batch={"schema":1,"map":epoch,"source":"vision","provenance":"simulated",
            "sequence":1,"stamp_ns":node.get_clock().now().nanoseconds,"ttl_ns":1_000_000_000,
            "observations":[{"id":"person_1","kind":"person","label":"person","confidence":.95,
                "geometry":{"type":"point","position":[1,2,0]}}],"relations":[]}
        pub.publish(String(data=json.dumps(batch)))
        end=time.monotonic()+.7
        while time.monotonic()<end:
            accepted=snapshot()
            if accepted["batches"]:break
            time.sleep(.02)
        assert accepted["batches"] and accepted["batches"][0]["sequence"]==1
        obs=accepted["batches"][0]["observations"][0]
        assert obs["id"]=="person_1" and obs["geometry"]["type"]=="unknown",obs
        time.sleep(1.05)
        expired=snapshot()
        assert not expired["batches"] and expired["stamp_ns"]>accepted["stamp_ns"]
        print("fresh service: advancing clock, current compact data, expired observation removed")
    finally:
        child.terminate()
        try:child.wait(timeout=5)
        except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node()
        rclpy.shutdown()
if __name__=="__main__":main()
