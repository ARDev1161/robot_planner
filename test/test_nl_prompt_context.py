"""Process-level test for the exact NL prompt exporter, not model inference."""
import json,subprocess,sys
domain="""(define (domain demo) (:requirements :typing)
(:types person robot zone)
(:predicates (at ?r - robot ?z - zone))
(:action navigate :parameters (?r - robot ?z - zone)
:precondition (and) :effect (at ?r ?z)))"""
base=dict(domain=domain,objects=[["r","robot","r"],["p1","person","p1"],["p2","person","p2"],["hall","zone","hall"]],command="Bring us cups",goal="(and (cup_delivered_group request_group))",
    translation_context={"type":"person_group","goals":[{"predicate":"cup_delivered_group","description":"Empty cups for group"},{"predicate":"cup_delivered","description":"Empty cup for one recipient","parameter_type":"person"}],"roster":{"request_group":["p1","p2"]},"speaker":"p1"})
bad=dict(base,translation_context={**base["translation_context"],"roster":{"request_group":["p1","missing"]}})
no_group=dict(base,translation_context={**base["translation_context"],"roster":{}})
individual=dict(no_group,command="Bring me a cup",goal="(and (cup_delivered p1))")
plain={k:v for k,v in base.items() if k!="translation_context"}
plain.update(command="Go to hall",goal="(and (at r hall))")
unknown=dict(plain,command="Съезди в переплётную и в бумажную",goal=None)
limited=dict(base,translation_context={**base["translation_context"],
    "goal_exposure":[{"predicate":"at","required_facts":[["can_walk","r"]]},
                      {"predicate":"cup_delivered_group","required_facts":[["can_carry","r"]]}],
    "positive_facts":[["can_walk","r"]]})
rows=[base,bad,no_group,individual,plain,unknown,limited]
result=subprocess.run([sys.argv[1]],input=''.join(json.dumps(x)+'\n' for x in rows),text=True,capture_output=True,check=True)
out=[json.loads(x) for x in result.stdout.splitlines()]
assert out[0]["ok"],out[0]
assert "Group request_group members: p1, p2." in out[0]["messages"][0]["content"],out[0]
assert "cup_delivered_group" in out[0]["grammar"]
assert not out[1]["ok"],out[1]
assert not out[2]["ok"],out[2]
assert out[3]["ok"],out[3]
assert "cup_delivered_group" not in out[3]["grammar"],out[3]
assert out[4]["ok"],out[4]
assert out[5]["ok"] and out[5]["messages"][0]["content"].startswith("Translate the operator command"),out[5]
assert not out[6]["ok"],out[6]
print("NL prompt process contract passed (7 cases)")
