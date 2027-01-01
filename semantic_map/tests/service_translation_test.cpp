#include "semantic_transport/service_translation.hpp"

#include <iostream>
#include <stdexcept>

using namespace semantic_transport;
using namespace robot_planner::nl;

static int checks=0;
static void require(bool ok,const char* message) {
  if(!ok)throw std::runtime_error(message);
  ++checks;
}
Batch people(std::uint64_t sequence,Time stamp) {
  Batch b{{"office",1,"map"},"vision",sequence,stamp,100,{},{}};
  for(const auto* id:{"person_1","person_2","outsider"}) {
    b.observations.push_back({id,Kind::person,"person",Point{{0,0,0}},.99,{}});
  }
  return b;
}
Batch group(std::uint64_t sequence,Time stamp) {
  Batch b{{"office",1,"map"},"dialogue",sequence,stamp,100,
    {{"audience",Kind::other,"group",Point{{0,0,0}},.99,{}}},{}};
  b.relations={{"audience","member","person_1",.99},{"audience","member","person_2",.99}};
  return b;
}
int main() {
  const GroupConfig config{"dialogue","group","member",
    {{"vision",Kind::person,"person","person"}},.8};
  Store store({"office",1,"map"});
  require(store.replace(people(1,10),10)==semantic_transport::Result::accepted,"people");
  require(store.replace(group(1,10),10)==semantic_transport::Result::accepted,"group");
  const auto snapshot=store.snapshot(10);
  const auto group_request=admit_service_group(group_context(snapshot,config),"audience","request_group",2);
  const auto individual=admit_service_individual(snapshot,config.member_classes,.8,"person_1");
  Domain d;
  d.types={{"person","object"},{"robot","object"},{"zone","object"}};
  d.predicates={{"at",{{"?r","robot"},{"?z","zone"}}}};
  d.achievable={"at"};
  ServiceWorld world{d,{{"person_1","person"},{"person_2","person"},{"outsider","person"},
    {"robot","robot"},{"kitchen","zone"}},{{"can_carry","robot"}},snapshot,10};
  ServiceTranslationPolicy policy{"request_group_type","person",
    {{{"cup_delivered_group","cup_delivered"},"Deliver cups to requested group","Deliver a cup to recipient"},
      {{"tea_served_group","tea_served"},"Serve tea to requested group","Serve tea to recipient"}},
    {{"cup_delivered_group",{{"can_carry","robot"}}},{"cup_delivered",{{"can_carry","robot"}}},
     {"tea_served_group",{{"can_carry","robot"},{"can_brew","robot"}}},
     {"tea_served",{{"can_carry","robot"},{"can_brew","robot"}}}}};
  NlSpec spec;
  int calls=0,refreshes=0;
  auto fresh=world;
  std::string output="(and (cup_delivered_group request_group))";
  bool saw_prompt=false;
  auto generator=[&](const std::vector<ChatMessage>& messages,const std::string& grammar,int){
    ++calls;
    if(!messages.empty() && messages.front().content.find("Group request_group members: person_1, person_2.")!=std::string::npos &&
      grammar.find("tea_served_group")==std::string::npos && grammar.find("at robot")==std::string::npos)
      saw_prompt=true;
    return Generation{output,0.};
  };
  auto refresh=[&](){++refreshes;return fresh;};
  auto run=[&](const ServiceRequest& req,const ServiceWorld& initial,const std::string& command="Bring us cups"){
    return translate_service_request(generator,req,policy,initial,refresh,spec,"person_1",command,"en");
  };
  auto success=run(group_request,world);
  require(saw_prompt && calls==1 && refreshes==1,"actual restricted Translator and post-inference refresh");
  require(success.recipient_goal=="(and (cup_delivered person_1) (cup_delivered person_2))","exact recipients");
  require(!d.predicates.count("cup_delivered_group"),"execution domain unmodified");
  output="(and (cup_delivered person_1))";
  require(!run(group_request,world).recipient_goal,"group cannot narrow to speaker");
  require(run(individual,world,"Bring me a cup").recipient_goal=="(and (cup_delivered person_1))","individual");
  output="(and (cup_delivered outsider))";
  require(!run(individual,world,"Bring outsider a cup").recipient_goal,"wrong individual rejected");
  output="(and (tea_served_group request_group))";
  require(!run(group_request,world).recipient_goal,"unavailable tea refused");
  output="NONE";
  require(!run(group_request,world,"What time is it?").recipient_goal,"NONE never executable");
  output="(and (cup_delivered_group request_group))";
  fresh.positive_facts.clear();
  require(!run(group_request,world).recipient_goal,"capability revoked during generation");
  fresh=world;fresh.objects.erase(fresh.objects.begin()+1);
  require(!run(group_request,world).recipient_goal,"recipient removed during generation");
  fresh=world;fresh.objects[1].second="zone";
  require(!run(group_request,world).recipient_goal,"recipient retyped during generation");
  fresh=world;fresh.now=110;
  require(!run(group_request,world).recipient_goal,"lease expired during generation");
  fresh=world;fresh.now=9;
  require(!run(group_request,world).recipient_goal,"clock moved backward during generation");
  auto missing_refresh=[]()->ServiceWorld {throw std::runtime_error("aggregate unavailable");};
  auto unavailable=translate_service_request(generator,group_request,policy,world,missing_refresh,spec,
    "person_1","Bring us cups","en");
  require(!unavailable.recipient_goal&&unavailable.translation.goal.empty()&&unavailable.translation.kind=="invalid",
    "failed refresh cannot leak a candidate");
  auto initial_stale=world;initial_stale.now=110;
  auto before=calls;
  require(!run(group_request,initial_stale).recipient_goal && calls==before,"stale before generation");
  auto initial_no_cap=world;initial_no_cap.positive_facts.clear();
  before=calls;
  require(!run(group_request,initial_no_cap).recipient_goal && calls==before,"no available service, no inference");
  fresh=world;
  require(store.replace(group(2,11),11)==semantic_transport::Result::accepted,"group refreshed");
  fresh.snapshot=store.snapshot(11);fresh.now=11;
  require(!run(group_request,world).recipient_goal,"source changed during generation");
  before=calls;
  require(!run(group_request,fresh).recipient_goal && calls==before,"old request never starts");
  fresh=world;fresh.positive_facts.push_back({"can_brew","robot"});
  auto tea_world=fresh;
  output="(and (tea_served_group request_group))";
  require(run(group_request,tea_world).recipient_goal=="(and (tea_served person_1) (tea_served person_2))","service type chosen by model");
  // Strict is still default; an optional stable-ID contract may rebind
  // fresh observation revisions only when the symbolic world is identical.
  world.domain_identity="office domain";
  ServiceEquivalencePolicy equivalent{config,true,200};
  auto run_equivalent=[&](const ServiceWorld& first,const ServiceWorld& last,
                          const ServiceEquivalencePolicy& refresh_policy) {
    return translate_service_request(generator,group_request,policy,first,[&](){return last;},spec,
      "person_1","Bring us cups","en",refresh_policy);
  };
  output="(and (cup_delivered_group request_group))";
  fresh=world;
  fresh.snapshot=store.snapshot(11);fresh.now=11;
  auto rebound=run_equivalent(world,fresh,equivalent);
  require(rebound.recipient_goal=="(and (cup_delivered person_1) (cup_delivered person_2))"&&
    rebound.semantic_refresh&&rebound.admitted_request&&
    rebound.admitted_request->binding.source_versions!=group_request.binding.source_versions,
    "same symbolic world fresh source version admitted");
  auto different=fresh;different.positive_facts.push_back({"at","robot","kitchen"});
  require(!run_equivalent(world,different,equivalent).recipient_goal,"changed facts cannot be rebound");
  different=fresh;different.domain_identity="different domain";
  require(!run_equivalent(world,different,equivalent).recipient_goal,"different domain cannot be rebound");
  different=fresh;different.objects[1].second="zone";
  require(!run_equivalent(world,different,equivalent).recipient_goal,"different objects cannot be rebound");
  auto no_stable=equivalent;no_stable.stable_identity_within_epoch=false;
  require(!run_equivalent(world,fresh,no_stable).recipient_goal,"explicit stable identity contract required");
  auto elapsed=equivalent;elapsed.max_elapsed_ns=0;
  require(!run_equivalent(world,fresh,elapsed).recipient_goal,"invalid time bound refused");
  Store changes({"office",1,"map"});
  auto changed_group=group(2,11);changed_group.relations[1].target="outsider";
  require(changes.replace(people(1,10),11)==semantic_transport::Result::accepted,"fresh people");
  require(changes.replace(changed_group,11)==semantic_transport::Result::accepted,"same count changed roster");
  different=fresh;different.snapshot=changes.snapshot(11);
  require(!run_equivalent(world,different,equivalent).recipient_goal,"different members at same count refused");
  Store later({"office",1,"map"});
  require(later.replace(people(2,120),120)==semantic_transport::Result::accepted,"renewed identity");
  require(later.replace(group(3,120),120)==semantic_transport::Result::accepted,"renewed group");
  fresh=world;fresh.snapshot=later.snapshot(120);fresh.now=120;
  require(run_equivalent(world,fresh,equivalent).recipient_goal.has_value(),"fresh identical world with renewed leases");
  Store rollback({"office",1,"map"});
  require(rollback.replace(people(1,120),120)==semantic_transport::Result::accepted,"rollback test identity");
  require(rollback.replace(group(1,120),120)==semantic_transport::Result::accepted,"rollback test group");
  different=fresh;different.snapshot=rollback.snapshot(120);
  require(!run_equivalent(world,different,equivalent).recipient_goal,"reused source version refused");
  auto too_slow=equivalent;too_slow.max_elapsed_ns=50;
  require(!run_equivalent(world,fresh,too_slow).recipient_goal,"request age bound refused");
  std::cout<<checks<<" service translation checks passed (controlled generator; no model inference)\n";
}

