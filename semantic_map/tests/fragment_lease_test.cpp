#include "robot_planner/fragment_lease.hpp"
#include <cassert>
#include <iostream>
using namespace robot_planner;
int main(){
 constexpr int64_t s=1000000000;
 FragmentLeaseClock clock;
 assert(clock.accept(10*s,11*s,10*s,20*s));
 assert(clock.active(10*s+s/2,20*s+s/2));
 assert(!clock.accept(10*s,11*s,10*s+s/2,20*s+s/2)); // replay can't renew
 assert(!clock.active(10*s+s/2,21*s)); // wall expiry even when ROS clock stalled
 assert(!clock.accept(10*s,11*s,10*s+s/2,21*s)); // expired prior replay can't revive
 assert(clock.accept(11*s,12*s,11*s,21*s));
 assert(!clock.active(12*s,21*s+s/2)); // ROS expiry
 assert(!clock.accept(12*s,12*s,12*s,22*s)); // zero lifetime
 assert(!clock.accept(13*s,14*s,12*s,22*s)); // future
 assert(!clock.accept(12*s,14*s,12*s,22*s)); // exceeds maximum duration
 assert(!clock.accept(11*s,12*s,12*s,22*s)); // expired
 assert(clock.accept(12*s,12*s+s/2,12*s,22*s));
 assert(!clock.active(11*s,22*s+s/4)); // clock rewind invalidates
 assert(!clock.accept(12*s+s/4,13*s,12*s+s/4,23*s)); // restart required after rewind
 auto payload=encodeFragmentLease("(:objects) (:init)",10*s,11*s);
 auto d=decodeFragmentLease(payload);assert(d.issued==10*s&&d.until==11*s&&d.fragment=="(:objects) (:init)");
 for(auto malformed:{R"({"schema":1,"issued_ns":1.5,"valid_until_ns":2,"fragment":"x"})",R"({"schema":2,"issued_ns":1,"valid_until_ns":2,"fragment":"x"})",R"({"schema":1,"issued_ns":18446744073709551615,"valid_until_ns":2,"fragment":"x"})"}){
  bool rejected=false;try{decodeFragmentLease(malformed);}catch(const std::exception&){rejected=true;}assert(rejected);
 }
 ProjectionBinding binding{"office","map",7,9*s,20*s,{"affordance","inventory","vision"},
   {{"inventory",2,9*s,3*s},{"vision",3,9*s,3*s}}};
 auto versioned=encodeFragmentLease("(:objects) (:init)",10*s,11*s,binding);
 auto v=decodeFragmentLease(versioned);
 assert(v.projection&&projectionBindingJson(*v.projection)==projectionBindingJson(binding));
 auto provenance_rejected=[&](auto mutate){
   auto json=nlohmann::json::parse(versioned);mutate(json);
   try{(void)decodeFragmentLease(json.dump());return false;}catch(const std::exception&){return true;}
 };
 assert(provenance_rejected([](auto& j){j["projection"]["map"]["revision"]=0;}));
 assert(provenance_rejected([](auto& j){j["projection"]["source_versions"][0][0]="unknown";}));
 assert(provenance_rejected([](auto& j){j["projection"]["sources"].push_back("vision");}));
 assert(provenance_rejected([](auto& j){j["projection"]["source_versions"][0][3]=1;}));
 assert(provenance_rejected([](auto& j){j["projection"]["source_versions"][0][2]=11*s;}));
 assert(provenance_rejected([](auto& j){j["projection"]["context_valid_until_ns"]=10*s;}));
 assert(!d.projection);
 std::cout<<"Fragment lease replay, expiry and clock contracts passed\n";
}

