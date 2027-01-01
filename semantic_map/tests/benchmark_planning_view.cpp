#include "semantic_transport/wire.hpp"
#include <chrono>
#include <cstdlib>
#include <iostream>
#if defined(__linux__)
#include <sys/resource.h>
#endif
using namespace semantic_transport;
using Clock=std::chrono::steady_clock;
double ms(Clock::duration d){return std::chrono::duration<double,std::milli>(d).count();}
int main(int argc,char**argv){
  int n=argc>1?std::atoi(argv[1]):1024;bool compact=argc>2&&std::string(argv[2])=="compact";
  constexpr int sources=8, repeats=60;
  Store store({"bench",1,"map"});
  auto create=[&](int s,int seq,Time t){
    WeightedCloud c;c.semantics=::semantic_map::WeightSemantics::RelativeWeight;c.points.reserve(n);
    for(int i=0;i<n;++i)c.points.push_back({{i*.01,double(s),.5},.8});
    return Batch{{"bench",1,"map"},"sensor_"+std::to_string(s),static_cast<std::uint64_t>(seq),t,1'000'000'000,
      {{"cloud",Kind::sound_source,"possible_source",std::move(c),.8,{}}},{}};
  };
  for(int i=0;i<sources;++i)if(store.replace(create(i,1,1),1)!=Result::accepted)return 2;
  double snap=0,encode=0,decode=0;size_t bytes=0;
  std::vector<int> sequences(sources,1);
  for(int i=0;i<repeats;++i){
    int s=i%sources;Time stamp=2+i;
    if(store.replace(create(s,++sequences[s],stamp),stamp)!=Result::accepted)return 3;
    auto t=Clock::now();auto snapshot=compact?store.planning_snapshot(stamp):store.snapshot(stamp);
    auto t1=Clock::now();auto wire=encode_snapshot(snapshot);
    auto t2=Clock::now();auto decoded=decode_snapshot(wire);
    auto t3=Clock::now();
    if(decoded.batches.size()!=sources)return 4;
    bytes=wire.size();snap+=ms(t1-t);encode+=ms(t2-t1);decode+=ms(t3-t2);
  }
  long peak_rss=0;
#if defined(__linux__)
  rusage u{};getrusage(RUSAGE_SELF,&u);peak_rss=u.ru_maxrss;
#endif
  std::cout<<"{\"mode\":\""<<(compact?"compact":"full")<<"\",\"points_per_source\":"<<n<<",\"sources\":"<<sources
           <<",\"snapshot_bytes\":"<<bytes<<",\"snapshot_ms\":"<<snap/repeats<<",\"encode_ms\":"<<encode/repeats
           <<",\"decode_ms\":"<<decode/repeats<<",\"peak_rss_kib\":"<<peak_rss<<"}\n";
}
