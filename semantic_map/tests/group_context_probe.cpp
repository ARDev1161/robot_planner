#include "semantic_transport/group_context.hpp"
#include "semantic_transport/wire.hpp"
#include <fstream>
#include <iostream>
#include <iterator>
using namespace semantic_transport;
int main(int argc,char**argv) {
  if(argc!=3)return 2;
  try {
    std::ifstream in(argv[1]);if(!in)return 2;
    std::string json((std::istreambuf_iterator<char>(in)),{});
    auto snapshot=decode_snapshot(json);
    GroupConfig cfg{"mock_dialogue","conversation_group","has_member",
      {{"mock_vision",Kind::person,"person","person"}},.8};
    auto context=group_context(snapshot,cfg);
    std::cout<<lower_group_goal(argv[2],{"tea_served_group","tea_served"},context,snapshot,snapshot.at)<<"\n";
    return 0;
  } catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}
}
