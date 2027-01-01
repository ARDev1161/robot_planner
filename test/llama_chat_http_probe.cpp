#include "robot_planner/nl/llama_chat_client.hpp"
#include <iostream>

int main(int argc, char ** argv) {
  if (argc != 2 || curl_global_init(CURL_GLOBAL_DEFAULT) != CURLE_OK) return 2;
  try {
    robot_planner::nl::LlamaChatClient client(argv[1], 2, 2048,
      {{"chat_template_kwargs", {{"enable_thinking", false}}}},true);
    auto output = client.generate({{"system","Translate"}, {"user","Bring tea"}},
      "root ::= \"NONE\"", 96);
    std::cout << output.text << '\n';
    curl_global_cleanup();
    return 0;
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    curl_global_cleanup();
    return 1;
  }
}
