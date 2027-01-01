#include "robot_planner/nl/llama_chat_contract.hpp"

#include <iostream>
#include <stdexcept>

using namespace robot_planner::nl;
using json = nlohmann::json;

static int passed = 0;
static void require(bool condition, const char * label) {
  if (!condition) throw std::runtime_error(label);
  ++passed;
}
template<class F> static void rejects(F test, const char * label) {
  bool rejected = false;
  try {test();} catch (const std::exception &) {rejected = true;}
  require(rejected, label);
}
int main() {
  const std::vector<ChatMessage> messages{{"system", "Goal"}, {"user", "Bring tea"}};
  const std::string grammar = "root ::= \"NONE\"";
  const json extra{{"chat_template_kwargs", {{"enable_thinking", false}}}};
  auto body = make_llama_chat_request(messages, grammar, 96, extra);
  require(body.at("grammar") == grammar && body.at("max_tokens") == 96 &&
    body.at("messages").size() == 2 && body.at("chat_template_kwargs").at("enable_thinking") == false,
    "exact request");
  auto qwen=make_llama_chat_request(messages,grammar,96,extra,true);
  require(qwen.at("messages").at(1).at("content")=="Bring tea /no_think","Qwen training suffix");
  auto existing=messages;existing.back().content+=" /no_think";
  require(make_llama_chat_request(existing,grammar,96,extra,true).at("messages").at(1).at("content")==
    "Bring tea /no_think","suffix not duplicated");
  require(body.at("messages").at(1).at("content")=="Bring tea","other models unchanged");
  rejects([&] {make_llama_chat_request({{"system","Goal"}},grammar,96,extra,true);},"Qwen missing user");
  for (const auto * key : {"grammar", "messages", "stream", "max_tokens", "n_predict",
      "stop", "ignore_eos", "temperature", "top_k", "n", "response_format", "n_keep"}) {
    rejects([&] {make_llama_chat_request(messages, grammar, 96, {{key, nullptr}});}, key);
  }
  rejects([&] {make_llama_chat_request(messages, grammar, 0, extra);}, "invalid max tokens");
  rejects([&] {make_llama_chat_request(messages, grammar, 96, json::array());}, "extra array");
  check_llama_context_budget({{"input_tokens", 1951}}, 96, 2048);
  require(true, "one slot margin");
  rejects([&] {check_llama_context_budget({{"input_tokens", 1952}}, 96, 2048);}, "full context");
  rejects([&] {check_llama_context_budget({{"input_tokens", 3000}}, 96, 2048);}, "oversize prompt");
  for (const auto & count : {json(-1), json(0), json(2.5), json("123"), json(nullptr)}) {
    rejects([&] {check_llama_context_budget({{"input_tokens", count}}, 96, 2048);}, "invalid count");
  }
  const json res{{"choices", json::array({{{"finish_reason","stop"},{"message",{{"role","assistant"},{"content"," (and (at robot kitchen)) "}}}}})}};
  require(parse_llama_chat_response(res, true, 96) == "(and (at robot kitchen))", "complete goal");
  for (const auto & finish : {json("length"), json("content_filter"), json("tool_calls"), json(nullptr)}) {
    auto bad = res; bad["choices"][0]["finish_reason"] = finish;
    rejects([&] {parse_llama_chat_response(bad, true, 96);}, "non-stop finish");
  }
  auto bad = res; bad["choices"][0].erase("finish_reason");
  rejects([&] {parse_llama_chat_response(bad, true, 96);}, "missing finish");
  bad = res; bad["choices"].push_back(bad["choices"][0]);
  rejects([&] {parse_llama_chat_response(bad, true, 96);}, "multiple choices");
  bad = res; bad["choices"][0]["message"]["tool_calls"] = json::array({json::object()});
  rejects([&] {parse_llama_chat_response(bad, true, 96);}, "tool call");
  bad = res; bad["choices"][0]["message"]["content"] = " ";
  rejects([&] {parse_llama_chat_response(bad, true, 96);}, "empty output");
  bad = res; bad["usage"] = {{"completion_tokens",96}};
  rejects([&] {parse_llama_chat_response(bad, true, 96);}, "token limit reached");
  bad = res; bad["truncated"] = true;
  rejects([&] {parse_llama_chat_response(bad, true, 96);}, "server truncation");
  auto legacy = res; legacy["choices"][0]["finish_reason"] = "length";
  require(!parse_llama_chat_response(legacy, false, 96).empty(), "free talk legacy");
  std::cout << passed << " llama chat contract checks passed\n";
}
