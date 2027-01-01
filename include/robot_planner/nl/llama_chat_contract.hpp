#pragma once

#include <nlohmann/json.hpp>

#include <cstdint>
#include <set>
#include <stdexcept>
#include <string>

#include "robot_planner/nl/llm_types.hpp"

namespace robot_planner::nl
{

// A constrained request cannot be silently changed by backend configuration.
inline nlohmann::json make_llama_chat_request(
  const std::vector<ChatMessage> & messages, const std::string & grammar,
  int max_tokens, const nlohmann::json & extra, bool qwen_no_think = false)
{
  if (max_tokens <= 0 || !extra.is_object()) {
    throw std::invalid_argument("invalid llama-server request configuration");
  }
  nlohmann::json body = {{"max_tokens", max_tokens}, {"temperature", 0.0},
    {"top_k", 1}, {"stream", false}, {"messages", nlohmann::json::array()}};
  if (!grammar.empty()) {
    static const std::set<std::string> allowed{
      "chat_template_kwargs", "model", "seed", "cache_prompt"};
    for (const auto & item : extra.items()) {
      if (!allowed.count(item.key())) {
        throw std::invalid_argument("unsupported constrained llama-server extra: " + item.key());
      }
    }
    body["grammar"] = grammar;
  }
  for (const auto & m : messages) {
    body["messages"].push_back({{"role", m.role}, {"content", m.content}});
  }
  if (qwen_no_think) {
    if (!extra.contains("chat_template_kwargs") ||
      extra.at("chat_template_kwargs").value("enable_thinking", true))
    {
      throw std::invalid_argument("Qwen training mode requires enable_thinking=false");
    }
    // Match the pinned Qwen fine-tuning format; do not change other models.
    auto & chat = body["messages"];
    auto it = chat.rbegin();
    for (; it != chat.rend() && it->at("role") != "user"; ++it) {}
    if (it == chat.rend()) {
      throw std::invalid_argument("Qwen request has no user turn");
    }
    auto content = it->at("content").get<std::string>();
    const std::string suffix = " /no_think";
    if (content.size() < suffix.size() ||
      content.compare(content.size() - suffix.size(), suffix.size(), suffix) != 0)
    {
      content += suffix;
    }
    (*it)["content"] = std::move(content);
  }
  body.update(extra);
  return body;
}

// Use llama-server's count for the exact chat request (including its template),
// not a language-specific character heuristic. Reserve one token of headroom.
inline void check_llama_context_budget(
  const nlohmann::json & count, int max_tokens, int context_tokens)
{
  const auto & value = count.at("input_tokens");
  if (!value.is_number_integer() || max_tokens <= 0 || context_tokens <= max_tokens) {
    throw std::runtime_error("invalid llama-server context budget");
  }
  if (value <= 0 || value >= context_tokens - max_tokens) {
    throw std::runtime_error("llama-server input exceeds context budget");
  }
}

inline std::string parse_llama_chat_response(
  const nlohmann::json & response, bool constrained, int max_tokens)
{
  const auto & choices = response.at("choices");
  const auto & choice = choices.at(0);
  const auto & message = choice.at("message");
  if (constrained) {
    if (!choices.is_array() || choices.size() != 1 ||
      choice.at("finish_reason") != "stop" ||
      response.value("truncated", false) ||
      (message.contains("tool_calls") && !message.at("tool_calls").empty()) ||
      (message.contains("function_call") && !message.at("function_call").is_null()))
    {
      throw std::runtime_error("incomplete or non-text constrained generation");
    }
    if (response.contains("usage") && response.at("usage").contains("completion_tokens")) {
      const auto & completion = response.at("usage").at("completion_tokens");
      if (!completion.is_number_integer() || completion < 0 || completion >= max_tokens) {
        throw std::runtime_error("invalid or exhausted completion budget");
      }
    }
  }
  const auto text = message.at("content").get<std::string>();
  const auto b = text.find_first_not_of(" \t\r\n");
  const auto e = text.find_last_not_of(" \t\r\n");
  if (constrained && b == std::string::npos) {
    throw std::runtime_error("empty constrained generation");
  }
  return b == std::string::npos ? "" : text.substr(b, e - b + 1);
}

}  // namespace robot_planner::nl
