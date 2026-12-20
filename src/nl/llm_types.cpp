#include "robot_planner/nl/llm_types.hpp"

#include <stdexcept>

namespace robot_planner::nl
{

std::string formatChat(const std::vector<ChatMessage> & messages, const std::string & tmpl)
{
  std::string out;
  if (tmpl == "qwen3" || tmpl == "chatml") {
    for (const auto & m : messages) {
      std::string content = m.content;
      if (tmpl == "qwen3" && m.role == "user") {
        content += " /no_think";
      }
      out += "<|im_start|>" + m.role + "\n" + content + "<|im_end|>\n";
    }
    out += "<|im_start|>assistant\n";
    if (tmpl == "qwen3") {
      out += "<think>\n\n</think>\n\n";
    }
    return out;
  }
  if (tmpl == "llama3") {
    out = "<|begin_of_text|>";
    for (const auto & m : messages) {
      out += "<|start_header_id|>" + m.role + "<|end_header_id|>\n\n" + m.content + "<|eot_id|>";
    }
    return out + "<|start_header_id|>assistant<|end_header_id|>\n\n";
  }
  throw std::invalid_argument("unknown chat template '" + tmpl + "' (qwen3, chatml, llama3)");
}

}  // namespace robot_planner::nl
