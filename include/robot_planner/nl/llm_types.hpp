// Plain types shared by the translator and LLM backends (no ROS dependency).
#pragma once

#include <string>
#include <vector>

namespace robot_planner::nl
{

struct ChatMessage
{
  std::string role;     // system, user, assistant
  std::string content;
};

struct Generation
{
  std::string text;
  double seconds = 0.0;
};

// Raw prompt for backends that take plain text: "qwen3" (also turns thinking off),
// "chatml" or "llama3". Throws std::invalid_argument for other names.
std::string formatChat(const std::vector<ChatMessage> & messages, const std::string & chat_template);

}  // namespace robot_planner::nl
