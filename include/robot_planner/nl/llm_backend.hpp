// Plugin interface for the LLM behind nl_goal_node.
//
// A backend turns chat messages plus a grammar into text that follows the grammar.
// Backends are pluginlib plugins of base class robot_planner::nl::LlmBackend; the node
// loads the one named by its `llm_backend` parameter and lets it declare its own
// parameters under the `llm.` prefix. Built in: robot_planner/LlamaCppServerBackend.
//
// An empty grammar means unconstrained generation (free replies to small talk).
// Grammars use the common subset of llama.cpp GBNF and xgrammar EBNF
// (::=, "literals", |, ( ), {m,n}); their literals are ASCII.
#pragma once

#include <string>
#include <vector>

#include "rclcpp/node.hpp"
#include "robot_planner/nl/llm_types.hpp"

namespace robot_planner::nl
{

class LlmBackend
{
public:
  virtual ~LlmBackend() = default;

  // Called once after loading; declare parameters as prefix + "name" (prefix is "llm.").
  virtual void initialize(const rclcpp::Node::SharedPtr & node, const std::string & prefix) = 0;

  // Greedy generation constrained by `grammar` (none when empty); throws std::runtime_error on failure.
  virtual Generation generate(const std::vector<ChatMessage> & messages, const std::string & grammar,
                              int max_tokens) = 0;
};

}  // namespace robot_planner::nl
