// LLM backend: llama.cpp llama-server (OpenAI-style chat endpoint with GBNF).
// llm.context_tokens: actual per-sequence context capacity (0 = legacy, no preflight).
// For the pinned G1 runtime use 2048 and one sequence, with context shifting disabled.
#include <pluginlib/class_list_macros.hpp>

#include "robot_planner/nl/llm_backend.hpp"
#include "robot_planner/nl/gbnf.hpp"
#include "robot_planner/nl/llama_chat_client.hpp"

namespace robot_planner::nl
{

class LlamaCppServerBackend : public LlmBackend
{
public:
  LlamaCppServerBackend() {curl_global_init(CURL_GLOBAL_DEFAULT);}
  ~LlamaCppServerBackend() override {curl_global_cleanup();}

  void initialize(const rclcpp::Node::SharedPtr & node, const std::string & prefix) override
  {
    const auto url = node->declare_parameter<std::string>(prefix + "url", "http://127.0.0.1:8080");
    const auto timeout = node->declare_parameter<double>(prefix + "timeout", 60.0);
    const auto extra = node->declare_parameter<std::string>(prefix + "extra", "");
    const auto context_tokens = node->declare_parameter<int>(prefix + "context_tokens", 0);
    const auto qwen_no_think = node->declare_parameter<bool>(prefix + "qwen_no_think", false);
    client_ = std::make_unique<LlamaChatClient>(url, timeout, context_tokens,
      extra.empty() ? nlohmann::json::object() : nlohmann::json::parse(extra), qwen_no_think);
  }

  Generation generate(const std::vector<ChatMessage> & messages, const std::string & grammar,
    int max_tokens) override
  {
    if (!client_) {
      throw std::runtime_error("llama-server backend is not initialized");
    }
    return client_->generate(messages, normalize_gbnf_rule_names(grammar), max_tokens);
  }

private:
  std::unique_ptr<LlamaChatClient> client_;
};

}  // namespace robot_planner::nl

PLUGINLIB_EXPORT_CLASS(robot_planner::nl::LlamaCppServerBackend, robot_planner::nl::LlmBackend)
