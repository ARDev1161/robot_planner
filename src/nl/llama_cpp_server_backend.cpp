// LLM backend: llama.cpp `llama-server` over HTTP (OpenAI-style chat endpoint with a GBNF grammar).
//
// Parameters (prefix llm.):
//   url      server address, default http://127.0.0.1:8080
//   timeout  seconds per request, default 60
//   extra    JSON merged into each request, e.g.
//            {"chat_template_kwargs": {"enable_thinking": false}} for Qwen3 models
#include <curl/curl.h>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "robot_planner/nl/llm_backend.hpp"
#include "robot_planner/nl/gbnf.hpp"

namespace robot_planner::nl
{

class LlamaCppServerBackend : public LlmBackend
{
public:
  LlamaCppServerBackend() {curl_global_init(CURL_GLOBAL_DEFAULT);}
  ~LlamaCppServerBackend() override {curl_global_cleanup();}

  void initialize(const rclcpp::Node::SharedPtr & node, const std::string & prefix) override
  {
    url_ = node->declare_parameter<std::string>(prefix + "url", "http://127.0.0.1:8080");
    while (!url_.empty() && url_.back() == '/') {
      url_.pop_back();
    }
    url_ += "/v1/chat/completions";
    timeout_ = node->declare_parameter<double>(prefix + "timeout", 60.0);
    const auto extra = node->declare_parameter<std::string>(prefix + "extra", "");
    extra_ = extra.empty() ? nlohmann::json::object() : nlohmann::json::parse(extra);
  }

  Generation generate(const std::vector<ChatMessage> & messages, const std::string & grammar,
                      int max_tokens) override
  {
    nlohmann::json body = {{"max_tokens", max_tokens}, {"temperature", 0.0},
      {"top_k", 1}, {"stream", false}, {"messages", nlohmann::json::array()}};
    if (!grammar.empty()) {
      body["grammar"] = normalize_gbnf_rule_names(grammar);
    }
    for (const auto & m : messages) {
      body["messages"].push_back({{"role", m.role}, {"content", m.content}});
    }
    body.update(extra_);
    const auto payload = body.dump();

    std::unique_ptr<CURL, decltype(&curl_easy_cleanup)> curl(curl_easy_init(), curl_easy_cleanup);
    if (!curl) {
      throw std::runtime_error("curl_easy_init failed");
    }
    std::string response;
    curl_slist * headers = curl_slist_append(nullptr, "Content-Type: application/json");
    curl_easy_setopt(curl.get(), CURLOPT_URL, url_.c_str());
    curl_easy_setopt(curl.get(), CURLOPT_HTTPHEADER, headers);
    curl_easy_setopt(curl.get(), CURLOPT_POSTFIELDS, payload.c_str());
    curl_easy_setopt(curl.get(), CURLOPT_POSTFIELDSIZE, static_cast<long>(payload.size()));
    curl_easy_setopt(curl.get(), CURLOPT_TIMEOUT_MS, static_cast<long>(timeout_ * 1000));
    curl_easy_setopt(curl.get(), CURLOPT_WRITEFUNCTION, &LlamaCppServerBackend::write);
    curl_easy_setopt(curl.get(), CURLOPT_WRITEDATA, &response);
    const auto t0 = std::chrono::steady_clock::now();
    const CURLcode rc = curl_easy_perform(curl.get());
    const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    long status = 0;
    curl_easy_getinfo(curl.get(), CURLINFO_RESPONSE_CODE, &status);
    curl_slist_free_all(headers);
    if (rc != CURLE_OK) {
      throw std::runtime_error(std::string("llama-server request failed: ") + curl_easy_strerror(rc));
    }
    if (status != 200) {
      throw std::runtime_error("llama-server HTTP " + std::to_string(status) + ": " + response.substr(0, 300));
    }
    const auto res = nlohmann::json::parse(response);
    std::string text = res.at("choices").at(0).at("message").at("content").get<std::string>();
    const auto b = text.find_first_not_of(" \t\r\n");
    const auto e = text.find_last_not_of(" \t\r\n");
    return {b == std::string::npos ? "" : text.substr(b, e - b + 1), dt};
  }

private:
  static size_t write(char * data, size_t size, size_t n, void * out)
  {
    static_cast<std::string *>(out)->append(data, size * n);
    return size * n;
  }

  std::string url_;
  double timeout_ = 60.0;
  nlohmann::json extra_;
};

}  // namespace robot_planner::nl

PLUGINLIB_EXPORT_CLASS(robot_planner::nl::LlamaCppServerBackend, robot_planner::nl::LlmBackend)
