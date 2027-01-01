#pragma once

#include <curl/curl.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <utility>

#include "robot_planner/nl/llama_chat_contract.hpp"

namespace robot_planner::nl
{

// The ROS plugin delegates here so the actual HTTP path can be tested without ROS.
class LlamaChatClient
{
public:
  LlamaChatClient(std::string url, double timeout, int context_tokens, nlohmann::json extra,
    bool qwen_no_think = false)
  : url_(std::move(url)), timeout_(timeout), context_tokens_(context_tokens), extra_(std::move(extra)),
    qwen_no_think_(qwen_no_think)
  {
    while (!url_.empty() && url_.back() == '/') {
      url_.pop_back();
    }
    if (url_.empty() || !std::isfinite(timeout_) || timeout_ <= 0 ||
      timeout_ > std::numeric_limits<long>::max() / 1000.0 ||
      context_tokens_ < 0 || !extra_.is_object())
    {
      throw std::invalid_argument("invalid llama-server client configuration");
    }
    url_ += "/v1/chat/completions";
  }

  Generation generate(const std::vector<ChatMessage> & messages, const std::string & grammar,
    int max_tokens) const
  {
    const auto start = std::chrono::steady_clock::now();
    const auto body = make_llama_chat_request(messages, grammar, max_tokens, extra_,
      qwen_no_think_ && !grammar.empty());
    if (!grammar.empty() && context_tokens_ > 0) {
      check_llama_context_budget(post(url_ + "/input_tokens", body), max_tokens, context_tokens_);
    }
    const auto response = post(url_, body);
    const auto result = parse_llama_chat_response(response, !grammar.empty(), max_tokens);
    return {result, std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()};
  }

private:
  static size_t write(char * data, size_t size, size_t n, void * out)
  {
    if (size != 0 && n > std::numeric_limits<size_t>::max() / size) {
      return 0;
    }
    const auto bytes = size * n;
    auto & response = *static_cast<std::string *>(out);
    // Goal responses are tiny. Bound even an invalid HTTP response.
    constexpr size_t limit = 4 * 1024 * 1024;
    if (bytes > limit - response.size()) {
      return 0;
    }
    try {
      response.append(data, bytes);
    } catch (...) {
      return 0;
    }
    return bytes;
  }

  nlohmann::json post(const std::string & url, const nlohmann::json & body) const
  {
    const auto payload = body.dump();
    std::unique_ptr<CURL, decltype(&curl_easy_cleanup)> curl(curl_easy_init(), curl_easy_cleanup);
    if (!curl) {
      throw std::runtime_error("curl_easy_init failed");
    }
    std::string response;
    std::unique_ptr<curl_slist, decltype(&curl_slist_free_all)> headers(
      curl_slist_append(nullptr, "Content-Type: application/json"), curl_slist_free_all);
    if (!headers) {
      throw std::runtime_error("curl_slist_append failed");
    }
    curl_easy_setopt(curl.get(), CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl.get(), CURLOPT_HTTPHEADER, headers.get());
    curl_easy_setopt(curl.get(), CURLOPT_POSTFIELDS, payload.c_str());
    curl_easy_setopt(curl.get(), CURLOPT_POSTFIELDSIZE_LARGE, static_cast<curl_off_t>(payload.size()));
    curl_easy_setopt(curl.get(), CURLOPT_TIMEOUT_MS,
      static_cast<long>(std::max(1.0, timeout_ * 1000)));
    curl_easy_setopt(curl.get(), CURLOPT_WRITEFUNCTION, &LlamaChatClient::write);
    curl_easy_setopt(curl.get(), CURLOPT_WRITEDATA, &response);
    curl_easy_setopt(curl.get(), CURLOPT_NOSIGNAL, 1L);
    const CURLcode rc = curl_easy_perform(curl.get());
    long status = 0;
    curl_easy_getinfo(curl.get(), CURLINFO_RESPONSE_CODE, &status);
    if (rc != CURLE_OK) {
      throw std::runtime_error(std::string("llama-server request failed: ") + curl_easy_strerror(rc));
    }
    if (status != 200) {
      throw std::runtime_error("llama-server HTTP " + std::to_string(status) +
        ": " + response.substr(0, 300));
    }
    return nlohmann::json::parse(response);
  }

  std::string url_;
  double timeout_;
  int context_tokens_;
  nlohmann::json extra_;
  bool qwen_no_think_;
};

}  // namespace robot_planner::nl
