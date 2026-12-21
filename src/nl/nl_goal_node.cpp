// nl_goal_node: operator phrases -> PDDL goals with an LLM constrained to the domain.
//
// Topics (std_msgs/String):
//   command_topic  (in)   operator phrase, or the answer to the robot's last question
//   reply_topic    (out)  what the robot says back: a question, "Выполняю.", ...
//   goal_topic     (out)  PDDL goal for goal_gateway, e.g. "(and (at robot1 charger))"
//   status_topic   (out)  JSON with the full result of each step (for UIs and logs)
//
// The LLM is a pluginlib plugin (llm_backend, base robot_planner::nl::LlmBackend) with its own
// parameters under llm.*. The domain and current objects come from pddl_aggregator's
// /pddl/get_domain and /pddl/get_problem when they answer, else from domain_file /
// problem_file / nl_config. Words the operator explains are kept in synonyms_file.
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "robot_planner/nl/llm_backend.hpp"
#include "robot_planner/nl/text.hpp"
#include "robot_planner/nl/translator.hpp"
#include "robot_planner/zones.hpp"

namespace robot_planner::nl
{

namespace
{
std::string readFile(const std::string & path)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot read " + path);
  }
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::string expandUser(const std::string & path)
{
  const char * home = std::getenv("HOME");
  return path.rfind("~/", 0) == 0 && home ? std::string(home) + path.substr(1) : path;
}
}  // namespace

class NlGoalNode : public rclcpp::Node
{
public:
  NlGoalNode()
  : Node("nl_goal"), loader_("robot_planner", "robot_planner::nl::LlmBackend")
  {
    std::string share;
    try {
      share = ament_index_cpp::get_package_share_directory("robot_planner");
    } catch (const std::exception &) {
    }
    auto shared = [&](const std::string & p) {
        return p.empty() || p[0] == '/' || p[0] == '~' ? expandUser(p) : share + "/" + p;
      };
    backend_name_ = declare_parameter<std::string>("llm_backend", "robot_planner/LlamaCppServerBackend");
    language_ = declare_parameter<std::string>("language", "ru");
    domain_file_ = shared(declare_parameter<std::string>("domain_file", "pddl/domain.pddl"));
    problem_file_ = shared(declare_parameter<std::string>("problem_file", ""));
    nl_config_ = shared(declare_parameter<std::string>("nl_config", "config/nl_objects.json"));
    synonyms_file_ = expandUser(declare_parameter<std::string>("synonyms_file",
        "~/.ros/robot_planner/nl_synonyms.json"));
    const auto domain_service = declare_parameter<std::string>("domain_service", "/pddl/get_domain");
    const auto problem_service = declare_parameter<std::string>("problem_service", "/pddl/get_problem");
    question_timeout_ = declare_parameter<double>("question_timeout", 60.0);
    publish_goal_ = declare_parameter<bool>("publish_goal", true);

    reply_pub_ = create_publisher<std_msgs::msg::String>(
      declare_parameter<std::string>("reply_topic", "/robot_planner/reply"), 10);
    goal_pub_ = create_publisher<std_msgs::msg::String>(
      declare_parameter<std::string>("goal_topic", "/robot_planner/goal"), 10);
    status_pub_ = create_publisher<std_msgs::msg::String>(
      declare_parameter<std::string>("status_topic", "/robot_planner/nl_status"), 10);
    if (!domain_service.empty()) {
      domain_cli_ = create_client<std_srvs::srv::Trigger>(domain_service);
    }
    if (!problem_service.empty()) {
      problem_cli_ = create_client<std_srvs::srv::Trigger>(problem_service);
    }
    // Zone names set on the map ("name" in mapannotator's zone JSON, comma-separated
    // for several) become names of the zone objects.
    const auto zones_topic = declare_parameter<std::string>("zones_topic", "/mapannotator/rc_agent_zones");
    zone_name_format_ = declare_parameter<std::string>("zone_name_format", "zone_{id}");
    if (!zones_topic.empty()) {
      zones_sub_ = create_subscription<std_msgs::msg::String>(
        zones_topic, rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr msg) {
          std::map<std::string, std::vector<std::string>> names;
          try {
            for (const auto & z : parseZonesJson(msg->data, zone_name_format_)) {
              std::string item;
              std::stringstream ss(z.label);
              while (std::getline(ss, item, ',')) {
                const auto b = item.find_first_not_of(" \t");
                const auto e = item.find_last_not_of(" \t");
                if (b != std::string::npos) {
                  names[z.name].push_back(item.substr(b, e - b + 1));
                }
              }
            }
          } catch (const std::exception & e) {
            RCLCPP_WARN(get_logger(), "bad zones JSON: %s", e.what());
            return;
          }
          std::lock_guard<std::mutex> lock(mutex_);
          zone_names_ = std::move(names);
        });
    }
    command_sub_ = create_subscription<std_msgs::msg::String>(
      declare_parameter<std::string>("command_topic", "/robot_planner/command"), 10,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        if (msg->data.find_first_not_of(" \t\r\n") == std::string::npos) {
          return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        queue_.push_back(msg->data);
        cv_.notify_one();
      });
  }

  ~NlGoalNode() override
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
      cv_.notify_all();
    }
    if (worker_.joinable()) {
      worker_.join();
    }
  }

  // Load the backend and start processing (needs shared_from_this, so not in the constructor).
  void start()
  {
    worker_ = std::thread([this]() {run();});
  }

private:
  std::optional<std::string> callTrigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & cli,
                                         double timeout)
  {
    if (!cli || !cli->service_is_ready()) {
      return std::nullopt;
    }
    auto fut = cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    if (fut.wait_for(std::chrono::duration<double>(timeout)) != std::future_status::ready) {
      return std::nullopt;
    }
    const auto res = fut.get();
    if (!res->success || res->message.find_first_not_of(" \t\r\n") == std::string::npos) {
      return std::nullopt;
    }
    return res->message;
  }

  ObjectList currentObjects()
  {
    auto text = callTrigger(problem_cli_, 2.0);
    if (!text && !problem_file_.empty()) {
      text = readFile(problem_file_);
    }
    ObjectList objs = text ? parseProblemObjects(*text) : ObjectList{};
    return objs.empty() ? spec_.objects : objs;
  }

  void setup()
  {
    auto domain = callTrigger(domain_cli_, 5.0);
    if (!domain) {
      domain = readFile(domain_file_);
    }
    if (!nl_config_.empty() && std::ifstream(nl_config_).good()) {
      spec_ = NlSpec::fromJson(nlohmann::json::parse(readFile(nl_config_)));
    }
    RCLCPP_INFO(get_logger(), "llm backend %s", backend_name_.c_str());
    const auto t0 = std::chrono::steady_clock::now();
    backend_ = loader_.createSharedInstance(backend_name_);
    backend_->initialize(shared_from_this(), "llm.");
    RCLCPP_INFO(get_logger(), "llm ready in %.1f s",
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    auto backend = backend_;
    translator_ = std::make_unique<Translator>(
      [backend](const std::vector<ChatMessage> & m, const std::string & g, int n) {
        return backend->generate(m, g, n);
      },
      *domain, currentObjects(), spec_, synonyms_file_, language_);
    conversation_ = std::make_unique<Conversation>(*translator_);
  }

  void run()
  {
    try {
      setup();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "nl_goal setup failed: %s", e.what());
      return;
    }
    while (true) {
      std::string text;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this]() {return stop_ || !queue_.empty();});
        if (stop_) {
          return;
        }
        text = queue_.front();
        queue_.pop_front();
      }
      try {
        handle(text);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(get_logger(), "failed on '%s': %s", text.c_str(), e.what());
        conversation_->cancelPending();
        say(translator_->message("error"));
      }
    }
  }

  void handle(const std::string & text)
  {
    if (conversation_->pending() &&
      std::chrono::duration<double>(std::chrono::steady_clock::now() - asked_at_).count() > question_timeout_)
    {
      conversation_->cancelPending();  // stale question: treat the line as a new command
    }
    if (!conversation_->pending()) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        translator_->setExtraNames(zone_names_);
      }
      translator_->setObjects(currentObjects());
    }
    RCLCPP_INFO(get_logger(), "operator: %s", text.c_str());
    auto [reply, res] = conversation_->handle(text);
    if (res.kind == "ask") {
      asked_at_ = std::chrono::steady_clock::now();
    }
    std_msgs::msg::String status;
    status.data = res.toJson().dump();
    status_pub_->publish(status);
    if (res.kind == "goal" && publish_goal_) {
      RCLCPP_INFO(get_logger(), "goal: %s (%.2f s)", res.goal.c_str(), res.seconds);
      std_msgs::msg::String goal;
      goal.data = res.goal;
      goal_pub_->publish(goal);
    }
    if (!reply.empty()) {
      say(reply);
    }
  }

  void say(const std::string & text)
  {
    RCLCPP_INFO(get_logger(), "reply: %s", text.c_str());
    std_msgs::msg::String msg;
    msg.data = text;
    reply_pub_->publish(msg);
  }

  pluginlib::ClassLoader<LlmBackend> loader_;   // must outlive backend_
  std::shared_ptr<LlmBackend> backend_;
  std::string backend_name_, language_, domain_file_, problem_file_, nl_config_, synonyms_file_;
  double question_timeout_ = 60.0;
  bool publish_goal_ = true;
  NlSpec spec_;
  std::unique_ptr<Translator> translator_;
  std::unique_ptr<Conversation> conversation_;
  std::chrono::steady_clock::time_point asked_at_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr reply_pub_, goal_pub_, status_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_, zones_sub_;
  std::string zone_name_format_;
  std::map<std::string, std::vector<std::string>> zone_names_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr domain_cli_, problem_cli_;

  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<std::string> queue_;
  bool stop_ = false;
  std::thread worker_;
};

}  // namespace robot_planner::nl

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robot_planner::nl::NlGoalNode>();
  node->start();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
