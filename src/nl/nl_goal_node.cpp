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
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <algorithm>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nlohmann/json.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "robot_planner/nl/llm_backend.hpp"
#include "robot_planner/nl/talk.hpp"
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

std::string joinWords(const std::vector<std::string> & v, const std::string & sep)
{
  std::string out;
  for (std::size_t i = 0; i < v.size(); ++i) {
    out += (i ? sep : "") + v[i];
  }
  return out;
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
    // false: no few-shot examples in the prompt (a model fine-tuned on the nl_prompt
    // format works zero-shot; the examples only cost prompt tokens there).
    few_shot_ = declare_parameter<bool>("few_shot", true);
    synonyms_file_ = expandUser(declare_parameter<std::string>("synonyms_file",
        "~/.ros/robot_planner/nl_synonyms.json"));
    // Every phrase and what became of it, one JSON line each (training data from real use).
    log_file_ = expandUser(declare_parameter<std::string>("nl_log_file", "~/.ros/robot_planner/nl_log.jsonl"));
    const auto domain_service = declare_parameter<std::string>("domain_service", "/pddl/get_domain");
    const auto problem_service = declare_parameter<std::string>("problem_service", "/pddl/get_problem");
    question_timeout_ = declare_parameter<double>("question_timeout", 60.0);
    // Exit (code 75) when the LLM backend cannot be set up, so that a supervisor
    // (systemd Restart=on-failure) retries later. Default false: under a launch file the
    // node stays up without an LLM, as before.
    exit_on_setup_failure_ = declare_parameter<bool>("exit_on_setup_failure", false);
    publish_goal_ = declare_parameter<bool>("publish_goal", true);
    // Phrases that are not tasks: facts (charge, place, task, abilities, places) or a free reply.
    free_talk_ = declare_parameter<bool>("free_talk", true);
    talk_max_tokens_ = static_cast<int>(declare_parameter<int>("talk_max_tokens", 160));
    talk_history_ = static_cast<std::size_t>(declare_parameter<int>("talk_history", 4));
    talk_history_timeout_ = declare_parameter<double>("talk_history_timeout", 600.0);
    robot_name_ = declare_parameter<std::string>("robot_name", "");
    // Minutes east of UTC for the robot's clock answers; < -1440 = the system time zone.
    utc_offset_min_ = static_cast<int>(declare_parameter<int>("utc_offset_minutes", -10000));
    battery_timeout_ = declare_parameter<double>("battery_timeout", 30.0);
    const auto battery_topic = declare_parameter<std::string>("battery_topic", "");
    if (!battery_topic.empty()) {
      battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
        battery_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::BatteryState::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(facts_mutex_);
          battery_ = *msg;
          battery_at_ = std::chrono::steady_clock::now();
        });
    }
    // Map problem (mapannotator): (connected a b) between zones, filtered out of the
    // planner's problem when the domain has no such predicate.
    const auto map_pddl_topic = declare_parameter<std::string>("map_pddl_topic", "/pddl/map");
    if (!map_pddl_topic.empty()) {
      map_pddl_sub_ = create_subscription<std_msgs::msg::String>(
        map_pddl_topic, rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(facts_mutex_);
          map_pddl_ = msg->data;
        });
    }
    const auto goal_status_topic = declare_parameter<std::string>("goal_status_topic",
        "/robot_planner/goal_status");
    if (!goal_status_topic.empty()) {
      goal_status_sub_ = create_subscription<std_msgs::msg::String>(
        goal_status_topic, 10, [this](std_msgs::msg::String::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(facts_mutex_);
          task_status_ = msg->data;
        });
    }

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
      if (!few_shot_) {
        spec_.examples.clear();
      }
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
    conversation_->setOtherHandler([this](const std::string & text, bool facts_only) {
        return otherReply(text, facts_only);
      });
  }

  void run()
  {
    try {
      setup();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "nl_goal setup failed: %s", e.what());
      if (exit_on_setup_failure_) {
        RCLCPP_FATAL(get_logger(), "exit_on_setup_failure: exiting with code %d", kSetupFailureExit);
        exit_code_ = kSetupFailureExit;
        rclcpp::shutdown();
      }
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
    logPhrase(text, res, reply);
  }

  void logPhrase(const std::string & text, const Result & res, const std::string & reply)
  {
    if (log_file_.empty()) {
      return;
    }
    try {
      const std::filesystem::path path(log_file_);
      if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path());
      }
      auto j = res.toJson();
      j["text"] = text;
      j["reply"] = reply;
      j["time"] = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
      std::ofstream(log_file_, std::ios::app) << j.dump() << "\n";
    } catch (const std::exception & e) {
      RCLCPP_WARN_ONCE(get_logger(), "cannot write %s: %s", log_file_.c_str(), e.what());
    }
  }

  // goal_gateway status "state: detail" -> still running?
  static bool taskActive(const std::string & status)
  {
    const auto state = status.substr(0, status.find(':'));
    return state == "submitted" || state == "accepted" || state == "planned";
  }

  RobotFacts facts(const std::string & text)
  {
    RobotFacts f;
    f.name = robot_name_;
    const auto now = std::chrono::system_clock::now();
    const auto [date, time] = dateTimeText(
      std::chrono::duration_cast<std::chrono::seconds>(now.time_since_epoch()).count(), utc_offset_min_,
      language_);
    f.date = date;
    f.time = time;
    f.battery_configured = static_cast<bool>(battery_sub_);
    {
      std::lock_guard<std::mutex> lock(facts_mutex_);
      if (battery_ && std::chrono::duration<double>(std::chrono::steady_clock::now() - battery_at_).count() <
        battery_timeout_)
      {
        double p = battery_->percentage;
        if (std::isfinite(p)) {
          f.battery_percent = p <= 1.0 ? p * 100.0 : p;
        }
        using BS = sensor_msgs::msg::BatteryState;
        if (battery_->power_supply_status != BS::POWER_SUPPLY_STATUS_UNKNOWN) {
          f.charging = battery_->power_supply_status == BS::POWER_SUPPLY_STATUS_CHARGING;
        }
      }
      f.task = task_status_;
      f.task_active = taskActive(task_status_);
    }
    f.abilities = describeActions(translator_->domain().actions, translator_->spec().actions, language_);
    f.places = translator_->namesOfType("location");
    // Everything the planner's problem knows: where the robot is, people, visited zones...
    std::set<std::string> robots;
    // The robot itself reads "робот"/"robot" (its object id is often just "robot1").
    const auto name = [this, &robots](const std::string & o) {
        return robots.count(o) ? std::string(language_ == "en" ? "robot" : "робот") :
               translator_->displayName(o);
      };
    const auto & predicates = translator_->spec().predicates;
    std::vector<Fact> init;
    std::string place_id;
    if (auto problem = callTrigger(problem_cli_, 1.0)) {
      for (const auto & [o, t] : parseProblemObjects(*problem)) {
        if (toLower(t) == "robot") {
          robots.insert(toLower(o));
        }
      }
      init = parseProblemInit(*problem);
    }
    for (const auto & fact : init) {
      if (fact.size() == 3 && fact[0] == "at" && robots.count(fact[1]) && !f.place) {
        f.place = name(fact[2]);
        place_id = fact[2];
      }
      f.world.push_back(renderFact(fact, name, predicates, language_));
    }
    // Zone connectivity from the map problem.
    std::map<std::string, std::vector<std::string>> next;
    {
      std::string map_text;
      {
        std::lock_guard<std::mutex> lock(facts_mutex_);
        map_text = map_pddl_;
      }
      if (!map_text.empty()) {
        try {
          for (const auto & fact : parseProblemInit(map_text)) {
            if (fact.size() == 3 && fact[0] == "connected") {
              auto & lst = next[fact[1]];
              const auto n = name(fact[2]);
              if (std::find(lst.begin(), lst.end(), n) == lst.end()) {
                lst.push_back(n);
              }
            }
          }
        } catch (const std::exception & e) {
          RCLCPP_WARN(get_logger(), "bad map PDDL: %s", e.what());
        }
      }
    }
    if (auto it = next.find(place_id); it != next.end()) {
      f.place_neighbors = it->second;
    }
    {
      std::set<std::pair<std::string, std::string>> pairs;
      for (const auto & [a, ns] : next) {
        for (const auto & n : ns) {
          const auto an = name(a);
          pairs.insert(an < n ? std::make_pair(an, n) : std::make_pair(n, an));
        }
      }
      for (const auto & [a, b] : pairs) {
        f.links.push_back(a + " — " + b);
      }
    }
    for (const auto & o : translator_->mentionedObjects(text)) {
      if (robots.count(o) || translator_->typeOf(o) == "robot") {
        continue;
      }
      std::vector<std::string> about;
      if (translator_->domain().isSubtype(translator_->typeOf(o), "location")) {
        about.push_back(language_ == "en" ? "\"" + name(o) + "\" is a place on the map" :
                        "«" + name(o) + "» — место на карте");
        auto it = next.find(o);
        f.neighbors.emplace_back(name(o), it == next.end() ? std::vector<std::string>{} : it->second);
        if (it != next.end() && !it->second.empty()) {
          about.push_back((language_ == "en" ? "next to it: " : "рядом: ") + joinWords(it->second, ", "));
        }
      }
      for (const auto & fact : init) {
        if (std::find(fact.begin() + 1, fact.end(), o) != fact.end()) {
          about.push_back(renderFact(fact, name, predicates, language_));
        }
      }
      f.mentioned.emplace_back(name(o), about);
    }
    return f;
  }

  std::string otherReply(const std::string & text, bool facts_only)
  {
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - talk_at_).count() > talk_history_timeout_) {
      history_.clear();  // a new conversation
    }
    const auto f = facts(text);
    std::string reply;
    if (auto answer = factAnswer(text, f, language_)) {
      reply = *answer;
    } else if (!free_talk_ || facts_only) {
      return {};
    } else {
      try {
        const std::vector<std::pair<std::string, std::string>> h(history_.begin(), history_.end());
        const auto gen = backend_->generate(talkPrompt(text, f, language_, h), "", talk_max_tokens_);
        RCLCPP_INFO(get_logger(), "talk (%.2f s): %s", gen.seconds, gen.text.c_str());
        reply = cleanReply(gen.text);
      } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "free reply failed: %s", e.what());
        return {};
      }
    }
    if (talk_history_ > 0 && !reply.empty()) {
      history_.emplace_back(text, reply);
      while (history_.size() > talk_history_) {
        history_.pop_front();
      }
      talk_at_ = now;
    }
    return reply;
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
  bool few_shot_{true};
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

  bool free_talk_ = true;
  int talk_max_tokens_ = 160;
  std::size_t talk_history_ = 4;
  double talk_history_timeout_ = 600.0;
  std::string robot_name_;
  int utc_offset_min_ = -10000;
  std::deque<std::pair<std::string, std::string>> history_;  // worker thread only
  std::chrono::steady_clock::time_point talk_at_;
  double battery_timeout_ = 30.0;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr goal_status_sub_;
  std::mutex facts_mutex_;
  std::optional<sensor_msgs::msg::BatteryState> battery_;
  std::chrono::steady_clock::time_point battery_at_;
  std::string task_status_;
  std::string log_file_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr map_pddl_sub_;
  std::string map_pddl_;

  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<std::string> queue_;
  bool stop_ = false;
  bool exit_on_setup_failure_ = false;
  std::atomic<int> exit_code_{0};

public:
  static constexpr int kSetupFailureExit = 75;  // EX_TEMPFAIL
  int exitCode() const {return exit_code_.load();}

private:
  std::thread worker_;
};

}  // namespace robot_planner::nl

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robot_planner::nl::NlGoalNode>();
  node->start();
  rclcpp::spin(node);
  const int code = node->exitCode();
  rclcpp::shutdown();
  return code;
}
