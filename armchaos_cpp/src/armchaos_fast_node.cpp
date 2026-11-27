// armchaos_fast: relay /joint_states_raw -> /joint_states_chaos through the stream faults, in C++.
// Parameters:
//   source, out        topics (defaults /joint_states, /joint_states_chaos: the same as the Python armchaos)
//   faults             string array, one entry per fault: "at,for,name[,key=value...]", e.g. "2,6,freeze" or
//                      "1,5,spoof,joint=shoulder_pan_joint,offset=7"
//   lead               healthy seconds before scenario time 0 (default 0)
//   linger             seconds of clean relaying after the last fault ends before exiting (default 6)
//   max_duration       hard guard: exit after this many seconds in total (default 600)
//   controller_manager the controller_manager namespace for the `deactivate` fault (default /controller_manager)
// `deactivate,controller=NAME` switches the controller off through controller_manager and back on when the fault ends.
// Safety: a controller it switched off is always switched back on, on the end of the scenario, Ctrl-C, SIGTERM or
// the max_duration guard (blocking, with retries); if it cannot be restored the exit code is 3.
#include <chrono>
#include <csignal>
#include <cstdio>
#include <set>
#include <sstream>

#include "armchaos_cpp/core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

static volatile std::sig_atomic_t g_signal = 0;
static void on_signal(int s) { g_signal = s; }

using armchaos::Sample;
using SwitchController = controller_manager_msgs::srv::SwitchController;

static std::vector<std::string> split(const std::string & s, char d) {
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string t;
  while (std::getline(ss, t, d)) out.push_back(t);
  return out;
}

class Relay : public rclcpp::Node {
 public:
  Relay() : Node("armchaos_fast") {
    auto source = declare_parameter<std::string>("source", "/joint_states");
    auto out = declare_parameter<std::string>("out", "/joint_states_chaos");
    auto faults = declare_parameter<std::vector<std::string>>("faults", std::vector<std::string>{});
    lead_ = declare_parameter<double>("lead", 0.0);
    linger_ = declare_parameter<double>("linger", 6.0);
    max_duration_ = declare_parameter<double>("max_duration", 600.0);
    cm_ = declare_parameter<std::string>("controller_manager", "/controller_manager");
    while (cm_.size() > 1 && cm_.back() == '/') cm_.pop_back();
    sw_ = create_client<SwitchController>(cm_ + "/switch_controller");
    if (faults.empty()) throw std::invalid_argument("parameter 'faults' is empty, e.g. -p faults:=\"['2,6,freeze']\"");
    for (auto & f : faults) {
      auto tok = split(f, ',');
      if (tok.size() < 3) throw std::invalid_argument("fault '" + f + "' must be at,for,name[,key=value...]");
      armchaos::Params p;
      for (size_t i = 3; i < tok.size(); ++i) {
        auto e = tok[i].find('=');
        if (e == std::string::npos) throw std::invalid_argument("bad parameter '" + tok[i] + "' in '" + f + "'");
        p[tok[i].substr(0, e)] = tok[i].substr(e + 1);
      }
      engine_.add(std::stod(tok[0]), std::stod(tok[1]), armchaos::make_fault(tok[2], p));
      labels_.push_back(f);
    }
    t0_ = std::chrono::steady_clock::now();
    pub_ = create_publisher<sensor_msgs::msg::JointState>(out, rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::JointState>(source, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
          Sample s;
          s.names = m->name;
          s.pos = {m->position.begin(), m->position.end()};
          s.vel = {m->velocity.begin(), m->velocity.end()};
          s.eff = {m->effort.begin(), m->effort.end()};
          s.has_stamp = true; s.sec = m->header.stamp.sec; s.nsec = m->header.stamp.nanosec;
          try {
            emit(engine_.process(now_s(), s));
          } catch (const std::exception & e) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "fault failed, sample dropped: %s", e.what());
          }
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() { tick(); });
  }

 public:
  bool done = false;
  // Blocking: switch back on every controller still off. Returns the ones that could not be restored.
  std::vector<std::string> restore_all(rclcpp::Executor & exec) {
    std::vector<std::string> failed;
    for (auto c : std::vector<std::string>(off_.begin(), off_.end())) {
      bool ok = false;
      for (int k = 0; k < 3 && !ok; ++k) {
        if (!sw_->wait_for_service(std::chrono::seconds(3))) continue;
        auto fut = call(c, true);
        if (exec.spin_until_future_complete(fut, std::chrono::seconds(8)) == rclcpp::FutureReturnCode::SUCCESS)
          ok = fut.get()->ok;
      }
      if (ok) { off_.erase(c); std::printf("restored controller %s\n", c.c_str()); }
      else failed.push_back(c);
      std::fflush(stdout);
    }
    return failed;
  }

 private:
  std::shared_future<SwitchController::Response::SharedPtr> call(const std::string & c, bool activate) {
    auto req = std::make_shared<SwitchController::Request>();
    (activate ? req->activate_controllers : req->deactivate_controllers).push_back(c);
    req->strictness = SwitchController::Request::BEST_EFFORT;
    req->activate_asap = true;
    req->timeout.sec = 5;
    return sw_->async_send_request(req).future.share();
  }
  void switch_to(const std::string & c, bool activate) {
    if (!activate) off_.insert(c);               // remembered from the request, so a lost reply still gets restored
    if (!sw_->service_is_ready()) { RCLCPP_ERROR(get_logger(), "%s/switch_controller is not available", cm_.c_str()); return; }
    auto req = std::make_shared<SwitchController::Request>();
    (activate ? req->activate_controllers : req->deactivate_controllers).push_back(c);
    req->strictness = SwitchController::Request::BEST_EFFORT;
    req->activate_asap = true;
    req->timeout.sec = 5;
    sw_->async_send_request(req, [this, c, activate](rclcpp::Client<SwitchController>::SharedFuture f) {
      bool ok = f.get()->ok;
      if (activate && ok) off_.erase(c);
      else if (!ok) RCLCPP_ERROR(get_logger(), "switching %s %s was refused", c.c_str(), activate ? "on" : "off");
    });
  }
  double elapsed() const { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0_).count(); }
  double now_s() const { return elapsed() - lead_; }
  void emit(const std::vector<Sample> & v) {
    for (auto & s : v) {
      sensor_msgs::msg::JointState m;
      m.name = s.names;
      m.position = {s.pos.begin(), s.pos.end()};
      m.velocity = {s.vel.begin(), s.vel.end()};
      m.effort = {s.eff.begin(), s.eff.end()};
      if (s.has_stamp) { m.header.stamp.sec = s.sec; m.header.stamp.nanosec = s.nsec; }
      else m.header.stamp = now();
      pub_->publish(m);
    }
  }
  void tick() {
    const double t = now_s();
    if (g_signal) { std::printf("stopping (signal %d)\n", (int)g_signal); std::fflush(stdout); done = true; return; }
    if (elapsed() > max_duration_) { std::printf("stopping (max-duration)\n"); std::fflush(stdout); done = true; return; }
    auto [started, stopped] = engine_.update_faults(t);
    for (auto * f : started) {
      std::printf("t=%5.1fs START %s\n", t, f->name());
      if (f->controller()) switch_to(*f->controller(), false);
    }
    for (auto * f : stopped) {
      std::printf("t=%5.1fs STOP  %s\n", t, f->name());
      if (f->controller()) switch_to(*f->controller(), true);
    }
    std::fflush(stdout);
    try { emit(engine_.tick(t)); } catch (const std::exception & e) { RCLCPP_ERROR(get_logger(), "%s", e.what()); }
    if (t > engine_.end() + 0.5 + linger_) done = true;
  }
  armchaos::Engine engine_;
  std::vector<std::string> labels_;
  double lead_, linger_, max_duration_;
  std::string cm_;
  std::set<std::string> off_;
  rclcpp::Client<SwitchController>::SharedPtr sw_;
  std::chrono::steady_clock::time_point t0_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);   // we handle SIGINT/SIGTERM ourselves
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  int code = 0;
  try {
    auto node = std::make_shared<Relay>();
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    while (rclcpp::ok() && !node->done) exec.spin_some(std::chrono::milliseconds(20));
    auto failed = node->restore_all(exec);
    for (auto & c : failed) std::fprintf(stderr, "armchaos_fast: could NOT restore controller %s\n", c.c_str());
    if (!failed.empty()) code = 3;
    else if (g_signal) code = 128 + g_signal;
  } catch (const std::exception & e) {
    std::fprintf(stderr, "armchaos_fast: %s\n", e.what());
    code = 2;
  }
  rclcpp::shutdown();
  return code;
}
