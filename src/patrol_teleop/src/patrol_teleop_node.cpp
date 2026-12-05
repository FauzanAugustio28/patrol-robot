#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "input.hpp"

using namespace std::chrono_literals;

namespace
{

constexpr double kPi = 3.14159265358979323846;
volatile sig_atomic_t g_sigExit = 0;

bool isPositive(double v) noexcept {return std::isfinite(v) && v > 0.0;}
void onExitSignal(int) {g_sigExit = 1;}

void installExitSignals()
{
  struct sigaction sa{};
  sa.sa_handler = onExitSignal;
  sigemptyset(&sa.sa_mask);
  for (int sig : {SIGINT, SIGTERM, SIGHUP}) {
    sigaction(sig, &sa, nullptr);
  }
}

}  // namespace

class PatrolTeleop : public rclcpp::Node
{
public:
  PatrolTeleop()
  : Node("patrol_teleop")
  {
    // Must match patrol_bridge kinematics because Twist is normalized back to [-1, +1] there.
    const double radius = declare_parameter<double>("wheel_radius", 0.05);
    track_ = declare_parameter<double>("track_width", 0.30);
    const double rpm = declare_parameter<double>("rpm_target", 100.0);
    if (!isPositive(radius) || !isPositive(track_) || !isPositive(rpm)) {
      RCLCPP_FATAL(get_logger(), "Parameter wheel_radius, track_width, dan rpm_target harus > 0");
      throw std::invalid_argument("invalid kinematics parameter");
    }
    v_max_ = rpm * 2.0 * kPi * radius / 60.0;

    InputConfig cfg;
    cfg.dev = declare_parameter<std::string>("manual_dev", "auto");
    cfg.axis_x = declare_parameter<int>("manual_x", 0);
    cfg.axis_y = declare_parameter<int>("manual_y", 1);
    cfg.btn_manual = declare_parameter<int>("btn_manual", 5);
    cfg.btn_auto = declare_parameter<int>("btn_auto", 7);
    const double deadzone = declare_parameter<double>("deadzone", 0.12);
    cfg.invert_x = declare_parameter<bool>("invert_x", true);
    cfg.invert_y = declare_parameter<bool>("invert_y", true);

    if (cfg.dev.empty() || cfg.axis_x < 0 || cfg.axis_y < 0 || cfg.axis_x == cfg.axis_y ||
      cfg.btn_manual < 0 || cfg.btn_auto < 0 || cfg.btn_manual == cfg.btn_auto ||
      !std::isfinite(deadzone) || deadzone < 0.0 || deadzone >= 0.95)
    {
      RCLCPP_FATAL(get_logger(), "Konfigurasi parameter input manual tidak valid");
      throw std::invalid_argument("invalid manual input parameter");
    }
    cfg.deadzone = static_cast<float>(deadzone);
    dev_cfg_ = cfg.dev;
    input_.configureManual(cfg);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    auto_cli_ = create_client<std_srvs::srv::Trigger>("patrol/set_auto");
    manual_cli_ = create_client<std_srvs::srv::Trigger>("patrol/set_manual");
    timer_ = create_wall_timer(20ms, [this]() {tick();});

    RCLCPP_INFO(
      get_logger(),
      "Patrol Teleop aktif | dev=%s (X=%d, Y=%d, dz=%.2f) | MANUAL=btn%d, AUTO=btn%d",
      cfg.dev.c_str(), cfg.axis_x, cfg.axis_y, deadzone, cfg.btn_manual, cfg.btn_auto);
  }

  ~PatrolTeleop() override {input_.shutdown();}

private:
  using SteadyClock = std::chrono::steady_clock;

  void logConnectionState(bool present, int err)
  {
    const bool perm_err = (err == EACCES || err == EPERM);
    const std::string & dev = input_.activeDevice().empty() ? dev_cfg_ : input_.activeDevice();
    if (!have_state_ || present != prev_present_) {
      if (present) {
        last_connected_label_ = dev + " (" + input_.deviceName() + ")";
        RCLCPP_INFO(get_logger(), "Kontroler terhubung: %s", last_connected_label_.c_str());
      } else if (have_state_) {
        RCLCPP_WARN(
          get_logger(),
          "Kontroler terputus: %s; stop aman (/cmd_vel=0, MANUAL) & menunggu sambungan ulang...",
          last_connected_label_.c_str());
      } else {
        RCLCPP_WARN(
          get_logger(),
          perm_err ? "Akses ke %s ditolak (cek grup 'input' / cgroup Docker)" :
          "Kontroler %s belum terhubung; menunggu sambungan...",
          dev.c_str());
      }
      have_state_ = true;
      prev_present_ = present;
      prev_err_ = err;
    } else if (!present && err != prev_err_) {
      if (perm_err) {
        RCLCPP_WARN(
          get_logger(), "Akses ke %s ditolak (cek grup 'input' / cgroup Docker)", dev.c_str());
      }
      prev_err_ = err;
    }
  }

  void tick()
  {
    if (g_sigExit) {
      cmd_pub_->publish(geometry_msgs::msg::Twist{});
      input_.shutdown();
      rclcpp::shutdown();
      return;
    }

    const bool was_present = have_state_ && prev_present_;
    const InputState in = input_.poll();
    logConnectionState(in.manualPresent, input_.lastOpenError());

    const auto now = SteadyClock::now();
    if (was_present && !in.manualPresent) {
      stop_until_ = now + 200ms;  // immediate zero-velocity failsafe burst on USB/BT disconnect
    }
    if (in.btnAuto && !prev_auto_) {callTrigger(auto_cli_);}
    if (in.btnManual && !prev_manual_) {callTrigger(manual_cli_);}
    prev_auto_ = in.btnAuto;
    prev_manual_ = in.btnManual;

    geometry_msgs::msg::Twist twist;
    if (in.manualActive) {
      twist.linear.x = in.v * v_max_;
      twist.angular.z = in.w * 2.0 * v_max_ / track_;
      cmd_pub_->publish(twist);
      stop_until_ = now + 200ms;
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 500, "[PUB /cmd_vel] lin=%.2f m/s, ang=%.2f rad/s",
        twist.linear.x, twist.angular.z);
    } else if (now < stop_until_) {
      cmd_pub_->publish(twist);
    }
  }

  void callTrigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client)
  {
    if (!client->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "Service mode belum siap (patrol_bridge sudah jalan?)");
      return;
    }
    client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  }

  Input input_;
  std::string dev_cfg_;
  std::string last_connected_label_;
  double track_ = 0.30;
  double v_max_ = 0.0;
  bool have_state_ = false;
  bool prev_present_ = false;
  bool prev_auto_ = false;
  bool prev_manual_ = false;
  int prev_err_ = 0;
  SteadyClock::time_point stop_until_{};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr auto_cli_, manual_cli_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  // Disable rclcpp's default signal handler so we can publish a zero Twist before shutting down.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  installExitSignals();
  rclcpp::spin(std::make_shared<PatrolTeleop>());
  if (rclcpp::ok()) {rclcpp::shutdown();}
  return 0;
}
