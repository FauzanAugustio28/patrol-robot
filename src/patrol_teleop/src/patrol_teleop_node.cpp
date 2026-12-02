#include <chrono>
#include <csignal>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "input.h"

using namespace std::chrono_literals;

namespace {

constexpr double kPi = 3.14159265358979323846;
volatile sig_atomic_t g_sigExit = 0;

void onExitSignal(int)
{
  g_sigExit = 1;
}

void installExitSignals()
{
  struct sigaction sa{};
  sa.sa_handler = onExitSignal;
  sigemptyset(&sa.sa_mask);
  sigaction(SIGINT,  &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  sigaction(SIGHUP,  &sa, nullptr);
}

} // namespace

class PatrolTeleop : public rclcpp::Node
{
public:
  PatrolTeleop() : Node("patrol_teleop")
  {
    // Harus SAMA dengan parameter patrol_bridge, karena Twist dikonversi balik ke -1..+1 di sana.
    const double radius = declare_parameter<double>("wheel_radius", 0.05);
    track_              = declare_parameter<double>("track_width", 0.30);
    const double rpm    = declare_parameter<double>("rpm_target", 100.0);
    if (radius <= 0.0 || track_ <= 0.0 || rpm <= 0.0) {
      RCLCPP_FATAL(get_logger(), "Parameter wheel_radius, track_width, dan rpm_target harus > 0");
      throw std::invalid_argument("invalid kinematics parameter");
    }
    v_max_ = rpm * 2.0 * kPi * radius / 60.0;

    const std::string manual_dev = declare_parameter<std::string>("manual_dev", "/dev/input/js0");
    const int manual_x = declare_parameter<int>("manual_x", 0);
    const int manual_y = declare_parameter<int>("manual_y", 1);
    const int btn_man  = declare_parameter<int>("btn_manual", 5);   // R1
    const int btn_aut  = declare_parameter<int>("btn_auto", 7);     // R2
    if (manual_dev.empty() || manual_x < 0 || manual_y < 0 || manual_x == manual_y ||
        btn_man < 0 || btn_aut < 0 || btn_man == btn_aut) {
      RCLCPP_FATAL(get_logger(), "Konfigurasi parameter input manual tidak valid");
      throw std::invalid_argument("invalid manual input parameter");
    }
    input_.configureManual(manual_dev, manual_x, manual_y, btn_man, btn_aut);

    cmd_pub_    = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    auto_cli_   = create_client<std_srvs::srv::Trigger>("patrol/set_auto");
    manual_cli_ = create_client<std_srvs::srv::Trigger>("patrol/set_manual");

    timer_ = create_wall_timer(20ms, [this]() { tick(); });   // 50 Hz

    RCLCPP_INFO(get_logger(), "==========================================");
    RCLCPP_INFO(get_logger(), " Patrol Teleop (Mode Manual) Aktif");
    RCLCPP_INFO(get_logger(), " Device   : %s (axis X=%d, Y=%d)", manual_dev.c_str(), manual_x, manual_y);
    RCLCPP_INFO(get_logger(), " Tombol   : R1/btn=%d (MANUAL) | R2/btn=%d (AUTO)", btn_man, btn_aut);
    RCLCPP_INFO(get_logger(), " Keluar   : Ctrl+C");
    RCLCPP_INFO(get_logger(), "==========================================");
  }

  ~PatrolTeleop() override { input_.shutdown(); }

private:
  using SteadyClock = std::chrono::steady_clock;

  void tick()
  {
    const InputState in = input_.poll();
    if (g_sigExit) {
      cmd_pub_->publish(geometry_msgs::msg::Twist{});
      input_.shutdown();
      rclcpp::shutdown();
      return;
    }
    const auto now = SteadyClock::now();

    // Mode: panggil service sekali saat tombol baru ditekan (bridge menahan tombol 0,3 detik ke firmware).
    if (in.btnAuto   && !prev_auto_)   { callTrigger(auto_cli_); }
    if (in.btnManual && !prev_manual_) { callTrigger(manual_cli_); }
    prev_auto_   = in.btnAuto;
    prev_manual_ = in.btnManual;

    // Gerak: diterbitkan saat kontrol manual aktif; saat dilepas kirim nol 200 ms agar langsung berhenti.
    geometry_msgs::msg::Twist t;
    if (in.manualActive) {
      t.linear.x  = in.v * v_max_;
      t.angular.z = in.w * 2.0 * v_max_ / track_;
      cmd_pub_->publish(t);
      stop_until_ = now + 200ms;
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
        "[PUB /cmd_vel] Kontrol manual aktif -> lin=%.2f m/s, ang=%.2f rad/s",
        t.linear.x, t.angular.z);
    } else if (now < stop_until_) {
      cmd_pub_->publish(t);   // Twist nol
    }
  }

  void callTrigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr &c)
  {
    if (!c->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "Service mode belum siap (patrol_bridge sudah jalan?)");
      return;
    }
    c->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  }

  Input input_;
  double track_, v_max_;
  bool prev_auto_ = false, prev_manual_ = false;
  SteadyClock::time_point stop_until_{};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr auto_cli_, manual_cli_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  installExitSignals();
  rclcpp::spin(std::make_shared<PatrolTeleop>());
  if (rclcpp::ok()) { rclcpp::shutdown(); }
  return 0;
}
