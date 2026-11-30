#include "usv_fcu_bridge/thrust_controller.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace usv_fcu_bridge
{
namespace
{
bool fresh(int64_t stamp, int64_t now, double timeout)//判断时间戳是否有效且在范围内
{
  return stamp > 0 && stamp <= now && static_cast<double>(now - stamp) * 1e-9 < timeout;
}

bool finite(const geometry_msgs::msg::Vector3 & v)//判断向量是否有限
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
}  // namespace

bool validateFcuModeContract(std::string_view mode, const std::vector<std::string> & modes)
{//验证fcu模式合约（mode 当前FCU模式，modes是FCU接受的模式）
  if (mode == "mavros_guided_vel") {
    return modes.size() == 1 && modes.front() == "GUIDED";
  }
  if (mode == "mavros_rc_thrust") {
    return modes.size() == 1 && modes.front() == "MANUAL";
  }
  return mode == "vrx_thrust" && (modes.empty() || (modes.size() == 1 && modes.front() == "SIM"));
}

VrxThrust::VrxThrust(ThrustConfig config)
: config_(config)
{//反动力学模型的配置和校验,检查 10 个模型与控制参数
  const auto & c = config_;
  const std::array<double, 10> values{
    c.d_thruster, c.xu, c.xuu, c.nr, c.nrr, c.max_forward, c.max_reverse, c.max_rate, c.kp_u, c.kp_r};
  if (!std::all_of(values.begin(), values.end(), [](double v) {return std::isfinite(v);}) ||
    c.d_thruster <= 0.0 || c.max_forward <= 0.0 || c.max_reverse <= 0.0 ||
    c.max_rate <= 0.0 || c.kp_u < 0.0 || c.kp_r < 0.0)
  {
    throw std::invalid_argument("Invalid inverse-dynamics configuration");
  }
}

///速度控制（u_cmd 前向速度命令，r_cmd 角速度命令，u_meas 实际前向速度，r_meas 实际角速度） 
Thrust VrxThrust::allocate(double u_cmd, double r_cmd, double u_meas, double r_meas, double dt)
{/
  const auto & c = config_;
  const double force = std::abs(c.xu) * u_cmd + std::abs(c.xuu) * u_cmd * std::abs(u_cmd) +
    c.kp_u * (u_cmd - u_meas);
  const double torque = std::abs(c.nr) * r_cmd + std::abs(c.nrr) * r_cmd * std::abs(r_cmd) +
    c.kp_r * (r_cmd - r_meas);
  if (!std::isfinite(force) || !std::isfinite(torque) ||
    !std::isfinite(torque / c.d_thruster) || !std::isfinite(dt) || dt <= 0.0)
  {
    reset();
    return last_;
  }
  const double delta = c.max_rate * dt;
  const auto limit = [&c, delta](double target, double last) {
      return std::clamp(target, std::max(-c.max_reverse, last - delta),
                     std::min(c.max_forward, last + delta));
    };
  const double differential = torque / c.d_thruster;
  last_.left = limit(force / 2.0 - differential / 2.0, last_.left);
  last_.right = limit(force / 2.0 + differential / 2.0, last_.right);
  return last_;
}

//故障/超时恢复后避免基于旧推力做变化率限幅
void VrxThrust::reset()
{
  last_ = {};
}

ThrustController::ThrustController(ThrustBackend & backend, const ThrustConfig & config)
: backend_(backend), cmd_timeout_(config.cmd_timeout), odom_timeout_(config.odom_timeout)
{
  if (!std::isfinite(cmd_timeout_) || cmd_timeout_ <= 0.0 ||
    !std::isfinite(odom_timeout_) || odom_timeout_ <= 0.0)
  {
    throw std::invalid_argument("Invalid watchdog timeouts");
  }
}

bool ThrustController::setCommand(const geometry_msgs::msg::TwistStamped & cmd, int64_t now)
{
  const auto & stamp = cmd.header.stamp;
  const int64_t time = static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
  if (cmd.header.frame_id != "base_link" || stamp.sec < 0 || stamp.nanosec >= 1000000000 ||
    !finite(cmd.twist.linear) || !finite(cmd.twist.angular) || !fresh(time, now, cmd_timeout_))
  {
    command_.reset();
    backend_.reset();
    return false;
  }
  command_ = Sample{time, cmd.twist.linear.x, cmd.twist.angular.z};
  return true;
}

bool ThrustController::setOdometry(double u, double r, int64_t stamp, int64_t now)
{
  if (!std::isfinite(u) || !std::isfinite(r) || !fresh(stamp, now, odom_timeout_)) {
    odom_.reset();
    backend_.reset();
    return false;
  }
  odom_ = Sample{stamp, u, r};
  return true;
}

Thrust ThrustController::update(int64_t now, double dt)
{
  if (!command_ || !odom_ || !fresh(command_->stamp, now, cmd_timeout_) ||
    !fresh(odom_->stamp, now, odom_timeout_))
  {
    backend_.reset();
    return {};
  }
  return backend_.allocate(command_->u, command_->r, odom_->u, odom_->r, dt);
}
}  // namespace usv_fcu_bridge
