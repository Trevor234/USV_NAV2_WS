#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"

namespace usv_fcu_bridge
{
bool validateFcuModeContract(std::string_view output_mode, const std::vector<std::string> & modes);

struct Thrust
{
  double left{0.0};
  double right{0.0};
};

struct ThrustConfig
{
  double d_thruster;
  double xu;
  double xuu;
  double nr;
  double nrr;
  double max_forward;
  double max_reverse;
  double max_rate;
  double kp_u;
  double kp_r;
  double cmd_timeout;
  double odom_timeout;
};

class ThrustBackend
{
public:
  virtual ~ThrustBackend() = default;
  virtual Thrust allocate(double u_cmd, double r_cmd, double u_meas, double r_meas, double dt) = 0;
  virtual void reset() = 0;
};

class VrxThrust final : public ThrustBackend
{
public:
  explicit VrxThrust(ThrustConfig config);
  Thrust allocate(double u_cmd, double r_cmd, double u_meas, double r_meas, double dt) override;
  void reset() override;

private:
  ThrustConfig config_;
  Thrust last_;
};

class ThrustController
{
public:
  ThrustController(ThrustBackend & backend, const ThrustConfig & config);
  bool setCommand(const geometry_msgs::msg::TwistStamped & cmd, int64_t now_ns);
  bool setOdometry(double u, double r, int64_t stamp_ns, int64_t now_ns);
  Thrust update(int64_t now_ns, double dt);

private:
  struct Sample
  {
    int64_t stamp;
    double u;
    double r;
  };
  ThrustBackend & backend_;
  std::optional<Sample> command_;
  std::optional<Sample> odom_;
  double cmd_timeout_;
  double odom_timeout_;
};
}  // namespace usv_fcu_bridge
