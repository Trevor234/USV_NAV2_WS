#pragma once

#include <Eigen/Dense>

#include <memory>

#include "usv_nmpc_controller/nmpc_constants.hpp"
#include "usv_nmpc_controller/usv_model_dynamic.hpp"

namespace usv_nmpc_controller
{

struct SolveResult
{
  int status = -1;
  bool ok = false;
  bool finite = false;
  double solver_time_ms = 0.0;
  Eigen::Matrix<double, 6, kNmpcN + 1> x = Eigen::Matrix<double, 6, kNmpcN + 1>::Zero();
  Eigen::Matrix<double, 2, kNmpcN> u = Eigen::Matrix<double, 2, kNmpcN>::Zero();
};

class AcadosDynamicBackend
{
public:
  explicit AcadosDynamicBackend(
    const HydroParams & hydro,
    double t_min,
    double t_max,
    double dt_max);
  ~AcadosDynamicBackend();

  AcadosDynamicBackend(const AcadosDynamicBackend &) = delete;
  AcadosDynamicBackend & operator=(const AcadosDynamicBackend &) = delete;

  void set_anchor(const Eigen::Vector2d & anchor);
  void update_cost_weights(double q_ct, double q_psi, double rd);
  void update_hydro_params(const HydroParams & hydro);
  void reset_warm_start();

  bool solve(
    const Eigen::Ref<const Eigen::VectorXd> & x0,
    const Eigen::Ref<const Eigen::MatrixXd> & reference,
    const Eigen::Ref<const Eigen::MatrixXd> & stage_residuals,
    const Eigen::Ref<const Eigen::VectorXd> & path_tangent,
    SolveResult * out,
    double stage0_dt_s = kNmpcDt,
    bool ignore_warm_start = false);

  void accept_candidate(const SolveResult & candidate, double dt_ctrl = kNmpcDt);

  const Eigen::Matrix<double, 6, kNmpcN + 1> & get_warm_x() const;
  const Eigen::Matrix<double, 2, kNmpcN> & get_warm_u() const;
  const Eigen::Matrix<double, kPGSize, 1> & current_p_global() const;
  bool has_warm_start() const;
  const Eigen::Vector2d & anchor() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace usv_nmpc_controller
