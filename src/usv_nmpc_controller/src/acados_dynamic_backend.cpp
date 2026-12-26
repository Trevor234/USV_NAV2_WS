#include "usv_nmpc_controller/acados_dynamic_backend.hpp"

#include <acados_c/ocp_nlp_interface.h>
#include "acados_solver_usv_dyn_nmpc.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>

static_assert(USV_DYN_NMPC_N == usv_nmpc_controller::kNmpcN, "dynamic codegen N mismatch");
static_assert(USV_DYN_NMPC_NX == 8, "dynamic codegen nx mismatch");
static_assert(USV_DYN_NMPC_NU == 2, "dynamic codegen nu mismatch");
static_assert(USV_DYN_NMPC_NP == 13, "dynamic codegen np mismatch");
static_assert(USV_DYN_NMPC_NP_GLOBAL == usv_nmpc_controller::kPGSize,
  "dynamic codegen np_global mismatch");

namespace usv_nmpc_controller
{

namespace
{

bool status_extractable(int status)
{
  return status == 0 || status == 2 || status == 7;
}

void validate_hydro(const HydroParams & hydro)
{
  const std::array<double, 19> values = {
    hydro.mass, hydro.Iz, hydro.xg, hydro.d_thruster,
    hydro.Xu_dot, hydro.Yv_dot, hydro.Yr_dot, hydro.Nv_dot, hydro.Nr_dot,
    hydro.Xu, hydro.Yv, hydro.Yr, hydro.Nv, hydro.Nr,
    hydro.Xuu, hydro.Yvv, hydro.Yrr, hydro.Nvv, hydro.Nrr
  };
  for (double value : values) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("dynamic backend hydro parameters must be finite");
    }
  }
  if (!(hydro.mass > 0.0) || !(hydro.Iz > 0.0)) {
    throw std::invalid_argument("dynamic backend requires positive mass and Iz");
  }
}

void write_hydro_to_p_global(
  const HydroParams & hydro,
  Eigen::Matrix<double, kPGSize, 1> & p_global)
{
  p_global[kPGOffsetHydro + 0] = hydro.mass;
  p_global[kPGOffsetHydro + 1] = hydro.Iz;
  p_global[kPGOffsetHydro + 2] = hydro.xg;
  p_global[kPGOffsetHydro + 3] = hydro.d_thruster;
  p_global[kPGOffsetHydro + 4] = hydro.Xu_dot;
  p_global[kPGOffsetHydro + 5] = hydro.Yv_dot;
  p_global[kPGOffsetHydro + 6] = hydro.Yr_dot;
  p_global[kPGOffsetHydro + 7] = hydro.Nv_dot;
  p_global[kPGOffsetHydro + 8] = hydro.Nr_dot;
  p_global[kPGOffsetHydro + 9] = hydro.Xu;
  p_global[kPGOffsetHydro + 10] = hydro.Yv;
  p_global[kPGOffsetHydro + 11] = hydro.Yr;
  p_global[kPGOffsetHydro + 12] = hydro.Nv;
  p_global[kPGOffsetHydro + 13] = hydro.Nr;
  p_global[kPGOffsetHydro + 14] = hydro.Xuu;
  p_global[kPGOffsetHydro + 15] = hydro.Yvv;
  p_global[kPGOffsetHydro + 16] = hydro.Yrr;
  p_global[kPGOffsetHydro + 17] = hydro.Nvv;
  p_global[kPGOffsetHydro + 18] = hydro.Nrr;
}

}  // namespace

struct AcadosDynamicBackend::Impl
{
  Impl(
    const HydroParams & hydro,
    double t_min_in,
    double t_max_in,
    double dt_max_in)
  : hydro_params(hydro), t_min(t_min_in), t_max(t_max_in), dt_max(dt_max_in)
  {
    if (!std::isfinite(t_min) || !std::isfinite(t_max) || !std::isfinite(dt_max) ||
      !(t_min <= 0.0) || !(t_max > 0.0) || !(dt_max > 0.0))
    {
      throw std::invalid_argument("dynamic backend requires T_min <= 0 < T_max and dT_max > 0");
    }
    validate_hydro(hydro_params);
    p_global = make_nominal_p_global(hydro_params);

    capsule = usv_dyn_nmpc_acados_create_capsule();
    if (capsule == nullptr) {
      throw std::runtime_error("usv_dyn_nmpc: acados_create_capsule returned null");
    }

    std::array<double, kNmpcN> time_steps;
    time_steps.fill(kNmpcDt);
    const int created = usv_dyn_nmpc_acados_create_with_discretization(
      capsule, kNmpcN, time_steps.data());
    if (created != 0) {
      usv_dyn_nmpc_acados_free_capsule(capsule);
      capsule = nullptr;
      throw std::runtime_error(
        "usv_dyn_nmpc: acados_create_with_discretization failed status=" +
        std::to_string(created));
    }

    try {
      config = usv_dyn_nmpc_acados_get_nlp_config(capsule);
      dims = usv_dyn_nmpc_acados_get_nlp_dims(capsule);
      nlp_in = usv_dyn_nmpc_acados_get_nlp_in(capsule);
      nlp_out = usv_dyn_nmpc_acados_get_nlp_out(capsule);
      nlp_solver = usv_dyn_nmpc_acados_get_nlp_solver(capsule);
      if (config == nullptr || dims == nullptr || nlp_in == nullptr ||
        nlp_out == nullptr || nlp_solver == nullptr)
      {
        throw std::runtime_error("usv_dyn_nmpc: generated solver returned null nlp handle");
      }
      if (dims->N != kNmpcN || dims->nx == nullptr || dims->nu == nullptr ||
        dims->np == nullptr || dims->nx[0] != USV_DYN_NMPC_NX ||
        dims->nu[0] != USV_DYN_NMPC_NU || dims->np[0] != USV_DYN_NMPC_NP ||
        dims->np_global != USV_DYN_NMPC_NP_GLOBAL)
      {
        throw std::runtime_error("usv_dyn_nmpc: generated dimensions do not match C++ contract");
      }
      if (nlp_in->Ts == nullptr) {
        throw std::runtime_error("usv_dyn_nmpc: generated solver missing stage Ts");
      }
      for (int stage = 0; stage < kNmpcN; ++stage) {
        const double baked_dt = nlp_in->Ts[stage];
        if (!(std::isfinite(baked_dt) && std::fabs(baked_dt - kNmpcDt) < 1e-9)) {
          throw std::runtime_error("usv_dyn_nmpc: generated dt does not match kNmpcDt");
        }
      }
      set_p_global_or_throw();

      double lbu[2] = {t_min, t_min};
      double ubu[2] = {t_max, t_max};
      for (int k = 0; k < kNmpcN; ++k) {
        set_constraint("lbu", k, lbu);
        set_constraint("ubu", k, ubu);
      }

      double lh_pred[2] = {-dt_max * kNmpcDt, -dt_max * kNmpcDt};
      double uh_pred[2] = {dt_max * kNmpcDt, dt_max * kNmpcDt};
      for (int k = 1; k < kNmpcN; ++k) {
        set_constraint("lh", k, lh_pred);
        set_constraint("uh", k, uh_pred);
      }

      double lh_stage0[2] = {-dt_max * kNmpcCtrlDt, -dt_max * kNmpcCtrlDt};
      double uh_stage0[2] = {dt_max * kNmpcCtrlDt, dt_max * kNmpcCtrlDt};
      set_constraint("lh", 0, lh_stage0);
      set_constraint("uh", 0, uh_stage0);
    } catch (...) {
      release_capsule();
      throw;
    }

    warm_x.setZero();
    warm_u.setZero();
    anchor.setZero();
    has_warm = false;
  }

  ~Impl() {release_capsule();}

  void release_capsule()
  {
    if (capsule == nullptr) {
      return;
    }
    usv_dyn_nmpc_acados_free(capsule);
    usv_dyn_nmpc_acados_free_capsule(capsule);
    capsule = nullptr;
    config = nullptr;
    dims = nullptr;
    nlp_in = nullptr;
    nlp_out = nullptr;
    nlp_solver = nullptr;
  }

  void set_p_global_or_throw()
  {
    const int status = usv_dyn_nmpc_acados_set_p_global_and_precompute_dependencies(
      capsule, p_global.data(), kPGSize);
    if (status != 0) {
      throw std::runtime_error(
        "usv_dyn_nmpc: set_p_global_and_precompute_dependencies failed status=" +
        std::to_string(status));
    }
  }

  void set_constraint(const char * name, int stage, double * values)
  {
    const int status = ocp_nlp_constraints_model_set(
      config, dims, nlp_in, nlp_out, stage, name, values);
    if (status != 0) {
      throw std::runtime_error(
        std::string("usv_dyn_nmpc: constraint set failed: ") + name +
        " stage=" + std::to_string(stage) + " status=" + std::to_string(status));
    }
  }

  HydroParams hydro_params;
  double t_min;
  double t_max;
  double dt_max;

  usv_dyn_nmpc_solver_capsule * capsule = nullptr;
  ocp_nlp_config * config = nullptr;
  ocp_nlp_dims * dims = nullptr;
  ocp_nlp_in * nlp_in = nullptr;
  ocp_nlp_out * nlp_out = nullptr;
  ocp_nlp_solver * nlp_solver = nullptr;

  Eigen::Matrix<double, kPGSize, 1> p_global;
  Eigen::Matrix<double, 6, kNmpcN + 1> warm_x;
  Eigen::Matrix<double, 2, kNmpcN> warm_u;
  Eigen::Vector2d anchor = Eigen::Vector2d::Zero();
  bool has_warm = false;
};

AcadosDynamicBackend::AcadosDynamicBackend(
  const HydroParams & hydro,
  double t_min,
  double t_max,
  double dt_max)
: impl_(new Impl(hydro, t_min, t_max, dt_max))
{}

AcadosDynamicBackend::~AcadosDynamicBackend() = default;

void AcadosDynamicBackend::set_anchor(const Eigen::Vector2d & anchor)
{
  if (!anchor.allFinite()) {
    throw std::invalid_argument("anchor must be finite");
  }
  impl_->anchor = anchor;
}

void AcadosDynamicBackend::update_cost_weights(double q_ct, double q_psi, double rd)
{
  if (!std::isfinite(q_ct) || !std::isfinite(q_psi) || !std::isfinite(rd) ||
    q_ct < 0.0 || q_psi < 0.0 || rd < 0.0)
  {
    throw std::invalid_argument("cost weights must be finite and nonnegative");
  }
  impl_->p_global[kPGOffsetQ + 1] = q_ct;
  impl_->p_global[kPGOffsetQ + 2] = q_psi;
  impl_->p_global[kPGOffsetRd] = rd;
  impl_->p_global[kPGOffsetRd + 1] = rd;
  impl_->set_p_global_or_throw();
}

void AcadosDynamicBackend::update_hydro_params(const HydroParams & hydro)
{
  validate_hydro(hydro);
  write_hydro_to_p_global(hydro, impl_->p_global);
  impl_->hydro_params = hydro;
  impl_->set_p_global_or_throw();
}

void AcadosDynamicBackend::reset_warm_start()
{
  const int status = usv_dyn_nmpc_acados_reset(impl_->capsule, 1);
  if (status != 0) {
    throw std::runtime_error(
      "usv_dyn_nmpc: acados_reset failed status=" + std::to_string(status));
  }
  impl_->warm_x.setZero();
  impl_->warm_u.setZero();
  impl_->anchor.setZero();
  impl_->has_warm = false;
}

bool AcadosDynamicBackend::solve(
  const Eigen::Ref<const Eigen::VectorXd> & x0,
  const Eigen::Ref<const Eigen::MatrixXd> & reference,
  const Eigen::Ref<const Eigen::MatrixXd> & stage_residuals,
  const Eigen::Ref<const Eigen::VectorXd> & path_tangent,
  SolveResult * out,
  double stage0_dt_s,
  bool ignore_warm_start)
{
  Impl & d = *impl_;
  if (out == nullptr) {
    throw std::invalid_argument("SolveResult pointer must not be null");
  }
  if (x0.size() != 6) {
    throw std::invalid_argument("x0 must have size 6");
  }
  if (reference.rows() != 6 || reference.cols() != kNmpcN + 1) {
    throw std::invalid_argument("reference must be 6 x (N+1)");
  }
  if (stage_residuals.rows() != 3 || stage_residuals.cols() != kNmpcN + 1) {
    throw std::invalid_argument("stage_residuals must be 3 x (N+1)");
  }
  if (path_tangent.size() != kNmpcN + 1) {
    throw std::invalid_argument("path_tangent must have size N+1");
  }
  if (!x0.allFinite() || !reference.allFinite() || !stage_residuals.allFinite() ||
    !path_tangent.allFinite())
  {
    throw std::invalid_argument("dynamic backend solve inputs must be finite");
  }

  *out = SolveResult{};

  const bool use_warm = d.has_warm && !ignore_warm_start;
  if (use_warm) {
    const double current_psi = x0(2);
    const double shift = std::round(
      (current_psi - d.warm_x(2, 0)) / kTwoPi) * kTwoPi;
    if (std::abs(shift) > 1e-3) {
      d.warm_x.row(2).array() += shift;
    }
  }

  Eigen::Matrix<double, USV_DYN_NMPC_NX, 1> x0_aug;
  x0_aug.head<6>() = x0;
  x0_aug.tail<2>() = d.anchor;
  d.set_constraint("lbx", 0, x0_aug.data());
  d.set_constraint("ubx", 0, x0_aug.data());

  const double stage0_dt = std::clamp(stage0_dt_s, 1e-3, kNmpcDt);
  double lh0[2] = {-d.dt_max * stage0_dt, -d.dt_max * stage0_dt};
  double uh0[2] = {d.dt_max * stage0_dt, d.dt_max * stage0_dt};
  d.set_constraint("lh", 0, lh0);
  d.set_constraint("uh", 0, uh0);

  Eigen::Matrix<double, USV_DYN_NMPC_NP, 1> stage_params;
  for (int k = 0; k <= kNmpcN; ++k) {
    stage_params.setZero();
    for (int i = 0; i < 6; ++i) {
      stage_params(i) = reference(i, k);
    }
    stage_params(6) = stage_residuals(0, k);
    stage_params(7) = stage_residuals(1, k);
    stage_params(8) = stage_residuals(2, k);
    stage_params(12) = path_tangent(k);

    const int status = usv_dyn_nmpc_acados_update_params(
      d.capsule, k, stage_params.data(), USV_DYN_NMPC_NP);
    if (status != 0) {
      throw std::runtime_error(
        "usv_dyn_nmpc: acados_update_params failed stage=" +
        std::to_string(k) + " status=" + std::to_string(status));
    }
  }

  Eigen::Matrix<double, USV_DYN_NMPC_NX, 1> x_guess;
  Eigen::Matrix<double, USV_DYN_NMPC_NU, 1> u_guess;
  for (int k = 0; k <= kNmpcN; ++k) {
    if (use_warm) {
      x_guess.head<6>() = d.warm_x.col(k);
      x_guess.tail<2>() = (k == 0) ? d.anchor : d.warm_u.col(k - 1);
    } else {
      x_guess = x0_aug;
    }
    ocp_nlp_out_set(d.config, d.dims, d.nlp_out, d.nlp_in, k, "x", x_guess.data());
  }
  for (int k = 0; k < kNmpcN; ++k) {
    if (use_warm) {
      u_guess = d.warm_u.col(k);
    } else {
      u_guess.setZero();
    }
    ocp_nlp_out_set(d.config, d.dims, d.nlp_out, d.nlp_in, k, "u", u_guess.data());
  }

  const auto t0 = std::chrono::steady_clock::now();
  const int status = usv_dyn_nmpc_acados_solve(d.capsule);
  const auto t1 = std::chrono::steady_clock::now();
  out->status = status;
  out->solver_time_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

  if (!status_extractable(status)) {
    return false;
  }

  double state_buffer[USV_DYN_NMPC_NX] = {0.0};
  double control_buffer[USV_DYN_NMPC_NU] = {0.0};
  double u0[USV_DYN_NMPC_NU] = {0.0};
  ocp_nlp_out_get(d.config, d.dims, d.nlp_out, 0, "u", u0);
  for (int k = 0; k <= kNmpcN; ++k) {
    ocp_nlp_out_get(d.config, d.dims, d.nlp_out, k, "x", state_buffer);
    for (int i = 0; i < 6; ++i) {
      out->x(i, k) = state_buffer[i];
    }
  }
  for (int k = 0; k < kNmpcN; ++k) {
    ocp_nlp_out_get(d.config, d.dims, d.nlp_out, k, "u", control_buffer);
    for (int i = 0; i < 2; ++i) {
      out->u(i, k) = control_buffer[i];
    }
  }

  const bool finite = std::isfinite(u0[0]) && std::isfinite(u0[1]) &&
    out->x.allFinite() && out->u.allFinite();
  out->finite = finite;
  out->ok = finite;
  return finite;
}

void AcadosDynamicBackend::accept_candidate(
  const SolveResult & candidate,
  double dt_ctrl)
{
  Impl & d = *impl_;
  if (!candidate.finite || !candidate.x.allFinite() || !candidate.u.allFinite()) {
    throw std::logic_error("accept_candidate requires a finite candidate");
  }
  const double alpha = std::clamp(dt_ctrl / kNmpcDt, 0.0, 1.0);
  for (int k = 0; k < kNmpcN; ++k) {
    d.warm_x.col(k) =
      (1.0 - alpha) * candidate.x.col(k) + alpha * candidate.x.col(k + 1);
  }
  d.warm_x.col(kNmpcN) = candidate.x.col(kNmpcN);
  for (int k = 0; k < kNmpcN - 1; ++k) {
    d.warm_u.col(k) =
      (1.0 - alpha) * candidate.u.col(k) + alpha * candidate.u.col(k + 1);
  }
  d.warm_u.col(kNmpcN - 1) = candidate.u.col(kNmpcN - 1);
  d.anchor = candidate.u.col(0);
  for (int i = 0; i < 2; ++i) {
    d.anchor(i) = std::clamp(d.anchor(i), d.t_min, d.t_max);
    if ((std::abs(d.anchor(i)) < 1e-12 && d.t_min == 0.0) ||
      d.anchor(i) == 0.0)
    {
      d.anchor(i) = 0.0;
    }
  }
  d.has_warm = true;
}

const Eigen::Matrix<double, 6, kNmpcN + 1> & AcadosDynamicBackend::get_warm_x() const
{
  return impl_->warm_x;
}

const Eigen::Matrix<double, 2, kNmpcN> & AcadosDynamicBackend::get_warm_u() const
{
  return impl_->warm_u;
}

const Eigen::Matrix<double, kPGSize, 1> & AcadosDynamicBackend::current_p_global() const
{
  return impl_->p_global;
}

bool AcadosDynamicBackend::has_warm_start() const
{
  return impl_->has_warm;
}

const Eigen::Vector2d & AcadosDynamicBackend::anchor() const
{
  return impl_->anchor;
}

}  // namespace usv_nmpc_controller
