#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "usv_nmpc_controller/generated/gp_m64_weights.hpp"
#include "usv_nmpc_controller/nmpc_v10_constants.hpp"
#include "usv_nmpc_controller/usv_model_dynamic.hpp"

namespace usv_nmpc_controller
{

struct GpMeanPrediction
{
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  bool ood = false;
  bool clipped = false;
  double nearest_std_dist = 0.0;
};

class GpMeanPredictor
{
public:
  static Eigen::Vector3d predict_raw(const Eigen::Matrix<double, 5, 1> & z) noexcept
  {
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    if (!z.allFinite()) {
      return mean;
    }

    std::array<double, generated::kGpInputDim> z_std{};
    for (int d = 0; d < generated::kGpInputDim; ++d) {
      z_std[d] = (z(d) - generated::kGpXMean[d]) / generated::kGpXStd[d];
    }

    for (int c = 0; c < generated::kGpOutputDim; ++c) {
      const auto & channel = generated::kGpChannels[c];
      double mu = 0.0;
      for (int m = 0; m < generated::kGpNumInducing; ++m) {
        double ard_d2 = 0.0;
        for (int d = 0; d < generated::kGpInputDim; ++d) {
          const double dz = z_std[d] - channel.Z_m_std[m][d];
          ard_d2 += dz * dz * channel.inv_lengthscales_sq[d];
        }
        const double kernel = channel.output_scale * std::exp(-0.5 * ard_d2);
        mu += kernel * channel.alpha_mu_phys[m];
      }
      mean(c) = mu;
    }
    return mean;
  }

  static GpMeanPrediction predict_mean(
    const Eigen::Matrix<double, 5, 1> & z,
    bool symmetrize_z2 = true) noexcept
  {
    GpMeanPrediction out;
    if (!z.allFinite()) {
      out.ood = true;
      out.nearest_std_dist = std::numeric_limits<double>::infinity();
      return out;
    }

    Eigen::Vector3d raw = predict_raw(z);
    double nearest = nearest_std_distance(z);
    double box = box_overshoot(z);

    if (symmetrize_z2) {
      Eigen::Matrix<double, 5, 1> mirror;
      mirror << z(0), -z(1), -z(2), z(4), z(3);
      const Eigen::Vector3d reflected = predict_raw(mirror);
      raw(0) = 0.5 * (raw(0) + reflected(0));
      raw(1) = 0.5 * (raw(1) - reflected(1));
      raw(2) = 0.5 * (raw(2) - reflected(2));
      nearest = std::min(nearest, nearest_std_distance(mirror));
      box = std::min(box, box_overshoot(mirror));
    }

    out.nearest_std_dist = nearest;
    out.ood = box > 0.0 || nearest > generated::kGpOodMaxNearestStdDist;

    Eigen::Vector3d mean = raw;
    for (int c = 0; c < generated::kGpOutputDim; ++c) {
      const double lo = generated::kGpClipBounds[c][0];
      const double hi = generated::kGpClipBounds[c][1];
      if (mean(c) < lo || mean(c) > hi) {
        out.clipped = true;
        mean(c) = std::clamp(mean(c), lo, hi);
      }
    }
    if (out.ood) {
      mean.setZero();
    }
    out.mean = mean;
    return out;
  }

  static bool hydro_matches_gp_nominal(
    const usv_mpc::HydroParams & hydro,
    double tol = kGpNominalTol) noexcept
  {
    if (!std::isfinite(tol) || tol < 0.0) {
      return false;
    }
    const auto & nominal = generated::kGpNominalHydro;
    const std::array<double, 19> values = {
      hydro.mass, hydro.Iz, hydro.xg, hydro.d_thruster,
      hydro.Xu_dot, hydro.Yv_dot, hydro.Yr_dot, hydro.Nv_dot, hydro.Nr_dot,
      hydro.Xu, hydro.Yv, hydro.Yr, hydro.Nv, hydro.Nr,
      hydro.Xuu, hydro.Yvv, hydro.Yrr, hydro.Nvv, hydro.Nrr
    };
    const std::array<double, 19> nominal_values = {
      nominal.mass, nominal.Iz, nominal.xg, nominal.d_thruster,
      nominal.Xu_dot, nominal.Yv_dot, nominal.Yr_dot, nominal.Nv_dot, nominal.Nr_dot,
      nominal.Xu, nominal.Yv, nominal.Yr, nominal.Nv, nominal.Nr,
      nominal.Xuu, nominal.Yvv, nominal.Yrr, nominal.Nvv, nominal.Nrr
    };
    for (std::size_t i = 0; i < values.size(); ++i) {
      if (!std::isfinite(values[i]) || std::abs(values[i] - nominal_values[i]) > tol) {
        return false;
      }
    }
    return true;
  }

private:
  static std::array<double, generated::kGpInputDim> standardize(
    const Eigen::Matrix<double, 5, 1> & z) noexcept
  {
    std::array<double, generated::kGpInputDim> z_std{};
    for (int d = 0; d < generated::kGpInputDim; ++d) {
      z_std[d] = (z(d) - generated::kGpXMean[d]) / generated::kGpXStd[d];
    }
    return z_std;
  }

  static double nearest_std_distance(const Eigen::Matrix<double, 5, 1> & z) noexcept
  {
    const auto z_std = standardize(z);
    double min_sq = std::numeric_limits<double>::infinity();
    for (int c = 0; c < generated::kGpOutputDim; ++c) {
      const auto & channel = generated::kGpChannels[c];
      for (int m = 0; m < generated::kGpNumInducing; ++m) {
        double d2 = 0.0;
        for (int d = 0; d < generated::kGpInputDim; ++d) {
          const double dz = z_std[d] - channel.Z_m_std[m][d];
          d2 += dz * dz;
        }
        if (d2 < min_sq) {
          min_sq = d2;
        }
      }
    }
    return std::sqrt(min_sq);
  }

  static double box_overshoot(const Eigen::Matrix<double, 5, 1> & z) noexcept
  {
    for (int d = 0; d < generated::kGpInputDim; ++d) {
      const double lo = generated::kGpFeatureMin[d];
      const double hi = generated::kGpFeatureMax[d];
      const double margin = 0.25 * (hi - lo);
      if (z(d) < lo - margin || z(d) > hi + margin) {
        return 1.0;
      }
    }
    return 0.0;
  }
};

}  // namespace usv_nmpc_controller
