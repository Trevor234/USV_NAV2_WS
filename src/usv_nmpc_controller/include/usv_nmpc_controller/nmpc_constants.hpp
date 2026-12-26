#pragma once

#include <Eigen/Dense>

#include <array>

#include "usv_nmpc_controller/usv_model_dynamic.hpp"

namespace usv_nmpc_controller
{

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr double kTwoPi = 2.0 * kPi;

inline constexpr int kNmpcN = 20;
inline constexpr double kNmpcDt = 0.2;
inline constexpr double kNmpcCtrlDt = 0.05;         // 20 Hz control tick
inline constexpr double kEstimatorUpdateDt = 0.20;  // 0.20 s ESO/TrustGate/PPO window
inline constexpr int kReferenceStartOffset = 2;

// Nominal cost: Q = [lag, cross-track, yaw, surge, sway, yaw-rate].
inline constexpr std::array<double, 6> kQBase = {30.0, 85.0, 60.0, 25.0, 1.0, 8.0};
inline constexpr std::array<double, 2> kRBase = {0.08, 0.20};
inline constexpr std::array<double, 2> kRdBase = {0.75, 0.75};
inline constexpr double kQfScale = 8.0;
inline constexpr double kDragFfGain = 1.0;

// Analytic prior P used when ppo_enabled=false.
inline constexpr double kPriorQct = 85.0;
inline constexpr double kPriorQpsi = 60.0;
inline constexpr double kPriorRd = 0.75;
inline constexpr double kPriorRhoEso = 0.98;

// p_global layout baked into acados_solver_usv_dyn_nmpc.
inline constexpr int kPGOffsetHydro = 0;
inline constexpr int kPGOffsetQ = 19;
inline constexpr int kPGOffsetR = 25;
inline constexpr int kPGOffsetRd = 27;
inline constexpr int kPGOffsetQf = 29;
inline constexpr int kPGOffsetDragFF = 30;
inline constexpr int kPGSize = 31;

// WF-ESO frozen configuration.
inline constexpr double kEsoPoleForce = 0.85;
inline constexpr double kEsoPoleMoment = 0.85;
inline constexpr double kEsoMaxForceN = 8.0;
inline constexpr double kEsoMaxMomentNm = 2.0;
inline constexpr double kEsoMaxInnovForceN = 15.0;
inline constexpr double kEsoMaxInnovMomentNm = 4.0;
inline constexpr double kEsoMinDtS = 0.05;
inline constexpr double kEsoMaxDtS = 0.5;

// TrustGate frozen configuration (paper_inputs.json gate dict).
inline constexpr double kGateAlphaMax = 0.08;
inline constexpr double kGateD0 = 0.2;
inline constexpr double kGateSScore = 0.12;
inline constexpr double kGateTau0 = 0.0;
inline constexpr double kGateAlphaBeta = 0.35;
inline constexpr double kGateBetaMin = 0.0;
inline constexpr double kGateBetaInit = 0.5;
inline constexpr double kGateScoreClip = 2.0;
inline constexpr std::array<double, 3> kGateSigma = {0.02, 0.02, 0.01};
inline constexpr double kGateGammaD = 0.0;
inline constexpr double kGateAlphaMinWrench = 0.0;
inline constexpr double kGateFRefN = 4.0;
inline constexpr double kGateMRefNm = 1.0;
inline constexpr double kGateLowExcD2Thresh = 0.25;
inline constexpr double kGateLowExcRBadThresh = 1.0;
inline constexpr double kGateLowExcDecayRate = 0.0;
inline constexpr double kGateLowExcScoreTarget = 0.0;

// Policy cost-weight box (paper_inputs.json L_weight_box).
inline constexpr double kBoxQctMin = 320.0;
inline constexpr double kBoxQctMax = 680.0;
inline constexpr double kBoxQpsiMin = 13.5;
inline constexpr double kBoxQpsiMax = 28.0;
inline constexpr double kBoxRdMin = 0.95;
inline constexpr double kBoxRdMax = 1.95;
inline constexpr double kBoxRhoEsoMin = 0.92;
inline constexpr double kBoxRhoEsoMax = 0.96;
inline constexpr double kBoxInitQct = 580.0;
inline constexpr double kBoxInitQpsi = 15.0;
inline constexpr double kBoxInitRd = 1.50;
inline constexpr double kBoxInitRhoEso = 0.945;
inline constexpr double kBoxMaxDeltaAction = 0.45;
inline constexpr double kBoxMaxQctToQpsiRatio = 44.0;
inline constexpr double kHeadingPriorKCrab = 0.05;
inline constexpr double kHeadingPriorKKappa = 0.50;
inline constexpr double kHeadingPriorPsiMaxRad = 0.25;
inline constexpr double kReferenceLeadS = 0.20;
inline constexpr double kFrozenLeadS = kReferenceLeadS;
inline constexpr double kBoxFrozenLeadS = 0.26;

// Policy observation / policy constants.
inline constexpr int kPpoObsDim = 80;
inline constexpr int kPpoHistoryWindowTicks = 4;
inline constexpr int kPpoDelayWindowTicks = 8;
inline constexpr int kPpoLookaheadDim = 8;
inline constexpr std::array<double, kPpoLookaheadDim> kPpoDefaultLookaheadM = {
  0.4, 0.8, 1.4, 2.2, 3.2, 4.4, 5.8, 7.5
};

inline constexpr double kGpNominalTol = 1e-9;

inline Eigen::Matrix<double, kPGSize, 1> make_nominal_p_global(const HydroParams & hydro)
{
  Eigen::Matrix<double, kPGSize, 1> pg;
  pg << hydro.mass, hydro.Iz, hydro.xg, hydro.d_thruster,
    hydro.Xu_dot, hydro.Yv_dot, hydro.Yr_dot, hydro.Nv_dot, hydro.Nr_dot,
    hydro.Xu, hydro.Yv, hydro.Yr, hydro.Nv, hydro.Nr,
    hydro.Xuu, hydro.Yvv, hydro.Yrr, hydro.Nvv, hydro.Nrr,
    kQBase[0], kQBase[1], kQBase[2], kQBase[3], kQBase[4], kQBase[5],
    kRBase[0], kRBase[1],
    kRdBase[0], kRdBase[1],
    kQfScale, kDragFfGain;
  return pg;
}

}  // namespace usv_nmpc_controller
