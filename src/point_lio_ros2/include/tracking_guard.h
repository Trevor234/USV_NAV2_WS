#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

// An output/map gate, not a position correction or a relocalization algorithm.
class TrackingGuard {
public:
    enum class State { INITIALIZING, TRACKING, DEGRADED, LOST };
    struct Config {
        int min_matches = 20;
        double min_match_ratio = 0.2;
        double min_normal_ratio = 0.01;
        double lost_after_s = 1.0;
        int recovery_good_frames = 3;
        double input_timeout_s = 1.0;
    };

    explicit TrackingGuard(const Config &config) : config_(config) {
        if (config.min_matches < 1 || config.recovery_good_frames < 1 ||
            !fraction(config.min_match_ratio) || !fraction(config.min_normal_ratio) ||
            !std::isfinite(config.lost_after_s) || config.lost_after_s <= 0.0 ||
            !std::isfinite(config.input_timeout_s) || config.input_timeout_s <= 0.0) {
            throw std::invalid_argument("Invalid tracking_guard thresholds");
        }
    }

    bool update(double stamp, int points, int matches, double normal_ratio, bool finite_pose) {
        if (lost()) return false;
        if (!std::isfinite(stamp) || !finite_pose || !std::isfinite(normal_ratio)) {
            fail("nonfinite_estimate");
            return false;
        }
        if (std::isfinite(last_stamp_) && stamp <= last_stamp_) {
            fail("non_increasing_scan_time");
            return false;
        }
        last_stamp_ = stamp;
        assessed_ = true;
        if (std::isfinite(bad_since_) && stamp - bad_since_ >= config_.lost_after_s) {
            fail("continuous_unreliable_tracking");
            return false;
        }
        const double ratio = points > 0 ? static_cast<double>(matches) / points : 0.0;
        const char *failure = matches < config_.min_matches ? "too_few_matches"
            : ratio < config_.min_match_ratio ? "low_match_ratio"
            : normal_ratio < config_.min_normal_ratio ? "weak_plane_geometry" : nullptr;
        if (failure) {
            if (!std::isfinite(bad_since_)) bad_since_ = stamp;
            good_frames_ = 0;
            state_ = State::DEGRADED;
            reason_ = failure;
        } else {
            if (good_frames_ < config_.recovery_good_frames) ++good_frames_;
            if (good_frames_ >= config_.recovery_good_frames) {
                state_ = State::TRACKING;
                reason_ = "quality_checks_passed";
                bad_since_ = std::numeric_limits<double>::quiet_NaN();
            } else {
                reason_ = "waiting_for_consecutive_good_scans";
            }
        }
        return allowed();
    }

    void watchdog(double lidar_age, double imu_age, double assessment_age) {
        if (!assessed_ || lost()) return;
        if (lidar_age > config_.input_timeout_s) fail("lidar_timeout");
        else if (imu_age > config_.input_timeout_s) fail("imu_timeout");
        else if (assessment_age > config_.input_timeout_s) fail("no_usable_scan_timeout");
    }

    void fail(const std::string &reason) {
        if (lost()) return;  // Preserve the original reason; LOST is latched.
        state_ = State::LOST;
        reason_ = reason;
    }

    bool lost() const { return state_ == State::LOST; }
    bool allowed() const { return state_ == State::TRACKING; }
    State state() const { return state_; }
    const std::string &reason() const { return reason_; }
    const char *name() const {
        switch (state_) {
            case State::TRACKING: return "TRACKING";
            case State::DEGRADED: return "DEGRADED";
            case State::LOST: return "LOST";
            default: return "INITIALIZING";
        }
    }

private:
    static bool fraction(double value) { return std::isfinite(value) && value >= 0. && value <= 1.; }
    Config config_;
    State state_ = State::INITIALIZING;
    std::string reason_ = "waiting_for_scan_quality";
    double last_stamp_ = std::numeric_limits<double>::quiet_NaN();
    double bad_since_ = std::numeric_limits<double>::quiet_NaN();
    int good_frames_ = 0;
    bool assessed_ = false;
};
