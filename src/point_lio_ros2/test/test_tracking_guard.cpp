#include "tracking_guard.h"
#include <iostream>

void check(bool condition, const char *message) {
    if (!condition) throw std::runtime_error(message);
}

int main() {
    TrackingGuard::Config c;
    TrackingGuard g(c);
    check(!g.allowed(), "Startup must not publish valid odometry");
    check(!g.update(1., 100, 80, .3, true), "Warmup should hold outputs");
    check(!g.update(1.2, 100, 80, .3, true), "Warmup should require all good scans");
    check(g.update(1.4, 100, 80, .3, true), "Good tracking should be allowed");
    check(!g.update(1.6, 100, 1, .3, true), "First weak frame must immediately block outputs");
    check(g.state() == TrackingGuard::State::DEGRADED, "Missing DEGRADED transition");
    check(!g.update(1.8, 100, 80, .3, true), "One good frame must not release gate");
    check(!g.update(2., 100, 80, .3, true), "Two good frames must not release gate");
    check(g.update(2.2, 100, 80, .3, true), "Short interruption can recover with hysteresis");
    check(!g.update(3., 10, 1, .3, true), "Low point count should block");
    check(!g.update(3.5, 100, 80, .3, true), "Isolated good scan cannot hide a bad interval");
    check(!g.update(4.1, 100, 80, .3, true) && g.lost(), "Persistent loss should latch LOST");
    check(!g.update(5., 100, 100, 1., true), "LOST must not recover without restart");
    for (int type = 0; type < 3; ++type) {
        TrackingGuard watchdog(c);
        watchdog.watchdog(100., 100., 100.);
        check(!watchdog.lost(), "No inputs at startup should remain INITIALIZING");
        watchdog.update(1., 100, 80, .3, true);
        watchdog.watchdog(type == 0 ? 2. : 0., type == 1 ? 2. : 0., type == 2 ? 2. : 0.);
        check(watchdog.lost() && !watchdog.allowed(), "Input/processing timeout must invalidate pose");
    }
    TrackingGuard weak(c);
    check(!weak.update(1., 500, 30, .3, true) && weak.reason() == "low_match_ratio", "Match fraction not checked");
    check(!weak.update(1.2, 100, 80, .001, true) && weak.reason() == "weak_plane_geometry", "Geometry not checked");
    TrackingGuard nonfinite(c);
    check(!nonfinite.update(1., 100, 80, .3, false) && nonfinite.lost(), "Nonfinite pose must fail immediately");
    TrackingGuard reversed(c);
    reversed.update(2., 100, 80, .3, true);
    check(!reversed.update(1., 100, 80, .3, true) && reversed.lost(), "Reversed scan time not rejected");
    bool rejected = false;
    c.lost_after_s = -1.;
    try { TrackingGuard invalid(c); } catch (const std::invalid_argument &) { rejected = true; }
    check(rejected, "Invalid thresholds accepted");
    std::cout << "Immediate gating, recovery, persistent loss, timestamps and watchdogs passed\n";
}
