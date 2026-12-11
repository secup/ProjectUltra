// The operator's SNR (gui/modem/operator_snr.hpp, INV-SNR-SCALE-001): what the GUI meter and the
// TNC's SN show is the channel SNR on the dial - the session's recent frames while connected, the
// last frame heard otherwise - and a bound is shown as the bound it is.

#include "gui/modem/operator_snr.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

using ultra::gui::OperatorChannelSnr;
using ultra::gui::formatOperatorChannelSnr;
using ultra::gui::operatorChannelSnrFrom;
using ultra::protocol::ChannelSnrEstimate;
using ultra::snr_scale::ChannelSnr;
using ultra::snr_scale::ChannelStatus;

namespace {

int g_failures = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    }
}

ChannelSnrEstimate pooled(float db, ChannelStatus status, uint32_t frames, float lo = -6.0f,
                          float hi = 40.0f) {
    ChannelSnrEstimate e;
    e.db = db;
    e.lo_db = lo;
    e.hi_db = hi;
    e.status = status;
    e.frames = frames;
    return e;
}

ChannelSnr frame(float db, ChannelStatus status, float lo = -12.0f, float hi = 16.0f) {
    ChannelSnr c;
    c.db = db;
    c.lo_db = lo;
    c.hi_db = hi;
    c.status = status;
    return c;
}

std::string shown(const OperatorChannelSnr& s) {
    char buf[48];
    formatOperatorChannelSnr(buf, sizeof(buf), s);
    return buf;
}

void connectedShowsTheSessionPool() {
    const OperatorChannelSnr s = operatorChannelSnrFrom(
        true, pooled(12.34f, ChannelStatus::Measured, 8), {}, frame(-3.0f, ChannelStatus::Measured), 500);
    check(s.valid && s.session && !s.stale && s.frames == 8, "connected: the session's recent frames");
    check(std::fabs(s.db - 12.34f) < 1e-4f, "connected: the pool's estimate, not the last frame heard");
    check(shown(s) == "12.3 dB", "a measured value prints as a number");
}

void connectedWithoutRecentFramesShowsTheLastOneStale() {
    const OperatorChannelSnr s = operatorChannelSnrFrom(
        true, {}, pooled(4.0f, ChannelStatus::Measured, 1), ChannelSnr{}, -1);
    check(s.valid && s.session && s.stale && std::fabs(s.db - 4.0f) < 1e-4f,
          "no frame in the window: the session's last frame, marked stale");
    const OperatorChannelSnr none = operatorChannelSnrFrom(true, {}, {}, frame(9.0f, ChannelStatus::Measured), 10);
    check(!none.valid && shown(none) == "-- dB",
          "a session that measured nothing shows nothing (never another station's frame)");
}

void idleShowsTheLastFrameHeard() {
    const OperatorChannelSnr s = operatorChannelSnrFrom(
        false, pooled(20.0f, ChannelStatus::Measured, 8), {}, frame(-7.5f, ChannelStatus::Measured), 4200);
    check(s.valid && !s.session && s.age_ms == 4200 && std::fabs(s.db + 7.5f) < 1e-4f,
          "idle: the last frame heard and its age, not a pool");
    check(shown(s) == "-7.5 dB", "a negative channel SNR prints signed");
    const OperatorChannelSnr never = operatorChannelSnrFrom(false, {}, {}, ChannelSnr{}, -1);
    check(!never.valid, "idle, nothing heard: nothing shown");
}

void boundsShowWhatTheyClaim() {
    // A pooled reading under its estimators' range: at most the range's edge.
    const OperatorChannelSnr most = operatorChannelSnrFrom(
        true, pooled(-9.0f, ChannelStatus::AtMost, 3, -6.0f, 40.0f), {}, ChannelSnr{}, -1);
    check(most.status == ChannelStatus::AtMost && std::fabs(most.db + 6.0f) < 1e-4f &&
              shown(most) == "<=-6.0 dB",
          "a pooled 'at most' shows its edge, marked <=");
    const OperatorChannelSnr least = operatorChannelSnrFrom(
        true, pooled(43.0f, ChannelStatus::AtLeast, 3, -6.0f, 40.0f), {}, ChannelSnr{}, -1);
    check(std::fabs(least.db - 40.0f) < 1e-4f && shown(least) == ">=40.0 dB",
          "a pooled 'at least' shows its edge, marked >=");
    // A frame heard above a 16-FSK estimator's range (sd not modelled: the edge itself).
    const OperatorChannelSnr heard = operatorChannelSnrFrom(
        false, {}, {}, frame(19.0f, ChannelStatus::AtLeast, -12.0f, 16.0f), 100);
    check(std::fabs(heard.db - 16.0f) < 1e-4f && shown(heard) == ">=16.0 dB",
          "a frame's bound is its boundDb");
}

}  // namespace

int main() {
    connectedShowsTheSessionPool();
    connectedWithoutRecentFramesShowsTheLastOneStale();
    idleShowsTheLastFrameHeard();
    boundsShowWhatTheyClaim();
    if (g_failures == 0) std::printf("PASS: operator channel SNR\n");
    return g_failures == 0 ? 0 : 1;
}
