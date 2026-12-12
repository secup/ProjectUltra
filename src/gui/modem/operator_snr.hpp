#pragma once

// THE OPERATOR'S SNR (INV-SNR-SCALE-001): the one SNR a front end shows - the GUI meter and status
// line, the TNC's SN and STATS, the session log - is the channel SNR on the dial, the scale the
// waveform choice and the follow read. Until 2026-12-11 the meter showed whichever estimator had
// spoken last (the OFDM LTS meter's running average, an MC-DPSK control or data-aided reading ~5.4 dB
// under the dial, 16-FSK readings 7 dB lower still, or the idle chirp's level over the noise floor),
// smoothed by a display EMA and backed by the peer's wire value labelled as ours.
//
// Connected: the session's pool (Connection::channelSnrEstimate, this link's proven frames, a group's
// members each) over its recent frames - the linear power mean the waveform choice reads, so the
// meter needs no smoothing of its own and holds between bursts. No frame within the window: the
// session's last frame, marked stale. Not connected: the last frame this station decoded (addressed
// to it or broadcast), with its age.
//
// The value shown is the estimate when the frame(s) measured it, else the bound it stands for
// (ChannelSnr::boundDb: "at most" / "at least"), marked so.

#include "protocol/channel_snr_pool.hpp"
#include "phy/core/snr_scale.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>

namespace ultra::gui {

// The pool's window for the meter: the link's recent frames (protocol::kChannelSnrRecent*, the same
// window the MODE_CHANGE byte reports).
inline constexpr uint64_t kOperatorSnrPoolMaxAgeMs = protocol::kChannelSnrRecentMaxAgeMs;
inline constexpr size_t kOperatorSnrPoolFrames = protocol::kChannelSnrRecentFrames;

struct OperatorChannelSnr {
    bool valid = false;
    float db = std::numeric_limits<float>::quiet_NaN();  // the value shown (estimate or bound)
    snr_scale::ChannelStatus status = snr_scale::ChannelStatus::NotMeasured;
    uint32_t frames = 0;   // the frames behind it
    bool session = false;  // this session's pool (else the last frame heard)
    bool stale = false;    // no frame within the meter's window
    int64_t age_ms = -1;   // not connected: since the frame was heard (-1 unknown)
};

// recent: the pool over the meter's window; last: the pool's newest frame at any age (read only
// when recent is empty); heard: the last frame decoded, heard_age_ms ago (-1: none).
inline OperatorChannelSnr operatorChannelSnrFrom(bool connected,
                                                 const protocol::ChannelSnrEstimate& recent,
                                                 const protocol::ChannelSnrEstimate& last,
                                                 const snr_scale::ChannelSnr& heard,
                                                 int64_t heard_age_ms) {
    OperatorChannelSnr out;
    if (connected) {
        const protocol::ChannelSnrEstimate& e = recent.valid() ? recent : last;
        if (!e.valid()) return out;
        out.valid = true;
        out.db = e.boundDb();
        out.status = e.status;
        out.frames = e.frames;
        out.session = true;
        out.stale = !recent.valid();
        return out;
    }
    if (heard_age_ms < 0 || !heard.estimated()) return out;
    out.valid = true;
    out.db = heard.boundDb();
    out.status = heard.status;
    out.frames = 1;
    out.age_ms = heard_age_ms;
    return out;
}

// "12.3 dB", "<=-3.1 dB", ">=40.0 dB", "-- dB" (ASCII: the GUI font and TNC hosts).
inline void formatOperatorChannelSnr(char* buf, size_t n, const OperatorChannelSnr& s) {
    if (!s.valid || !std::isfinite(s.db)) {
        std::snprintf(buf, n, "-- dB");
        return;
    }
    const char* mark = s.status == snr_scale::ChannelStatus::AtMost    ? "<="
                       : s.status == snr_scale::ChannelStatus::AtLeast ? ">="
                                                                        : "";
    std::snprintf(buf, n, "%s%.1f dB", mark, s.db);
}

}  // namespace ultra::gui
