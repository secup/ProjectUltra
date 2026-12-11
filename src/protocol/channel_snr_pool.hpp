#pragma once
// The channel SNR of this station's link (ultra/snr_scale.hpp, INV-SNR-SCALE-001), pooled over the
// frames it decoded from the peer on EVERY waveform: one scale, so a waveform switch neither clears
// nor shifts it (each frame's estimate sits within ~0.2 dB of the dial whatever carried it, CTests
// SnrTruth / SnrTruthOfdm). The input to the waveform choice, the follow and the operator's display.
//
// The pool's estimate is the LINEAR-power mean of the frames' raw estimates (ChannelSnr::db): the
// dial is the channel's mean SNR, signal power averaged over the fades, and the linear mean of the
// frames' SNRs is its estimate (a dB mean reads a Rayleigh channel ~2.5 dB low). On a static channel
// the per-frame scatter (0.4-1 dB) costs the linear mean sigma^2 ln10 / 20: < 0.12 dB.
// A frame's estimate is pooled whatever its status: a frame's reading outside its estimator's
// certified range is the best estimate there is, and dropping it (or pooling its bound) biases
// every pool built near an edge. The POOL is judged against the frames' mean range instead.

#include "ultra/snr_reading.hpp"
#include "ultra/snr_scale.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace ultra {
namespace protocol {

struct ChannelSnrEstimate {
    float db = std::numeric_limits<float>::quiet_NaN();     // linear mean of the frames' estimates
    float lo_db = std::numeric_limits<float>::quiet_NaN();  // linear means of their certified ranges
    float hi_db = std::numeric_limits<float>::quiet_NaN();
    snr_scale::ChannelStatus status = snr_scale::ChannelStatus::NotMeasured;
    uint32_t frames = 0;
    bool valid() const { return frames > 0 && std::isfinite(db); }
    // The value a pooled bound stands for (ChannelSnr::boundDb): the estimate, or its range's edge.
    float boundDb() const {
        if (status == snr_scale::ChannelStatus::AtMost && std::isfinite(lo_db)) return std::max(db, lo_db);
        if (status == snr_scale::ChannelStatus::AtLeast && std::isfinite(hi_db)) return std::min(db, hi_db);
        return db;
    }
};

// The link's channel SNR NOW, for what is shown or reported (the operator's meter, the TNC's SN,
// the MODE_CHANGE / CONNECT_ACK byte the peer shows): the pool over its recent frames. A wideband
// group carries up to 16 frames (500 Hz: 2, MC-DPSK: 1-3 a burst), so 8 frames are the last group or
// the last few MC-DPSK bursts; a minute bounds the staleness of a slow MC-DPSK link's reading (a
// 16-FSK R1/4 round runs ~30-60 s at the floor).
inline constexpr uint64_t kChannelSnrRecentMaxAgeMs = 60000;
inline constexpr size_t kChannelSnrRecentFrames = 8;

class ChannelSnrPool {
public:
    // A wideband OFDM group carries up to 16 frames: two groups, or the MC-DPSK frames of a few turns.
    static constexpr size_t kCapacity = 32;

    struct Sample {
        snr_scale::ChannelSnr snr;
        ReadingLevel level = ReadingLevel::Unknown;  // what carried the frame
        uint64_t age_ms = 0;
    };

    void clear() { count_ = 0; }
    size_t size() const { return count_; }
    bool empty() const { return count_ == 0; }
    const Sample& at(size_t i) const { return samples_[i]; }  // oldest first

    // Returns whether the frame entered (it carries an estimate). Oldest drops at capacity.
    bool add(const snr_scale::ChannelSnr& c, ReadingLevel level) {
        if (!c.estimated()) return false;
        if (count_ == kCapacity) {
            for (size_t i = 1; i < kCapacity; ++i) samples_[i - 1] = samples_[i];
            --count_;
        }
        samples_[count_++] = Sample{c, level, 0};
        return true;
    }

    // Modem time (Connection::tick), the clock every connection pool shares.
    void tick(uint64_t elapsed_ms) {
        for (size_t i = 0; i < count_; ++i) samples_[i].age_ms += elapsed_ms;
    }

    // The connect pick's horizon: the handshake's last frames (a PING, a CONNECT and its retries) -
    // the four the connect-SNR pool held (ConnectSnrPool), so a frame from an earlier call that never
    // connected (the pool is cleared at a session's end) rarely enters it.
    static constexpr size_t kConnectPickFrames = 4;

    // The newest `max_frames` frames younger than `max_age_ms`.
    ChannelSnrEstimate estimate(uint64_t max_age_ms = std::numeric_limits<uint64_t>::max(),
                                size_t max_frames = kCapacity) const {
        ChannelSnrEstimate e;
        double s = 0.0, lo = 0.0, hi = 0.0;
        uint32_t n_range = 0;
        for (size_t k = 0; k < count_ && e.frames < max_frames; ++k) {
            const Sample& x = samples_[count_ - 1 - k];
            if (x.age_ms > max_age_ms) break;  // older ones are older still
            s += std::pow(10.0, x.snr.db / 10.0);
            ++e.frames;
            if (std::isfinite(x.snr.lo_db) && std::isfinite(x.snr.hi_db)) {
                lo += std::pow(10.0, x.snr.lo_db / 10.0);
                hi += std::pow(10.0, x.snr.hi_db / 10.0);
                ++n_range;
            }
        }
        if (e.frames == 0) return e;
        e.db = static_cast<float>(10.0 * std::log10(s / e.frames));
        if (n_range > 0) {
            e.lo_db = static_cast<float>(10.0 * std::log10(lo / n_range));
            e.hi_db = static_cast<float>(10.0 * std::log10(hi / n_range));
            e.status = e.db < e.lo_db   ? snr_scale::ChannelStatus::AtMost
                     : e.db > e.hi_db   ? snr_scale::ChannelStatus::AtLeast
                                        : snr_scale::ChannelStatus::Measured;
        } else {
            e.status = snr_scale::ChannelStatus::Measured;
        }
        return e;
    }

private:
    std::array<Sample, kCapacity> samples_{};
    size_t count_ = 0;
};

}  // namespace protocol
}  // namespace ultra
