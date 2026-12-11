// The link's channel SNR pool (src/protocol/channel_snr_pool.hpp, INV-SNR-SCALE-001): the linear-power
// mean of the frames' raw estimates, every frame with an estimate pooled whatever its status, the pool
// judged against the frames' mean certified range; newest-first windows by age and count; and the
// Connection pools every waveform's frames, ages them on its tick and clears them per session (the
// crossing path, unlike the connect pool's, never clears it).

#include "protocol/channel_snr_pool.hpp"
#include "protocol/connection.hpp"

#include <cmath>
#include <cstdio>
#include <random>

using namespace ultra;
using namespace ultra::protocol;

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    std::printf("%s %s\n", ok ? "[PASS]" : "[FAIL]", what);
    if (!ok) ++failures;
}
bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

snr_scale::ChannelSnr frame(float db, float lo = -6.0f, float hi = 34.0f) {
    snr_scale::ChannelSnr c;
    c.db = db;
    c.lo_db = lo;
    c.hi_db = hi;
    c.status = db < lo ? snr_scale::ChannelStatus::AtMost
             : db > hi ? snr_scale::ChannelStatus::AtLeast
                       : snr_scale::ChannelStatus::Measured;
    return c;
}

}  // namespace

int main() {
    {
        ChannelSnrPool p;
        check(!p.estimate().valid(), "an empty pool has no estimate");
        check(!p.add(snr_scale::ChannelSnr{}, ReadingLevel::Ofdm), "a frame without an estimate is not pooled");
        p.add(frame(10.0f), ReadingLevel::Ofdm);
        p.add(frame(20.0f), ReadingLevel::McDpskControl);
        const ChannelSnrEstimate e = p.estimate();
        // 10 log10((10 + 100) / 2) = 17.40 dB: the linear mean, not the dB mean (15).
        check(e.valid() && e.frames == 2 && near(e.db, 17.40, 0.01), "the pool is the linear-power mean");
        check(e.status == snr_scale::ChannelStatus::Measured, "a pool inside its range is measured");
    }
    {
        // A Rayleigh channel at a mean SNR of 10 dB: exponential per-frame SNRs. The linear mean of
        // 32 frames estimates the mean; their dB mean reads ~2.5 dB low.
        std::mt19937 rng(5);
        std::exponential_distribution<double> ex(1.0);
        double err_lin = 0.0, err_db = 0.0;
        const int trials = 400;
        for (int t = 0; t < trials; ++t) {
            ChannelSnrPool p;
            double dbsum = 0.0;
            for (size_t i = 0; i < ChannelSnrPool::kCapacity; ++i) {
                const float db = static_cast<float>(10.0 + 10.0 * std::log10(ex(rng)));
                dbsum += db;
                p.add(frame(db), ReadingLevel::Ofdm);
            }
            err_lin += p.estimate().db - 10.0;
            err_db += dbsum / ChannelSnrPool::kCapacity - 10.0;
        }
        err_lin /= trials;
        err_db /= trials;
        std::printf("  Rayleigh at 10 dB, 32 frames: linear mean %+.2f dB, dB mean %+.2f dB\n", err_lin, err_db);
        // The linear mean of n exponentials in dB is biased only by Jensen on the log: ~ -10 log10(e)/(2n).
        check(near(err_lin, 0.0, 0.15), "on a Rayleigh channel the pool estimates the mean SNR");
        check(err_db < -2.0, "(a dB mean would read it > 2 dB low)");
    }
    {
        // Every frame pooled, the pool judged: frames reading below their range's floor pool their
        // raw estimates and the POOL says at-most.
        ChannelSnrPool p;
        for (int i = 0; i < 4; ++i) p.add(frame(-9.0f + 0.5f * i), ReadingLevel::McDpskData);
        const ChannelSnrEstimate e = p.estimate();
        check(e.frames == 4 && e.status == snr_scale::ChannelStatus::AtMost && e.db < -6.0f,
              "frames under their range pool their raw estimates; the pool reads at-most");
        p.add(frame(40.0f), ReadingLevel::Ofdm);  // above its range
        check(p.estimate(UINT64_MAX, 1).status == snr_scale::ChannelStatus::AtLeast,
              "a pool above its range reads at-least");
    }
    {
        // Windows: newest first, by age and by count; the oldest drops at capacity.
        ChannelSnrPool p;
        p.add(frame(0.0f), ReadingLevel::Ofdm);
        p.tick(5000);
        p.add(frame(20.0f), ReadingLevel::Ofdm);
        check(p.estimate(1000).frames == 1 && near(p.estimate(1000).db, 20.0, 1e-4),
              "an age window keeps the younger frames");
        check(p.estimate(UINT64_MAX, 1).frames == 1 && near(p.estimate(UINT64_MAX, 1).db, 20.0, 1e-4),
              "a count window keeps the newest frames");
        for (size_t i = 0; i < ChannelSnrPool::kCapacity; ++i) p.add(frame(5.0f), ReadingLevel::Ofdm);
        check(p.size() == ChannelSnrPool::kCapacity && near(p.estimate().db, 5.0, 1e-4),
              "at capacity the oldest frames drop");
    }
    {
        // The Connection: fed, aged by tick, cleared by a session reset.
        Connection c;
        c.addChannelSnr(frame(12.0f), ReadingLevel::McDpskControl);
        c.addChannelSnr(frame(12.0f), ReadingLevel::Ofdm);
        check(c.channelSnrEstimate().frames == 2 && near(c.channelSnrEstimate().db, 12.0, 1e-4),
              "the connection pools MC-DPSK and OFDM frames on one scale");
        c.tick(3000);
        check(c.channelSnrEstimate(2000).frames == 0 && c.channelSnrEstimate().frames == 2,
              "the connection's tick ages the frames");
        c.reset();
        check(c.channelSnrEstimate().frames == 0, "a session reset clears the pool");
    }
    std::printf("%s (%d failures)\n", failures ? "FAIL" : "PASS", failures);
    return failures ? 1 : 0;
}
