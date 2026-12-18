// A radio's dial moving in the middle of a call (docs/design/sim.md, Dial changes): the file still
// arrives whole. On the air v1 lost whole sessions to a receiver's clock jumping 4 Hz, its
// certified CFO never moving again. Every v2 OFDM burst still carries its chirp anchor (link's
// DataSender), so today each burst measures its CFO afresh; these calls are the ones S7's
// chirpless bursts, read at rx's CfoTracker value, must keep. B's radio moves
// (Radios::dial_change), A's holds: the step reaches B's receiver and B's ACKs alike.

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "sim/dial_profile.hpp"
#include "transfer_sweep/run.hpp"
#include "transfer_sweep/trace.hpp"

namespace ultra::sweep {

namespace {

constexpr double kDialHz = 7.3;  // the radios' fixed offset, B above A

struct Swing {
    RungCode rung;
    double snr_db;
    std::size_t bytes;
    double timeout_s;
    sim::DialProfile change;  // B's dial over air time
};

TransferCell cellOf(const Swing& swing) {
    TransferCell cell;
    const PathSetting path{.snr_db = swing.snr_db, .level = {}};
    cell.paths = {path, path};
    cell.first_rung = swing.rung;
    cell.file_bytes = swing.bytes;
    cell.timeout_s = swing.timeout_s;
    cell.radios.dial_hz = kDialHz;
    cell.radios.dial_change = swing.change;
    return cell;
}

// What each station heard from `from_s` on, for a call that failed: where the step bit.
void report(const std::vector<Record>& log, double from_s) {
    for (const char station : {'A', 'B'}) {
        int decoded = 0;
        int failed = 0;
        int descriptors = 0;
        int lost = 0;
        int answered = 0;
        int missed = 0;
        for (const Record& record : log) {
            if (record.station != station || secondsFromSamples(record.at) < from_s) continue;
            decoded += record.kind == Observation::Decoded;
            failed += record.kind == Observation::Failed;
            descriptors += record.kind == Observation::Descriptor;
            lost += record.kind == Observation::LostDescriptor;
            answered += record.kind == Observation::Answered;
            missed += record.kind == Observation::Missed;
            if (record.kind == Observation::TransferFailed)
                std::fprintf(stderr, "  %c TransferFailed at %.2f s\n", station,
                             secondsFromSamples(record.at));
        }
        std::fprintf(stderr,
                     "  %c from %.1f s: decoded %d, failed %d, descriptors %d, lost %d, ACKs "
                     "answered %d, missed %d\n",
                     station, from_s, decoded, failed, descriptors, lost, answered, missed);
    }
}

// The call delivers its file, and the dial moved while its data flowed.
void checkThrough(const Swing& swing, std::uint64_t seed, double moved_s) {
    std::vector<Record> log;
    const TransferResult result = runTransfer(cellOf(swing), seed, &log);
    CHECK(result.delivered);
    CHECK(result.connected_s < moved_s && moved_s < result.sent_s);
    if (!result.delivered) report(log, moved_s);
}

}  // namespace

// Wideband QPSK R1/2 at 20 dB, 4 KiB: B's dial steps 4 Hz up in the middle of the data.
ULTRA_ISOLATED_TEST(aWidebandCallKeepsItsFileThroughAFourHertzStep) {
    constexpr double kStepS = 40.0;
    checkThrough({.rung = RungCode{5},
                  .snr_db = 20.0,
                  .bytes = 4096,
                  .timeout_s = 300.0,
                  .change = sim::dialStep(kStepS, 4.0)},
                 1001, kStepS);
}

// The spread rung at 0 dB, 300 bytes: every robust burst is chirped, so the step is read afresh.
ULTRA_ISOLATED_TEST(aRobustCallKeepsItsFileThroughAFourHertzStep) {
    constexpr double kStepS = 30.0;
    checkThrough({.rung = RungCode{1},
                  .snr_db = 0.0,
                  .bytes = 300,
                  .timeout_s = 300.0,
                  .change = sim::dialStep(kStepS, 4.0)},
                 1, kStepS);
}

// A dial warming up at the tracker's design rate, 0.05 Hz/s (sync.md, CfoTracker), for the whole
// call: 2 Hz by the 40th second, every burst a little further from the last.
ULTRA_ISOLATED_TEST(aWidebandCallKeepsItsFileThroughADrift) {
    constexpr double kHorizonS = 300.0;
    checkThrough({.rung = RungCode{5},
                  .snr_db = 20.0,
                  .bytes = 4096,
                  .timeout_s = kHorizonS,
                  .change = sim::DialProfile(
                      {{.t_s = 0.0, .hz = 0.0}, {.t_s = kHorizonS, .hz = 0.05 * kHorizonS}})},
                 1001, 20.0);
}

}  // namespace ultra::sweep
