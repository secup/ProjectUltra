#include "frame_probe/report.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>

#include "base/units.hpp"

namespace ultra::probe {

namespace {

// Running mean and spread of one reading.
struct Stats {
    std::size_t count = 0;
    double sum = 0.0;
    double squares = 0.0;
    void add(double x) {
        ++count;
        sum += x;
        squares += x * x;
    }
    double mean() const { return count > 0 ? sum / static_cast<double>(count) : 0.0; }
    double spread() const {
        if (count < 2) return 0.0;
        const double m = mean();
        return std::sqrt(std::max(
            0.0, (squares - static_cast<double>(count) * m * m) / static_cast<double>(count - 1)));
    }
};

struct ShapeTally {
    std::size_t sent = 0;
    std::size_t decoded = 0;  // distinct planned frames, by any reception
    std::size_t joined = 0;   // of them, first decoded by joining receptions
    Stats snr;
    Stats carrier;
    Stats cfo;
};

// The plan's frame that a decoded block is, or the plan's size if none.
std::size_t planIndex(const std::vector<PlannedFrame>& plan, const rx::RxEvent& event) {
    const auto found = std::find_if(plan.begin(), plan.end(), [&](const PlannedFrame& frame) {
        return frame.info == event.info;
    });
    return static_cast<std::size_t>(found - plan.begin());
}

void printEvent(std::ostream& out, const rx::RxEvent& event, std::size_t index,
                const std::vector<PlannedFrame>& plan) {
    const rx::FrameEvidence& e = event.evidence;
    const std::string joined = event.copies > 1 ? std::format(" (x{})", event.copies) : "";
    const std::string what =
        event.kind == rx::RxEventKind::FrameDecoded && index < plan.size()
            ? std::format("frame {:3} {}{}", index, probeShapes()[plan[index].shape].name, joined)
            : std::string("FAILED");
    out << std::format(
        "{:9.3f} s  {:36} SNR {:6.2f} dB  carrier {:6.2f} dB  CFO {:8.3f} Hz  "
        "S*TB {:6.0f}  iterations {}\n",
        secondsFromSamples(e.start), what, e.channel_snr_db, e.carrier_snr_db, e.cfo_hz,
        e.chirp_strength, event.outcome.iterations);
}

void printSummary(std::ostream& out, const std::vector<ShapeTally>& tallies, std::size_t failed,
                  const Truth& truth) {
    out << "\nshape                                 decoded joined   SNR mean (sd)     carrier   "
           "CFO "
           "mean (sd)\n";
    for (std::size_t s = 0; s < tallies.size(); ++s) {
        const ShapeTally& t = tallies[s];
        out << std::format(
            "{:36} {:3}/{:<3} {:4}   {:6.2f} ({:4.2f}) dB  {:6.2f} dB  {:8.3f} ({:5.3f}) Hz\n",
            probeShapes()[s].name, t.decoded, t.sent, t.joined, t.snr.mean(), t.snr.spread(),
            t.carrier.mean(), t.cfo.mean(), t.cfo.spread());
    }
    out << std::format("chirps found with no frame decoded: {}\n", failed);
    Stats snr;
    Stats cfo;
    for (const ShapeTally& t : tallies) {
        snr.sum += t.snr.sum;
        snr.count += t.snr.count;
        cfo.sum += t.cfo.sum;
        cfo.count += t.cfo.count;
    }
    if (truth.snr_db)
        out << std::format("channel SNR: true {:.2f} dB, read {:.2f} dB (error {:+.2f} dB)\n",
                           *truth.snr_db, snr.mean(), snr.mean() - *truth.snr_db);
    if (truth.dial_offset_hz)
        out << std::format("dial offset: true {:.3f} Hz, read {:.3f} Hz (error {:+.3f} Hz)\n",
                           *truth.dial_offset_hz, cfo.mean(), cfo.mean() - *truth.dial_offset_hz);
}

}  // namespace

std::size_t printReport(std::ostream& out, const std::vector<PlannedFrame>& plan,
                        const std::vector<rx::RxEvent>& events, const Truth& truth) {
    std::vector<ShapeTally> tallies(probeShapes().size());
    for (const PlannedFrame& frame : plan)
        ++tallies[frame.shape].sent;
    std::size_t failed = 0;
    std::vector<bool> seen(plan.size(), false);
    for (const rx::RxEvent& event : events) {
        const std::size_t index = planIndex(plan, event);
        printEvent(out, event, index, plan);
        if (event.kind != rx::RxEventKind::FrameDecoded || index >= plan.size()) {
            ++failed;
            continue;
        }
        ShapeTally& t = tallies[plan[index].shape];
        if (!seen[index]) {
            seen[index] = true;
            ++t.decoded;
            t.joined += event.copies > 1 ? 1 : 0;
        }
        t.snr.add(event.evidence.channel_snr_db);
        t.carrier.add(event.evidence.carrier_snr_db);
        t.cfo.add(event.evidence.cfo_hz);
    }
    printSummary(out, tallies, failed, truth);
    std::size_t decoded = 0;
    for (const ShapeTally& t : tallies)
        decoded += t.decoded;
    return plan.size() - decoded;
}

}  // namespace ultra::probe
