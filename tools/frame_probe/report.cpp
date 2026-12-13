#include "frame_probe/report.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <optional>
#include <string>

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

// A chirp found is the played frame within this of it: a chirp's start reads within milliseconds,
// and the plan's frames lie a gap of at least a second apart.
constexpr double kMatchToleranceS = 0.25;
// Decoded frames agree on the recording's offset within this (a sound card's drift over a probe).
constexpr double kOffsetAgreementS = 0.1;

const char* modulationName(Modulation modulation) {
    switch (modulation) {
        case Modulation::Fsk16:
            return "16-FSK";
        case Modulation::Dbpsk:
            return "DBPSK";
        case Modulation::Dqpsk:
            return "DQPSK";
        default:
            return "OFDM";
    }
}

const char* orderName(sync::ChirpOrder order) {
    return order == sync::ChirpOrder::DownUp ? "DU" : "UD";
}

// The chirp orders read of the frames sent in one order.
struct OrderTally {
    std::size_t found = 0;  // chirps found at a frame sent in it
    std::size_t right = 0;  // of them, read in it
    std::size_t failed = 0;
    std::size_t failed_right = 0;
};

// The plan's frame that a decoded block is, or the plan's size if none.
std::size_t planIndex(const std::vector<PlannedFrame>& plan, const rx::RxEvent& event) {
    const auto found = std::find_if(plan.begin(), plan.end(), [&](const PlannedFrame& frame) {
        return frame.info == event.info;
    });
    return static_cast<std::size_t>(found - plan.begin());
}

// The recording's offset from the played audio: the truth's, else the one most decoded frames
// agree on (each decoded frame offers one per copy of its planned frame); none with none decoded.
std::optional<double> offsetOf(const PlayedTimes& played, const std::vector<PlannedFrame>& plan,
                               const std::vector<rx::RxEvent>& events) {
    if (played.offset_samples) return played.offset_samples;
    std::vector<double> offsets;
    for (const rx::RxEvent& event : events) {
        const std::size_t index = planIndex(plan, event);
        if (event.kind != rx::RxEventKind::FrameDecoded || index >= plan.size()) continue;
        for (std::size_t copy = 0; copy < played.copies; ++copy) {
            const std::size_t frame = index * played.copies + copy;
            if (frame < played.frame_starts.size())
                offsets.push_back(static_cast<double>(event.evidence.start) -
                                  static_cast<double>(played.frame_starts[frame]));
        }
    }
    std::optional<double> best;
    std::size_t best_votes = 0;
    for (const double offset : offsets) {
        const auto votes =
            static_cast<std::size_t>(std::count_if(offsets.begin(), offsets.end(), [&](double o) {
                return std::abs(o - offset) <= kOffsetAgreementS * kSampleRateHz;
            }));
        if (votes > best_votes) {
            best_votes = votes;
            best = offset;
        }
    }
    return best;
}

// The played frame a chirp found is, if one lies within kMatchToleranceS.
std::optional<std::size_t> playedFrameOf(const rx::RxEvent& event, const PlayedTimes& played,
                                         double offset) {
    const double ratio = played.clock_ratio.value_or(1.0);
    std::optional<std::size_t> nearest;
    double distance = kMatchToleranceS * kSampleRateHz;
    for (std::size_t frame = 0; frame < played.frame_starts.size(); ++frame) {
        const double expected = ratio * static_cast<double>(played.frame_starts[frame]) + offset;
        const double d = std::abs(static_cast<double>(event.evidence.start) - expected);
        if (d <= distance) {
            distance = d;
            nearest = frame;
        }
    }
    return nearest;
}

void printEvent(std::ostream& out, const rx::RxEvent& event, std::size_t index,
                const std::vector<PlannedFrame>& plan, std::optional<sync::ChirpOrder> sent) {
    const rx::FrameEvidence& e = event.evidence;
    const std::string joined = event.copies > 1 ? std::format(" (x{})", event.copies) : "";
    const std::string what =
        event.kind == rx::RxEventKind::FrameDecoded && index < plan.size()
            ? std::format("frame {:3} {}{}", index, probeShapes()[plan[index].shape].name, joined)
            : std::string("FAILED");
    out << std::format(
        "{:9.3f} s  {:36} SNR {:6.2f} dB  carrier {:6.2f} dB  CFO {:8.3f} Hz  "
        "S*TB {:6.0f}  iterations {:2}  chirp {}{}\n",
        secondsFromSamples(e.start), what, e.channel_snr_db, e.carrier_snr_db, e.cfo_hz,
        e.chirp_strength, event.outcome.iterations, orderName(e.chirp_order),
        sent && *sent != e.chirp_order ? std::format(" (sent {})", orderName(*sent)) : "");
    for (const rx::ShapeReading& reading : event.tried)
        out << std::format("{:13}as {:6} {:4}: bit information {:5.3f}  carrier {:6.2f} dB\n", "",
                           modulationName(reading.modulation), reading.code.air_bits,
                           reading.bit_information, reading.carrier_snr_db);
}

void printOrders(std::ostream& out, const std::array<OrderTally, 2>& orders, bool aligned) {
    if (!aligned) {
        out << "chirp order: no decoded frame to place the recording's frames by\n";
        return;
    }
    for (const sync::ChirpOrder order : {sync::ChirpOrder::UpDown, sync::ChirpOrder::DownUp}) {
        const OrderTally& t = orders[order == sync::ChirpOrder::DownUp ? 1 : 0];
        if (t.found == 0) continue;
        out << std::format(
            "chirp order: sent {}, read right {}/{} found ({}/{} of those no shape decoded)\n",
            orderName(order), t.right, t.found, t.failed_right, t.failed);
    }
}

// A reading's mean and spread over the frames that gave it: "-" for a spread of fewer than two.
std::string meanAndSpread(const Stats& stats, int decimals) {
    const std::string spread =
        stats.count >= 2 ? std::format("{:.{}f}", stats.spread(), decimals) : std::string("-");
    return std::format("{:.{}f} ({})", stats.mean(), decimals, spread);
}

// A reading against the truth over the frames that gave it; with none, no reading (never a mean
// of nothing: a level where nothing decoded must not print a 0 and its "error").
struct Reading {
    const char* what;
    const char* unit;
    int decimals;
};

void printAgainstTruth(std::ostream& out, const Reading& reading, double truth, const Stats& read) {
    const auto [what, unit, decimals] = reading;
    if (read.count == 0) {
        out << std::format("{}: true {:.{}f} {}, no decoded frame to read it\n", what, truth,
                           decimals, unit);
        return;
    }
    out << std::format("{}: true {:.{}f} {}, read {:.{}f} {} over {} frames (error {:+.{}f} {})\n",
                       what, truth, decimals, unit, read.mean(), decimals, unit, read.count,
                       read.mean() - truth, decimals, unit);
}

void printSummary(std::ostream& out, const std::vector<ShapeTally>& tallies, std::size_t failed,
                  const Truth& truth) {
    out << "\nshape                                 decoded joined   SNR dB mean (sd)   carrier dB"
           "   CFO Hz mean (sd)\n";
    for (std::size_t s = 0; s < tallies.size(); ++s) {
        const ShapeTally& t = tallies[s];
        const std::string readings =
            t.snr.count == 0 ? std::string("no decoded frame")
                             : std::format("{:17}  {:9.2f}   {}", meanAndSpread(t.snr, 2),
                                           t.carrier.mean(), meanAndSpread(t.cfo, 3));
        out << std::format("{:36} {:3}/{:<3} {:4}   {}\n", probeShapes()[s].name, t.decoded, t.sent,
                           t.joined, readings);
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
    if (truth.snr_db) printAgainstTruth(out, {"channel SNR", "dB", 2}, *truth.snr_db, snr);
    if (truth.dial_offset_hz)
        printAgainstTruth(out, {"dial offset", "Hz", 3}, *truth.dial_offset_hz, cfo);
}

}  // namespace

std::size_t printReport(std::ostream& out, const std::vector<PlannedFrame>& plan,
                        const std::vector<rx::RxEvent>& events, const Truth& truth,
                        const PlayedTimes& played) {
    std::vector<ShapeTally> tallies(probeShapes().size());
    for (const PlannedFrame& frame : plan)
        ++tallies[frame.shape].sent;
    std::size_t failed = 0;
    std::vector<bool> seen(plan.size(), false);
    const std::optional<double> offset = offsetOf(played, plan, events);
    std::array<OrderTally, 2> orders{};
    for (const rx::RxEvent& event : events) {
        const std::size_t index = planIndex(plan, event);
        const std::optional<std::size_t> frame =
            offset ? playedFrameOf(event, played, *offset) : std::nullopt;
        std::optional<sync::ChirpOrder> sent;
        if (frame && *frame / played.copies < plan.size()) {
            sent = plan[*frame / played.copies].order;
            OrderTally& t = orders[*sent == sync::ChirpOrder::DownUp ? 1 : 0];
            const bool right = event.evidence.chirp_order == *sent;
            const bool refused = event.kind != rx::RxEventKind::FrameDecoded;
            t.found += 1;
            t.right += right ? 1 : 0;
            t.failed += refused ? 1 : 0;
            t.failed_right += refused && right ? 1 : 0;
        }
        printEvent(out, event, index, plan, sent);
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
    printOrders(out, orders, offset.has_value());
    std::size_t decoded = 0;
    for (const ShapeTally& t : tallies)
        decoded += t.decoded;
    return plan.size() - decoded;
}

}  // namespace ultra::probe
