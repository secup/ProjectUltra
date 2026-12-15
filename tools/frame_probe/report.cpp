#include "frame_probe/report.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <optional>
#include <string>

#include "base/units.hpp"
#include "frame_probe/match.hpp"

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

const char* modulationName(Modulation modulation) {
    switch (modulation) {
        case Modulation::Fsk16:
            return "16-FSK";
        case Modulation::Dbpsk:
            return "DBPSK";
        case Modulation::Dqpsk:
            return "DQPSK";
        case Modulation::Spread:
            return "spread";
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

// Each chirp found against the frame played there, and how its order read; or why no chirp
// could be placed.
void printOrders(std::ostream& out, const std::array<OrderTally, 2>& orders,
                 const Alignment& alignment, const Matches& matches, std::size_t played) {
    if (!alignment.offset) {
        out << (alignment.ambiguous
                    ? "chirp order: the recording's place is ambiguous (two offsets tie), no chirp "
                      "placed\n"
                    : "chirp order: no decoded frame to place the recording's frames by\n");
        return;
    }
    if (alignment.fitted > 0)
        out << std::format(
            "recording clock: {:+.1f} ppm against the player's, fitted to {} "
            "decoded frames\n",
            (alignment.ratio - 1.0) * 1e6, alignment.fitted);
    else if (alignment.voted_at)
        out << "recording clock: offset voted, rate unknown\n";
    const std::size_t assessable = played - matches.limited_frames;
    out << std::format(
        "chirps placed: {} at a played frame, {} near none, {} second at one; played frames "
        "with no chirp: {} of {}\n",
        assessable - matches.missed, matches.outside, matches.second, matches.missed, assessable);
    if (matches.limited_frames > 0)
        out << std::format(
            "ALIGNMENT-LIMITED: {} exceeds {:.2f} s for "
            "{} of {} played frames. Excluded those frames and {} unplaced chirps in their "
            "bands.\n",
            alignment.voted_at ? "unknown rate and lock error give a timing bound that"
                               : "the fitted clock's 3-sigma uncertainty",
            kMatchToleranceS, matches.limited_frames, played, matches.limited_events);
    if (matches.decoded_outside > 0)
        out << std::format(
            "ALIGNMENT-LIMITED: {} decoded frames lie near no played frame's place (too few "
            "decoded to fit the recording's clock, or a slope beyond {:.0f} ppm): the counts "
            "above are the alignment's, not the receiver's\n",
            matches.decoded_outside, kMaxClockOffsetPpm);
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
    const Alignment alignment = alignmentOf(played, plan, events);
    const Matches matches = alignment.offset ? matchEvents(events, played, alignment) : Matches{};
    std::array<OrderTally, 2> orders{};
    for (std::size_t e = 0; e < events.size(); ++e) {
        const rx::RxEvent& event = events[e];
        const std::size_t index = planIndex(plan, event);
        const std::optional<std::size_t> frame =
            alignment.offset ? matches.frame_of_event[e] : std::nullopt;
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
    printOrders(out, orders, alignment, matches, played.frame_starts.size());
    std::size_t decoded = 0;
    for (const ShapeTally& t : tallies)
        decoded += t.decoded;
    return plan.size() - decoded;
}

}  // namespace ultra::probe
