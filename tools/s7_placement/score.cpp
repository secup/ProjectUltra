#include <cmath>
#include <iomanip>
#include <ostream>
#include <stdexcept>

#include "s7_placement/placement.hpp"

namespace ultra::placement {
namespace {

using Kind = rx::RxEventKind;

bool header(const rx::RxEvent& e) {
    return e.kind == Kind::DescriptorDecoded || e.kind == Kind::DescriptorLost;
}

bool decoded(const rx::RxEvent& e) {
    return e.kind == Kind::DescriptorDecoded || e.kind == Kind::FrameDecoded;
}

// These are timing labels, not truth supplied to the receiver. A pair lying wholly before the
// causal signal is noise. A displaced maximum outside the two lobes remains unresolved.
void countRead(Score& counts, const Recording& rec, const sync::LtsCandidate& c) {
    constexpr auto kSymbol = static_cast<SampleTime>(phy::symbolSamples(kGeometry));
    const SampleTime t = c.raw_peak - static_cast<SampleTime>(rec.filter_delay) - rec.first;
    const auto in_lobe = [](SampleTime s) {
        return std::abs(s) < kLobe || std::abs(s - kDelay) < kLobe;
    };
    if (c.raw_peak + 2 * kSymbol <= rec.lead)
        ++counts.noise_reads;
    else if (in_lobe(t))
        ++counts.pair_reads;
    else if (in_lobe(t + kSymbol) || in_lobe(t - kSymbol))
        ++counts.ghost_reads;
    else
        ++counts.other_reads;
}

void writeEvidence(std::ostream& out, const Recording& rec, const Pass& pass) {
    const auto ref = rec.first + static_cast<SampleTime>(rec.filter_delay);
    for (std::size_t i = 0; i < pass.candidates.size(); ++i) {
        const auto& c = pass.candidates[i];
        if (i != 0) out << '|';
        out << c.raw_peak - ref << ':' << c.peak - ref << ':' << c.statistic << ':'
            << c.origin - ref << ':' << c.at_window_end << ':' << (i < pass.work.structure_reads);
    }
    out << ',';
    for (std::size_t i = 0; i < pass.events.size(); ++i) {
        const auto& event = pass.events[i];
        if (i != 0) out << '|';
        out << (header(event) ? 'H' : 'D') << ':' << event.member << ':' << decoded(event) << ':'
            << event.evidence.start - rec.first << ':' << event.last;
    }
}

}  // namespace

Score score(const Recording& recording, const Pass& pass) {
    Score result{};
    if (pass.work.structure_reads > pass.candidates.size())
        throw std::logic_error("missing descriptor trace");
    for (std::size_t i = 0; i < pass.work.structure_reads; ++i)
        countRead(result, recording, pass.candidates[i]);
    for (const auto& e : pass.events) {
        if (!header(e) && e.member >= kMembers) {
            ++result.spurious;
            continue;
        }
        const auto slot = header(e) ? 0 : e.member + 1;
        if (++result.seen[slot] > 1) ++result.duplicates;
        const bool correct = decoded(e) && e.info == recording.blocks[slot];
        if (decoded(e) && !correct) ++result.wrong;
        result.exact[slot] = correct && result.seen[slot] == 1;
    }
    return result;
}

void writeHeader(std::ostream& out) {
    out << "rung,snr_db,prior_error_hz,tap_set,seed,audio_crc,first,from,to,end_offset,"
           "candidates,reads,primaries,retries,hypotheses,pair_reads,noise_reads,ghost_reads,"
           "other_reads,header_seen,header_exact,data0_seen,data0_exact,data1_seen,data1_exact,"
           "duplicates,wrong,spurious,receiver_cpu_s,candidate_trace,event_trace\n";
}

void writeRow(std::ostream& out, const Cell& cell, const Recording& rec, const Pass& pass) {
    const auto counts = score(rec, pass);
    const auto& w = pass.work;
    out << std::setprecision(17) << static_cast<unsigned>(cell.rung.value) << ',' << cell.snr_db
        << ',' << cell.error_hz << ',' << cell.taps.name << ',' << rec.seed << ',' << rec.audio_crc
        << ',' << rec.first << ',' << pass.window.from << ',' << pass.window.to << ','
        << pass.window.to - rec.first << ',' << w.structure_candidates << ',' << w.structure_reads
        << ',' << w.structure_primaries << ',' << w.structure_retries << ','
        << w.structure_hypotheses << ',' << counts.pair_reads << ',' << counts.noise_reads << ','
        << counts.ghost_reads << ',' << counts.other_reads;
    for (std::size_t i = 0; i < counts.seen.size(); ++i)
        out << ',' << counts.seen[i] << ',' << counts.exact[i];
    out << ',' << counts.duplicates << ',' << counts.wrong << ',' << counts.spurious << ','
        << pass.cpu_s << ',';
    writeEvidence(out, rec, pass);
    out << '\n';
}

}  // namespace ultra::placement
