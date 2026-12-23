#include "transfer_sweep/accounting.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "link/callsign_item.hpp"
#include "link/file_stream.hpp"
#include "phy/robust.hpp"
#include "rx/data_shape.hpp"

namespace ultra::sweep {

std::size_t StreamLayout::callsignBytes() const {
    return setup == DataSetup::Short ? link::kCallsignItemBytes : 0;
}

std::size_t StreamLayout::bytes() const {
    return setup == DataSetup::Failed ? 0 : callsignBytes() + item_bytes;
}

bool StreamLayout::valid() const {
    return header_bytes >= link::kFileHeaderBytes && header_bytes < item_bytes &&
           item_bytes <= wire::kStreamLimit - callsignBytes();
}

StreamLayout encodedLayout(std::span<const std::uint8_t> file, DataSetup setup) {
    const auto stream = link::encodeFile(file);
    if (!stream) throw std::runtime_error("cannot encode the audit file");
    return {stream->bytes.size(), stream->headerBytes(), setup};
}

// The wire offset is bounded to 24 bits. A bit per stream byte takes at most
// 2 MiB per call and directly represents holes across changes of epoch.
FileCoverage::FileCoverage(StreamLayout stream)
    : seen_(stream.valid() ? stream.bytes() : 0),
      body_start_(stream.callsignBytes() + stream.header_bytes) {}

bool FileCoverage::valid(std::size_t offset, std::size_t length) const {
    return length > 0 && offset <= seen_.size() && length <= seen_.size() - offset;
}

bool FileCoverage::holds(std::size_t offset, std::size_t length) const {
    if (!valid(offset, length)) return false;
    for (std::size_t i = offset; i < offset + length; ++i)
        if (!seen_[i]) return false;
    return true;
}

std::optional<std::vector<FileRange>> FileCoverage::acknowledge(std::size_t offset,
                                                                std::size_t length) {
    if (!valid(offset, length)) return std::nullopt;
    std::vector<FileRange> gaps;
    std::size_t i = offset;
    const std::size_t end = offset + length;
    while (i < end && i < body_start_)
        seen_[i++] = true;
    while (i < end) {
        if (seen_[i]) {
            ++i;
            continue;
        }
        const std::size_t begin = i;
        while (i < end && !seen_[i])
            seen_[i++] = true;
        gaps.push_back({begin - body_start_, i - body_start_});
        covered_ += i - begin;
    }
    return gaps;
}

std::optional<Ceilings> ceilings(const phy::OfdmGeometry& geometry, RungCode code, double snr_db) {
    const Rung* rung = rungOfCode(code);
    if ((code != kNoRung && rung == nullptr) ||
        (geometry != phy::kWideOfdm && geometry != phy::kNarrowOfdm))
        return std::nullopt;
    // Use the same channel for all starts, even when a call crosses waveforms.
    // Scale the 3 kHz noise to the occupied FFT bins. Peak as average is optimistic.
    const auto carriers = static_cast<double>(geometry.carriers);
    const double band = carriers * phy::carrierSpacingHz(geometry);
    const double snr = powerRatioFromDb(snr_db) * kSnrNoiseBandwidthHz / band;
    if (!(snr > 0.0) || !std::isfinite(snr)) return std::nullopt;
    std::optional<double> raw;
    if (rung && isOfdm(*rung)) {
        // All carriers carry coded data for every symbol, including the CP time.
        const double cells =
            carriers * kSampleRateHz / static_cast<double>(phy::symbolSamples(geometry));
        raw = cells * infoBitsPerSymbol(*rung);
    } else if (rung) {
        if (geometry != phy::kWideOfdm) return std::nullopt;
        // One information block over the modem's frame, including its pilots or
        // phase reference. The burst chirp and turnaround are shared overhead.
        const auto frame = rx::robustDataShape(*rung);
        const auto samples =
            phy::robustModem(Band::Wide, frame.modulation).frame_samples(frame.code.air_bits);
        raw = static_cast<double>(frame.code.info_bits) * kSampleRateHz /
              static_cast<double>(samples);
    }
    return Ceilings{band, band * std::log2(1.0 + snr), raw};
}

namespace {

struct Totals {
    double bits = 0.0;
    double seconds = 0.0;
    double rates = 0.0;

    void add(const CallSample& call) {
        const double payload = 8.0 * static_cast<double>(call.delivered_bytes);
        seconds += call.elapsed_s;
        bits += payload;
        rates += payload / call.elapsed_s;
    }
};

// Resample whole calls with the same draw indices for every arm. The central
// 95% uses nearest ranks 250 and 9750 out of 10000, including failed calls.
constexpr std::size_t kDraws = 10000;
RateEstimate estimate(double rate, std::vector<double>& draws) {
    std::ranges::sort(draws);
    return {rate, draws[kDraws / 40 - 1], draws[kDraws - kDraws / 40 - 1]};
}

void resample(CallSummary& summary, const Totals& total, std::span<const CallSample> calls) {
    std::uint64_t state = 0;
    const double count = static_cast<double>(calls.size());
    std::vector<double> rates(kDraws);
    std::vector<double> pooled(kDraws);
    for (std::size_t i = 0; i < kDraws; ++i) {
        Totals draw;
        for (std::size_t j = 0; j < calls.size(); ++j)
            draw.add(calls[splitmix64Next(state) % calls.size()]);
        rates[i] = draw.rates / count;
        pooled[i] = draw.bits / draw.seconds;
    }
    summary.per_seed = estimate(total.rates / count, rates);
    summary.per_airtime = estimate(total.bits / total.seconds, pooled);
}

}  // namespace

std::optional<CallSummary> summarize(std::span<const CallSample> calls) {
    // A single seed supplies no between-call uncertainty.
    if (calls.size() < 2) return std::nullopt;
    CallSummary summary{};
    Totals total;
    double connect_s = 0.0;
    std::size_t connected = 0;
    double transfer_bits = 0.0;
    double transfer_s = 0.0;
    for (const auto& call : calls) {
        if (!(call.elapsed_s > 0.0) || !std::isfinite(call.elapsed_s) ||
            call.delivered_bytes > link::kMaxFileBytes)
            return std::nullopt;
        if (call.connect_s) {
            if (!(*call.connect_s >= 0.0 && *call.connect_s <= call.elapsed_s)) return std::nullopt;
            ++connected;
            connect_s += *call.connect_s;
        } else if (call.delivered_bytes != 0) {
            return std::nullopt;
        }
        if (call.transfer_s.has_value() != (call.delivered_bytes != 0) ||
            (call.transfer_s && !(*call.transfer_s > 0.0 && *call.transfer_s <= call.elapsed_s)))
            return std::nullopt;
        // The start plus the transfer is the sender's FileSent, which the call's end follows.
        // Each is a count of samples, so their sum may exceed it only by rounding, far below
        // half a sample.
        if (call.transfer_s && call.connect_s &&  // a delivery has both (above)
            !(*call.connect_s + *call.transfer_s <= call.elapsed_s + 0.5 / kSampleRateHz))
            return std::nullopt;
        if (call.transfer_s) {
            transfer_bits += 8.0 * static_cast<double>(call.delivered_bytes);
            transfer_s += *call.transfer_s;
        } else {
            ++summary.failures;
            summary.failed_s += call.elapsed_s;
        }
        total.add(call);
    }
    if (!std::isfinite(total.seconds) || !std::isfinite(total.rates)) return std::nullopt;
    if (connected != 0) summary.mean_connect_s = connect_s / static_cast<double>(connected);
    if (transfer_s > 0.0) summary.transfer_bps = transfer_bits / transfer_s;
    resample(summary, total, calls);
    return summary;
}

}  // namespace ultra::sweep
