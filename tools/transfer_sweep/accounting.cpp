#include "transfer_sweep/accounting.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "link/file_stream.hpp"
#include "transfer_sweep/run.hpp"

namespace ultra::sweep {

// The wire offset is bounded to 24 bits. A bit per file byte takes at most
// 2 MiB per call and directly represents holes across changes of epoch.
FileCoverage::FileCoverage(std::size_t file_bytes)
    : seen_(file_bytes <= link::kMaxFileBytes ? file_bytes : 0) {}

std::optional<std::vector<FileRange>> FileCoverage::acknowledge(std::size_t offset,
                                                                std::size_t length) {
    constexpr std::size_t kHeader = link::kFileHeaderBytes;
    const std::size_t size = seen_.size() + kHeader;
    if (seen_.empty() || length == 0 || offset > size || length > size - offset)
        return std::nullopt;
    std::vector<FileRange> gaps;
    std::size_t i = std::max(offset, kHeader) - kHeader;
    const std::size_t end = std::max(offset + length, kHeader) - kHeader;
    while (i < end) {
        if (seen_[i]) {
            ++i;
            continue;
        }
        const std::size_t begin = i;
        while (i < end && !seen_[i])
            seen_[i++] = true;
        gaps.push_back({begin, i});
        covered_ += i - begin;
    }
    return gaps;
}

std::optional<Ceilings> ceilings(const phy::OfdmGeometry& geometry, RungCode code, double snr_db) {
    const Rung* rung = rungOfCode(code);
    if (rung == nullptr || rung->waveform != Waveform::Ofdm ||
        (geometry != phy::kWideOfdm && geometry != phy::kNarrowOfdm))
        return std::nullopt;
    // Channel SNR is PEP over 3 kHz of noise. Scale the noise to the occupied
    // FFT bins. Taking peak as average power gives an optimistic upper bound.
    const auto carriers = static_cast<double>(geometry.carriers);
    const double band = carriers * phy::carrierSpacingHz(geometry);
    const double snr = powerRatioFromDb(snr_db) * kSnrNoiseBandwidthHz / band;
    if (!(snr > 0.0) || !std::isfinite(snr)) return std::nullopt;
    // All carriers carry coded data for every symbol, including the CP time.
    const double cells =
        carriers * kSampleRateHz / static_cast<double>(phy::symbolSamples(geometry));
    return Ceilings{band, band * std::log2(1.0 + snr), cells * infoBitsPerSymbol(*rung)};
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

std::optional<FileVerdict> fileVerdict(const TransferResult& run) {
    if (run.b_received != run.file_taken || run.file_taken != run.file_matches) return std::nullopt;
    if (run.b_end == engine::TransferEnd::FileCorrupt) {
        if (run.b_received) return std::nullopt;
        return FileVerdict::Corrupt;
    }
    return run.b_received ? FileVerdict::Exact : FileVerdict::None;
}

std::optional<CallSummary> summarize(std::span<const CallSample> calls) {
    // A single seed supplies no between-call uncertainty.
    if (calls.size() < 2) return std::nullopt;
    CallSummary summary{};
    Totals total;
    double connect_s = 0.0;
    std::size_t connected = 0;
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
        if (call.delivered_bytes != 0 && call.file_verdict != FileVerdict::Exact)
            return std::nullopt;
        if (call.file_verdict == FileVerdict::Corrupt) ++summary.corrupt_files;
        if (call.delivered_bytes == 0) {
            ++summary.failures;
            summary.failed_s += call.elapsed_s;
        }
        total.add(call);
    }
    if (!std::isfinite(total.seconds) || !std::isfinite(total.rates)) return std::nullopt;
    if (connected != 0) summary.mean_connect_s = connect_s / static_cast<double>(connected);
    resample(summary, total, calls);
    return summary;
}

}  // namespace ultra::sweep
