#include "ofdm_fer/decode.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "base/bits.hpp"
#include "ofdm_fer/genie.hpp"
#include "phy/ofdm_soft_data.hpp"
#include "phy/soft_bits.hpp"

namespace ultra::ofdmfer {

namespace {

// The mean over the carriers of 10 log10(read / base), over the carriers where both are above 0.
double meanRiseDb(std::span<const double> read, std::span<const double> base) {
    double sum = 0.0;
    std::size_t n = 0;
    for (std::size_t k = 0; k < read.size() && k < base.size(); ++k) {
        if (!(read[k] > 0.0 && base[k] > 0.0)) continue;
        sum += 10.0 * std::log10(read[k] / base[k]);
        ++n;
    }
    return n == 0 ? 0.0 : sum / static_cast<double>(n);
}

bool sameInfo(std::span<const std::uint8_t> info, const void* context) {
    const auto* sent = static_cast<const std::span<const std::uint8_t>*>(context);
    return std::ranges::equal(info, *sent);
}

// What one read leaves: its hard decisions, the soft bits it decoded and, when asked, the
// decoder's posterior of every air bit.
struct Read {
    std::vector<std::uint8_t> decoded;
    std::vector<float> llrs;
    std::vector<float> posterior;
};

// One read: the estimate (given, or from the pilots and `data`), the soft cells and the decode
// into `read` (the posterior too when `read.posterior` is sized). None when the inputs do not fit.
std::optional<fec::DecodeOutcome> readOnce(const FrameDecoder& decoder, const Heard& heard,
                                           std::span<const phy::DataSymbol> data,
                                           std::span<const std::uint8_t> sent, Read& read) {
    const auto& tables = decoder.tables;
    const phy::ChannelInputs inputs{.lts = heard.lts,
                                    .noise = heard.noise,
                                    .prior = heard.prior,
                                    .stride = heard.stride,
                                    .observations = heard.observations,
                                    .fit = heard.fit,
                                    .data = data};
    phy::ChannelEstimate estimate;
    if (heard.given != nullptr)
        estimate = *heard.given;
    else if (!phy::estimateChannel(tables, *heard.cells, inputs, estimate))
        return std::nullopt;
    phy::OfdmSoftCells soft;
    phy::ofdmSoftCells(tables, *heard.cells, estimate, {.per_carrier = heard.noise}, soft);
    read.llrs.assign(tables.shape.air_bits, 0.0F);
    phy::ofdmLlrs(tables, soft, read.llrs);
    read.decoded.assign(sent.size(), 0);
    return decoder.codec.decode(read.llrs, {.accepts = sameInfo, .context = &sent}, read.decoded,
                                {}, read.posterior);
}

}  // namespace

double scaledExtrinsic(float posterior, float input, double scale) {
    return scale * (static_cast<double>(posterior) - static_cast<double>(input));
}

std::size_t reliabilityBin(double magnitude) {
    std::size_t bin = kReliabilityEdges.size() - 1;
    while (bin > 0 && magnitude < kReliabilityEdges[bin])
        --bin;
    return bin;
}

namespace {

// ln(1 + e^x) without overflow.
double softplus(double x) {
    return x > 0.0 ? x + std::log1p(std::exp(-x)) : std::log1p(std::exp(x));
}

const char* stopName(fec::DecodeStop stop) {
    switch (stop) {
        case fec::DecodeStop::Accepted:
            return "Accepted";
        case fec::DecodeStop::Converged:
            return "Converged";
        case fec::DecodeStop::Exhausted:
            return "Exhausted";
        case fec::DecodeStop::NoEnergy:
            return "NoEnergy";
    }
    return "?";
}

// The scaled extrinsic LLRs against the bits sent, by |L| bin (FrameReliability::bins); bits
// whose posterior or input is not finite (known bits) are left out.
std::vector<double> reliabilityOf(const phy::OfdmTables& tables, const fec::Codec& codec,
                                  const Read& read, std::span<const std::uint8_t> sent,
                                  double scale) {
    std::vector<std::uint8_t> air((tables.shape.air_bits + 7) / 8);
    codec.encode(sent, air);
    std::vector<double> bins(kReliabilitySums * kReliabilityEdges.size(), 0.0);
    for (std::size_t a = 0; a < tables.shape.air_bits; ++a) {
        if (!std::isfinite(read.posterior[a]) || !std::isfinite(read.llrs[a])) continue;
        const double l = scaledExtrinsic(read.posterior[a], read.llrs[a], scale);
        const double truth = bitOf(air, a) != 0 ? -1.0 : 1.0;
        const double magnitude = std::abs(l);
        double* sums = &bins[kReliabilitySums * reliabilityBin(magnitude)];
        sums[0] += 1.0;
        sums[1] += l == 0.0 ? 0.5 : (l * truth < 0.0 ? 1.0 : 0.0);
        sums[2] += 1.0 / (1.0 + std::exp(magnitude));
        sums[3] += softplus(-truth * l);
    }
    return bins;
}

}  // namespace

void readResiduals(const phy::OfdmTables& tables, Heard& heard, FrameResult& result) {
    phy::ResidualNoise where_the_data_is = phy::residualNoise(tables, *heard.cells,
                                                              {.lts = heard.lts,
                                                               .noise = heard.noise,
                                                               .prior = heard.prior,
                                                               .stride = heard.stride,
                                                               .observations = heard.observations});
    if (phy::coverageOf(where_the_data_is, tables.shape.geometry.carriers) ==
        phy::ResidualCoverage::None)
        return;
    result.residual_read = true;
    result.uncovered = where_the_data_is.uncovered;
    result.residual_rise_db = meanRiseDb(where_the_data_is.noise, heard.noise);
    heard.noise = std::move(where_the_data_is.noise);
}

std::vector<phy::DataSymbol> knownData(const phy::OfdmTables& tables, const fec::Codec& codec,
                                       std::span<const std::uint8_t> info) {
    std::vector<std::uint8_t> air((tables.shape.air_bits + 7) / 8);
    codec.encode(info, air);
    const std::vector<dsp::Complex> cells = phy::sentCells(tables, air);
    std::vector<phy::DataSymbol> data;
    for (std::size_t i = 0; i < tables.roles.size(); ++i) {
        const std::int32_t role = tables.roles[i];
        if (role < 0) continue;
        if (data.size() <= static_cast<std::size_t>(role))
            data.resize(static_cast<std::size_t>(role) + 1);
        data[static_cast<std::size_t>(role)] = {.mean = cells[i], .variance = 0.0F};
    }
    return data;
}

std::vector<double> errorProfile(const phy::OfdmTables& tables, const Heard& heard,
                                 const phy::ChannelEstimate& truth) {
    phy::ChannelEstimate estimate;
    if (!phy::estimateChannel(tables, *heard.cells,
                              {.lts = heard.lts,
                               .noise = heard.noise,
                               .prior = heard.prior,
                               .stride = heard.stride,
                               .observations = heard.observations,
                               .fit = heard.fit},
                              estimate) ||
        estimate.h.size() != truth.h.size())
        return {};
    const std::size_t carriers = tables.shape.geometry.carriers;
    std::vector<double> profile(estimate.h.size() / carriers, 0.0);
    for (std::size_t s = 0; s < profile.size(); ++s) {
        double error = 0.0;
        double power = 0.0;
        for (std::size_t c = 0; c < carriers; ++c) {
            const std::size_t i = s * carriers + c;
            error +=
                std::norm(std::complex<double>(estimate.h[i]) - std::complex<double>(truth.h[i]));
            power += std::norm(std::complex<double>(truth.h[i]));
        }
        profile[s] = power > 0.0 ? error / power : 0.0;
    }
    return profile;
}

void decodeHeard(const FrameDecoder& decoder, const Heard& heard,
                 std::span<const std::uint8_t> sent, Redecode redecode, FrameResult& result) {
    const auto& tables = decoder.tables;
    Read read;
    if (redecode == Redecode::Soft) read.posterior.assign(tables.shape.air_bits, 0.0F);
    const auto first = readOnce(decoder, heard, heard.data, sent, read);
    if (!first) return;
    result.bit_information = phy::bitInformation(read.llrs);
    result.decoded = first->stop == fec::DecodeStop::Accepted;
    result.iterations = first->iterations;
    // A soft bit with no information re-reads nothing (rx skips NoEnergy).
    const bool reread =
        !result.decoded && redecode != Redecode::None && first->stop != fec::DecodeStop::NoEnergy;
    if (redecode == Redecode::Soft)
        result.reliability = FrameReliability{
            .first_decoded = result.decoded,
            .stop = stopName(first->stop),
            .attempted = reread,
            .bins = reread ? reliabilityOf(tables, decoder.codec, read, sent, heard.extrinsic_scale)
                           : std::vector<double>{}};
    if (!reread) return;
    // The failed read's own decode as the data cells (its hard decisions re-encoded, or its
    // bits' extrinsic information as soft symbols), then the frame read again.
    const std::vector<phy::DataSymbol> guessed =
        redecode == Redecode::Soft
            ? phy::extrinsicSymbols(tables, read.llrs, read.posterior, heard.extrinsic_scale)
            : knownData(tables, decoder.codec, read.decoded);
    read.posterior.clear();
    const auto second = readOnce(decoder, heard, guessed, sent, read);
    if (!second) return;
    result.decoded = second->stop == fec::DecodeStop::Accepted;
    result.iterations += second->iterations;
}

}  // namespace ultra::ofdmfer
