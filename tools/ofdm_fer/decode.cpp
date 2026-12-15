#include "ofdm_fer/decode.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "ofdm_fer/genie.hpp"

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
std::optional<fec::DecodeOutcome> readOnce(const phy::OfdmTables& tables, fec::Codec& codec,
                                           const Heard& heard,
                                           std::span<const phy::DataSymbol> data,
                                           std::span<const std::uint8_t> sent, Read& read) {
    const phy::ChannelInputs inputs{.lts = heard.lts,
                                    .noise = heard.noise,
                                    .prior = heard.prior,
                                    .stride = heard.stride,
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
    return codec.decode(read.llrs, {.accepts = sameInfo, .context = &sent}, read.decoded, {},
                        read.posterior);
}

// P(bit = 0) of an LLR (positive: 0), exact at +-infinity.
double zeroProbability(float llr) {
    return 1.0 / (1.0 + std::exp(-static_cast<double>(llr)));
}

// Each data cell's symbol from its bits' extrinsic information (the decoder's posterior less the
// soft bit it was given, so the cell's own observation is not counted twice): the constellation's
// mean and variance under the bits' independent probabilities. A label's bits past the air bits
// are 0, as the modulator sends them.
std::vector<phy::DataSymbol> softData(const phy::OfdmTables& tables, const Read& read) {
    const phy::Constellation& k = tables.constellation;
    const std::size_t air_bits = tables.shape.air_bits;
    // One symbol for each of the tables' data cells, as estimateChannel takes them.
    const auto cells = static_cast<std::size_t>(std::count_if(
        tables.roles.begin(), tables.roles.end(), [](std::int32_t r) { return r >= 0; }));
    std::vector<phy::DataSymbol> data(cells);
    std::vector<double> p0(k.bits);
    for (std::size_t d = 0; d < cells; ++d) {
        for (std::size_t b = 0; b < k.bits; ++b) {
            const std::size_t a = d * k.bits + b;
            p0[b] = a < air_bits ? zeroProbability(read.posterior[a] - read.llrs[a]) : 1.0;
        }
        std::complex<double> mean = 0.0;
        double power = 0.0;
        for (std::size_t label = 0; label < k.points.size(); ++label) {
            double p = 1.0;
            for (std::size_t b = 0; b < k.bits; ++b)
                p *= ((label >> (k.bits - 1 - b)) & 1U) == 0 ? p0[b] : 1.0 - p0[b];
            const std::complex<double> x(k.points[label]);
            mean += p * x;
            power += p * std::norm(x);
        }
        data[d] = {.mean = dsp::Complex(mean),
                   .variance = static_cast<float>(std::max(0.0, power - std::norm(mean)))};
    }
    return data;
}

}  // namespace

void readResiduals(const phy::OfdmTables& tables, Heard& heard, FrameResult& result) {
    phy::ResidualNoise where_the_data_is = phy::residualNoise(
        tables, *heard.cells,
        {.lts = heard.lts, .noise = heard.noise, .prior = heard.prior, .stride = heard.stride});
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
    const std::vector<dsp::Complex> cells = sentCells(tables, air);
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

void decodeHeard(const phy::OfdmTables& tables, fec::Codec& codec, const Heard& heard,
                 std::span<const std::uint8_t> sent, Redecode redecode, FrameResult& result) {
    Read read;
    if (redecode == Redecode::Soft) read.posterior.assign(tables.shape.air_bits, 0.0F);
    const auto first = readOnce(tables, codec, heard, heard.data, sent, read);
    if (!first) return;
    result.decoded = first->stop == fec::DecodeStop::Accepted;
    result.iterations = first->iterations;
    if (result.decoded || redecode == Redecode::None) return;
    // The failed read's own decode as the data cells (its hard decisions re-encoded, or its
    // bits' extrinsic information as soft symbols), then the frame read again.
    const std::vector<phy::DataSymbol> guessed = redecode == Redecode::Soft
                                                     ? softData(tables, read)
                                                     : knownData(tables, codec, read.decoded);
    read.posterior.clear();
    const auto second = readOnce(tables, codec, heard, guessed, sent, read);
    if (!second) return;
    result.decoded = second->stop == fec::DecodeStop::Accepted;
    result.iterations += second->iterations;
}

}  // namespace ultra::ofdmfer
