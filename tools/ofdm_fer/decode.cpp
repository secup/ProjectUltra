#include "ofdm_fer/decode.hpp"

#include <algorithm>
#include <cmath>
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

// One read: the estimate (given, or from the pilots and `data`), the soft cells and the decode,
// its hard decisions into `decoded`. None when the inputs do not fit.
std::optional<fec::DecodeOutcome> readOnce(const phy::OfdmTables& tables, fec::Codec& codec,
                                           const Heard& heard,
                                           std::span<const phy::DataSymbol> data,
                                           std::span<const std::uint8_t> sent,
                                           std::vector<std::uint8_t>& decoded) {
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
    std::vector<float> llrs(tables.shape.air_bits);
    phy::ofdmLlrs(tables, soft, llrs);
    decoded.assign(sent.size(), 0);
    return codec.decode(llrs, {.accepts = sameInfo, .context = &sent}, decoded);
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

void decodeHeard(const phy::OfdmTables& tables, fec::Codec& codec, const Heard& heard,
                 std::span<const std::uint8_t> sent, bool redecode, FrameResult& result) {
    std::vector<std::uint8_t> decoded;
    const auto first = readOnce(tables, codec, heard, heard.data, sent, decoded);
    if (!first) return;
    result.decoded = first->stop == fec::DecodeStop::Accepted;
    result.iterations = first->iterations;
    if (result.decoded || !redecode) return;
    // The failed read's own decisions as the data cells, then the frame read again.
    const std::vector<phy::DataSymbol> guessed = knownData(tables, codec, decoded);
    const auto second = readOnce(tables, codec, heard, guessed, sent, decoded);
    if (!second) return;
    result.decoded = second->stop == fec::DecodeStop::Accepted;
    result.iterations += second->iterations;
}

}  // namespace ultra::ofdmfer
