// The inputs a frame's channel estimate and residual reading are read from (channelInputsFit):
// what does not fit is refused in every build before anything is read.

#include <cstddef>
#include <cstdio>
#include <limits>
#include <vector>

#include "check.hpp"
#include "dsp/fft.hpp"
#include "ofdm_estimate_fixture.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"

namespace ultra::phy {

namespace {

using test::kOfdmCases;
using test::qpskTables;

}  // namespace

namespace {

// A frame's inputs that fit (channelInputsFit): wideband QPSK tables, cells of the frame's size,
// a heard LTS reading, a noise per carrier, the AWGN prior, the symbol stride.
struct Inputs {
    OfdmTables tables = qpskTables(kWideOfdm);
    OfdmCells cells;
    LtsReading lts;
    std::vector<double> noise = std::vector<double>(kWideOfdm.carriers, 0.01);
    ChannelPrior prior = kOfdmCases[0].prior;
    double stride = static_cast<double>(symbolSamples(kWideOfdm));

    Inputs() {
        const std::size_t symbols = kLtsSymbols + dataSymbols(tables.shape);
        cells.carriers = kWideOfdm.carriers;
        cells.y.assign(symbols * kWideOfdm.carriers, dsp::Complex(1.0F, 0.0F));
        cells.heard.assign(symbols, 1);
        lts.heard = true;
        lts.channel.assign(kWideOfdm.carriers, dsp::Complex(1.0F, 0.0F));
        lts.difference.assign(kWideOfdm.carriers, 0.01);
    }
    ChannelInputs channel() const {
        return {.lts = &lts, .noise = noise, .prior = prior, .stride = stride};
    }
};

// Both readers refuse `bad`: no estimate (emptied, false) and no residual reading.
bool refused(const Inputs& bad) {
    ChannelEstimate estimate{.h = {dsp::Complex(1.0F, 0.0F)}, .error = {1.0}};
    const ChannelInputs channel = bad.channel();
    const bool estimated = estimateChannel(bad.tables, bad.cells, channel, estimate);
    return !channelInputsFit(bad.tables, bad.cells, channel) && !estimated && estimate.h.empty() &&
           estimate.error.empty() && residualNoise(bad.tables, bad.cells, channel).noise.empty();
}

}  // namespace

// Inputs that do not fit are refused in every build before anything is read: no LTS reading, one
// not heard or short; no noise, a short one, NaN or negative; cells of 0 or 1 symbol, of another
// carrier count or short; tables with fewer roles than the cells' data symbols; a NaN or negative
// prior; a stride of 0 or NaN. A noise of exactly 0 (digital silence) fits.
ULTRA_TEST(inputsThatDoNotFitAreRefused) {
    const Inputs good;
    CHECK(channelInputsFit(good.tables, good.cells, good.channel()));
    Inputs zero = good;
    zero.noise.assign(kWideOfdm.carriers, 0.0);
    ChannelEstimate estimate;
    CHECK(estimateChannel(zero.tables, zero.cells, zero.channel(), estimate));
    std::vector<Inputs> bad(18, good);
    bad[0].lts.heard = false;
    bad[1].lts.channel.pop_back();
    bad[2].noise.clear();
    bad[3].noise.pop_back();
    bad[4].noise[7] = std::numeric_limits<double>::quiet_NaN();
    bad[5].noise[7] = -1e-9;
    bad[6].cells.y.resize(0);
    bad[6].cells.heard.resize(0);
    bad[7].cells.y.resize(kWideOfdm.carriers);
    bad[7].cells.heard.resize(1);
    bad[8].cells.carriers = 58;
    bad[9].cells.y.pop_back();
    bad[10].tables.roles.resize(bad[10].tables.roles.size() - kWideOfdm.carriers);
    bad[11].prior.doppler_hz = std::numeric_limits<double>::quiet_NaN();
    bad[12].prior.delay_rms_s = -1e-6;
    bad[13].stride = 0.0;
    bad[14].stride = std::numeric_limits<double>::quiet_NaN();
    bad[15].noise[0] = std::numeric_limits<double>::infinity();
    bad[16].prior.doppler_hz = -0.1;
    bad[17].lts.channel.clear();
    for (std::size_t i = 0; i < bad.size(); ++i) {
        if (!refused(bad[i])) std::printf("case %zu was not refused\n", i);
        CHECK(refused(bad[i]));
    }
    const ChannelInputs none{
        .lts = nullptr, .noise = good.noise, .prior = good.prior, .stride = good.stride};
    CHECK(!channelInputsFit(good.tables, good.cells, none));
    CHECK(residualNoise(good.tables, good.cells, none).noise.empty());
}

// Values that do not fit are refused however their sizes fit: a NaN in the LTS channel, an
// infinite heard pilot, a NaN heard data cell, a NaN LTS cell; a prior or a stride outside its
// physical domain (ofdm_rx.hpp), however finite. An unheard symbol's cells are never read, so a
// NaN there fits; so do a prior at its bounds and a stride 0.5 % off.
ULTRA_TEST(valuesOutsideTheirDomainAreRefused) {
    const Inputs good;
    std::size_t pilot = 0;
    std::size_t data = 0;
    while (good.tables.roles[pilot] >= 0)
        ++pilot;
    while (good.tables.roles[data] < 0)
        ++data;
    const std::size_t first = kLtsSymbols * kWideOfdm.carriers;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double symbol = static_cast<double>(symbolSamples(kWideOfdm));
    std::vector<Inputs> bad(8, good);
    bad[0].lts.channel[3] = dsp::Complex(static_cast<float>(nan), 0.0F);
    bad[1].cells.y[first + pilot] = dsp::Complex(std::numeric_limits<float>::infinity(), 0.0F);
    bad[2].cells.y[first + data] = dsp::Complex(0.0F, static_cast<float>(nan));
    bad[3].cells.y[5] = dsp::Complex(static_cast<float>(nan), 0.0F);
    bad[4].prior.delay_rms_s = std::numeric_limits<double>::max();
    bad[5].prior.doppler_hz = 1.01 * kMaxPriorDopplerHz;
    bad[6].stride = 1.02 * symbol;
    bad[7].stride = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < bad.size(); ++i) {
        if (!refused(bad[i])) std::printf("case %zu was not refused\n", i);
        CHECK(refused(bad[i]));
    }
    // An unheard symbol's cells are never read, so a NaN there fits; so do a prior at its bounds
    // and a stride 0.5 % off.
    std::vector<Inputs> fits(3, good);
    fits[0].cells.heard.back() = 0;
    fits[0].cells.y.back() = dsp::Complex(static_cast<float>(nan), 0.0F);
    fits[1].prior = {.doppler_hz = kMaxPriorDopplerHz, .delay_rms_s = kMaxPriorDelayRmsS};
    fits[2].stride = 1.005 * symbol;
    for (const Inputs& in : fits)
        CHECK(channelInputsFit(in.tables, in.cells, in.channel()));
}

}  // namespace ultra::phy
