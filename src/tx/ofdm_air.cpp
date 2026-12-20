#include "tx/ofdm_air.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <complex>
#include <numbers>

#include "dsp/fft.hpp"
#include "sync/burst_places.hpp"
#include "tx/band_filter.hpp"

namespace ultra::tx {

namespace {

// phy's frame of `air` at kModulateRms, its data symbols peak-controlled.
std::vector<float> controlledFrame(const phy::OfdmTables& tables, std::span<const std::uint8_t> air,
                                   const OfdmPeakControl& control) {
    std::vector<float> frame;
    phy::ofdmModulate(tables, air, kModulateRms, frame);
    return controlOfdmPeaks(tables, frame, control);
}

// G: `audio` scaled so its analytic envelope's largest value is `peak`. Returns G.
double scaleToPeak(std::vector<float>& audio, double peak) {
    const double measured = envelopePeak(audio);
    assert(std::isfinite(peak) && peak > 0.0 && std::isfinite(measured) && measured > 0.0);
    const double gain = peak / measured;
    applyGain(audio, gain);
    return gain;
}

// The level of a final limit: `ratio` times the RMS of the filtered frame's data envelope.
double limitLevel(std::span<const float> filtered, std::size_t data_start, std::size_t data_samples,
                  double ratio) {
    return ratio * dataEnvelopeRms(filtered, data_start, data_samples);
}

}  // namespace

OfdmFrameOnAir ofdmFrameOnAir(const phy::OfdmTables& tables, std::span<const std::uint8_t> air,
                              const OfdmAirSettings& settings) {
    const std::span<const float> taps = settings.taps;
    const std::vector<float> controlled = controlledFrame(tables, air, settings.control);
    BandFiltered filtered = filterBand(controlled, taps);
    const std::size_t lts = ltsSamples(tables.shape.geometry);
    if (settings.final_limit > 0.0) {
        const std::array<SampleSpan, 1> references{{{.start = filtered.lead, .length = lts}}};
        limitEnvelope(filtered.samples,
                      limitLevel(filtered.samples, filtered.lead + lts, controlled.size() - lts,
                                 settings.final_limit),
                      taps, references);
    }
    (void)scaleToPeak(filtered.samples, settings.peak);
    return {.samples = std::move(filtered.samples),
            .frame_start = filtered.lead,
            .frame_samples = controlled.size(),
            .lts_samples = lts};
}

OfdmKeyDown ofdmKeyDown(const phy::OfdmTables& tables, std::span<const std::uint8_t> air,
                        sync::ChirpOrder order, const OfdmAirSettings& settings,
                        sync::ChirpLength length) {
    const double peak = settings.peak;
    const std::span<const float> taps = settings.taps;
    const std::vector<float> controlled = controlledFrame(tables, air, settings.control);
    // The chirp placed so that its filtered envelope peaks at the filtered frame's peak (with a
    // final limit, its level), so one G puts both at the PEP. The chirp is a reference the limiter
    // never cuts: where the band filter makes its sweep overshoot (at the ramps, where the band
    // stops at the sweep's ends), its plateau sits that much under the PEP.
    const BandFiltered frame_alone = filterBand(controlled, taps);
    const std::size_t lts = ltsSamples(tables.shape.geometry);
    const double frame_peak = settings.final_limit > 0.0
                                  ? limitLevel(frame_alone.samples, frame_alone.lead + lts,
                                               controlled.size() - lts, settings.final_limit)
                                  : envelopePeak(frame_alone.samples);
    assert(std::isfinite(frame_peak) && frame_peak > 0.0);
    const sync::ChirpGeometry& chirp = sync::ofdmChirp(tables.shape.geometry, length);
    const double overshoot =
        envelopePeak(filterBand(sync::dualChirp(chirp, 1.0, order), taps).samples);
    const double plateau = frame_peak / overshoot;
    std::vector<float> job = sync::dualChirp(chirp, plateau, order);
    const std::size_t chirp_samples = job.size();
    job.insert(job.end(), controlled.begin(), controlled.end());
    BandFiltered filtered = filterBand(job, taps);
    if (settings.final_limit > 0.0) {
        // The chirp and the LTS pair after it, both references.
        const std::array<SampleSpan, 1> references{
            {{.start = filtered.lead, .length = chirp_samples + lts}}};
        limitEnvelope(filtered.samples, frame_peak, taps, references);
    }
    const double gain = scaleToPeak(filtered.samples, peak);
    return {.samples = std::move(filtered.samples),
            .chirp_start = filtered.lead,
            .frame_start = filtered.lead + chirp_samples,
            .frame_samples = controlled.size(),
            .chirp_amplitude = plateau * gain / peak};
}

OfdmMembers assembleMembers(std::span<const OfdmFrameOnAir> members, double peak,
                            std::span<const float> taps) {
    assert(!members.empty() && std::isfinite(peak) && peak > 0.0);
    OfdmMembers out{.samples = {}, .frame_starts = {}, .join = {}};
    // Member k's frame starts where member k-1's ends; its precursor lies on the previous one's
    // last samples, and its tail on the next one's first.
    const std::size_t lead = members.front().frame_start;
    std::size_t at = lead;
    std::vector<SampleSpan> references;
    references.reserve(members.size());
    std::vector<SampleSpan> joins;
    joins.reserve(members.size());
    for (const OfdmFrameOnAir& member : members) {
        assert(member.frame_start <= at);
        const std::size_t first = at - member.frame_start;
        // Where this member's precursor lies on the previous one's tail.
        if (out.samples.size() > first)
            joins.push_back({.start = first, .length = out.samples.size() - first});
        if (out.samples.size() < first + member.samples.size())
            out.samples.resize(first + member.samples.size(), 0.0F);
        for (std::size_t n = 0; n < member.samples.size(); ++n)
            out.samples[first + n] += member.samples[n];
        out.frame_starts.push_back(at);
        references.push_back({.start = at, .length = member.lts_samples});
        at += member.frame_samples;
    }
    out.join = limitJoins(out.samples, peak, taps, references, joins);
    return out;
}

void applyGain(std::span<float> audio, double gain) {
    for (float& s : audio)
        s = static_cast<float>(s * gain);
}

AdjacentPowers onAirAdjacentPowers(std::span<const float> audio,
                                   const phy::OfdmGeometry& geometry) {
    const double peak = envelopePeak(audio);
    assert(std::isfinite(peak) && peak > 0.0);
    const double weight = 1.0 / (peak * peak);
    const AdjacentPowers raw = adjacentChannelPowers(audio, geometry);
    return {.below = raw.below * weight, .above = raw.above * weight, .all = raw.all * weight};
}

}  // namespace ultra::tx
