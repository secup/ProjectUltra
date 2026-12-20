#pragma once

// An OFDM frame on the air (docs/design/tx.md, The OFDM frame on the air; a prototype to measure):
// one dual chirp, then phy's frame with its first LTS symbol's CP where the chirp ends, the data
// symbols peak-controlled one by one (ofdm_peak.hpp), the whole key-down through the frame's
// in-band filter once (the LTS too, as a radio's own filter treats it), and one gain G for all of
// it: the assembled analytic envelope's largest value at the PEP.

#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <vector>

#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::tx {

// The level phy modulates a frame at, before the final gain G: only ratios survive G.
inline constexpr double kModulateRms = 0.1;

// The LTS pair's length on `geometry`.
inline std::size_t ltsSamples(const phy::OfdmGeometry& geometry) {
    return phy::kLtsSymbols * phy::symbolSamples(geometry);
}

// Every sample of `audio` times `gain`.
void applyGain(std::span<float> audio, double gain);

struct OfdmKeyDown {
    std::vector<float> samples;  // the filter's precursor, the chirp, the frame, the filter's tail
    std::size_t chirp_start;     // the precursor's length
    std::size_t frame_start;     // the first LTS symbol's first sample
    std::size_t frame_samples;   // phy's frame length, without the filter's tail
    double chirp_amplitude;      // the chirp's plateau after G, over the peak
};

// The analytic envelope of real audio, read kEnvelopeOversample times oversampled: sample i of the
// audio at index kEnvelopeOversample * i.
inline constexpr std::size_t kEnvelopeOversample = 4;
std::vector<double> envelope(std::span<const float> audio);

// The analytic envelope's largest value of real audio, read 4 times oversampled. Of filtered audio
// (bandFilterTaps): unfiltered, a hard-edged frame's first and last samples are steps whose
// analytic signal overshoots, and the edges may set the peak.
double envelopePeak(std::span<const float> audio);

// adjacentChannelPowers of `audio` as it goes on the air: scaled to a unit envelope peak, as the
// renderer's final gain (peak / envelopePeak) scales every frame. Frames of an ensemble are added
// at this weight, so the pooled ratio is the transmitted one whatever each frame's level before
// that gain (Codex on 2309949d: raw powers weight a louder pre-gain frame more).
AdjacentPowers onAirAdjacentPowers(std::span<const float> audio, const phy::OfdmGeometry& geometry);

// The same read, refined only near the samples within a few per cent of the largest sample: the
// analytic signal at the sample rate (one transform pair), its intersample values by a windowed
// sinc (limitEnvelope's runs; envelopePeak's value within its test's bound, for less).
double localEnvelopePeak(std::span<const float> audio);

// phy's frame alone as the key-down carries it: peak-controlled, through the in-band filter, its
// analytic envelope's largest value at `peak`. In a key-down the chirp's plateau sits at this
// frame's filtered peak, so this peak is the key-down's PEP (the chirp's own filtering aside): a
// frame-level measurement (ofdm_fer --tx-clip) can reference its noise to it.
struct OfdmFrameOnAir {
    std::vector<float> samples;  // the filter's precursor, the frame, the filter's tail
    std::size_t frame_start;     // the first LTS symbol's first sample: the precursor's length
    std::size_t frame_samples;   // phy's frame length
    std::size_t lts_samples;     // the LTS pair's length, from frame_start
};

// How a frame goes on the air: the PEP its analytic envelope's largest value is scaled to, its data
// symbols' peak control and the in-band filter's taps (bandFilterTaps; none passes it as it is).
// The peak is finite and positive, and the audio not silent (asserted): G divides by its peak.
struct OfdmAirSettings {
    double peak;
    OfdmPeakControl control;
    std::span<const float> taps;
    // The final limit (docs/design/tx.md, The clip ratio): after the in-band filter, the whole
    // key-down's analytic envelope is limited at final_limit times the filtered frame's data
    // envelope RMS, so its PEP is that level (within kLimitTolerance) whatever its data, and the
    // chirp's plateau sits at it. 0: none, the PEP is the filtered frame's own largest value.
    double final_limit = 0.0;
};

// The RMS of a filtered frame's data envelope, its `data_samples` from `data_start`.
double dataEnvelopeRms(std::span<const float> filtered, std::size_t data_start,
                       std::size_t data_samples);

// How far above its level a limited key-down's envelope may peak.
inline constexpr double kLimitTolerance = 0.005;

// Limits band-filtered audio's analytic envelope at `level` (positive) and keeps it in its band.
// Each run scales every sample's analytic value that exceeds the run's level onto it, and puts the
// result through `taps` again (a limiter alone put a hard-clipped wideband frame's neighbours at
// -37.7 dBc). The input is in band, so that is exactly the input plus the sparse correction through
// the filter's analytic taps: only the correction is filtered, directly where it is sparse, by FFT
// where it is not, and the run's analytic signal comes out of the same convolution (refiltering
// the whole input would filter it twice, a hidden h^2). The runs start over from the input at a
// level lowered by level / peak until the envelope peaks within kLimitTolerance of `level`; the
// peak is read locally (localEnvelopePeak: 1.3e-5 wideband, 3.3e-5 at 500 Hz of the 4 times
// oversampled transform's). Where the audio never reaches the level its peak stays below it. At
// most kLimitRuns runs: one that never gets within kLimitTolerance keeps its lowest-PEP run and
// says so (`reached` false), and the caller's G still puts that PEP at the transmitter's peak, so
// only P is off, by peak_over_level.
//
// The references, the chirp and each LTS pair, are never corrected under the level itself, at any
// run's: the runs' lowered levels exist to pull down the data's filtered regrowth and are the
// data's alone. rx measures the channel, the noise and the chirp's SNR on the references, so a cut
// there is miscalibration, not noise the code absorbs, and on their own they need none (the chirp
// sits at the level, the LTS alone under it by the clip rule's candidate screen). Where the filter
// mixes the data into a reference (the LTS's last samples, at the junction with the first data
// symbol) the sum can pass the level: the PEP is the radio's hard limit, whose ALC would cut the
// sample anyway, so the limiter cuts it (every reference sample found over the level, its own
// envelope or a run's output), and reports how much it cut. That cut covers a few samples inside
// the filter's main lobe, so its own level falls by the secant through its last two runs, the
// ratio step its floor (tx.md). The runs stop once the data and the references both reach the
// level; the outcome's PEP is the whole signal's.
inline constexpr int kLimitRuns = 16;
struct LimitOutcome {
    int runs;
    bool reached;
    double peak_over_level;  // the kept run's PEP over `level`, the references' included
    std::size_t reference_samples_cut = 0;  // reference samples over the level, cut to it
    int phase_corrections = 0;  // the join pass's pulses after its runs (limitJoins), all joins
    double reference_cut_db = -std::numeric_limits<double>::infinity();  // their cut's energy
                                                                         // over the references'
};
// With no taps (no band filter) it leaves the audio and reports its PEP.
//
// A span of `audio` the limiter never corrects where it is under the level.
struct SampleSpan {
    std::size_t start;
    std::size_t length;
};
// One sample's direct correction toward `target` (before the filter): z's real part times
// (target / |z| - 1), or 0 where |z| is at or under the target. A reference marked over by a run's
// spill can sit under its target in the input: it is never pushed out, and a silent one never
// divides by zero (Codex on cb5a98ca). nullopt: no cut.
std::optional<float> sampleCorrection(std::complex<float> z, double target);

LimitOutcome limitEnvelope(std::vector<float>& audio, double level, std::span<const float> taps,
                           std::span<const SampleSpan> references = {});

// The join pass: limitEnvelope's runs on each of `joins` (the spans where two members' audio
// overlaps), each join on its own with its own run levels, correcting within the taps' reach of it
// (a cut there regrows the envelope that far) and reading that far again (where the cuts' effect
// ends), then the phase correction on what the runs left over the level (docs/design/tx.md,
// Streaming a join: one band-limited pulse a peak, at most kLimitRuns). Every read is local: a
// join's stretch and a guard of the burst either side, never the whole burst, so a stream can make
// it. Every sample farther from a join keeps its input: the members were each limited alone. Its
// PEP is the largest of the joins' and the input's elsewhere; not reached when a join's phase
// correction refused (a peak it may not correct, or a pulse that did not lower it).
LimitOutcome limitJoins(std::vector<float>& audio, double level, std::span<const float> taps,
                        std::span<const SampleSpan> references, std::span<const SampleSpan> joins);

OfdmFrameOnAir ofdmFrameOnAir(const phy::OfdmTables& tables, std::span<const std::uint8_t> air,
                              const OfdmAirSettings& settings);

// A burst's members, each on the air alone (ofdmFrameOnAir, all at one PEP `peak` and one band's
// `taps`), back to back: member k's frame starts where member k-1's ends, its precursor and the
// previous one's tail overlap-added. Then the join pass: limitJoins at `peak`, every member's LTS
// a reference. At a join the previous member's last symbol and the next one's LTS precursor add,
// and their sum can pass the PEP (x 1.175 measured wideband, 64QAM at C 1.2, L 1.3); the pass
// moves only the samples near the joins (13 wideband members: ~0.04 s against the whole burst's
// ~0.3 s, the LTS-to-data scale held within 0.05 dB).
// Rendering and limiting each member on its own lets a resend reuse its audio (M5: members are
// rendered when queued; after the ACK only this assembly runs, docs/design/tx.md).
struct OfdmMembers {
    std::vector<float> samples;             // the first member's precursor, the members, the tail
    std::vector<std::size_t> frame_starts;  // each member's first LTS sample
    LimitOutcome join;
};
OfdmMembers assembleMembers(std::span<const OfdmFrameOnAir> members, double peak,
                            std::span<const float> taps);

// The anchor is the geometry's dual chirp at `length` (sync::ofdmChirp).
OfdmKeyDown ofdmKeyDown(const phy::OfdmTables& tables, std::span<const std::uint8_t> air,
                        sync::ChirpOrder order, const OfdmAirSettings& settings,
                        sync::ChirpLength length = sync::ChirpLength::Full);

}  // namespace ultra::tx
