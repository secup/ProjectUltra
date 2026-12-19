#pragma once

// The final limit's machinery (envelope_limit.cpp, envelope_runs.cpp): shared by the whole-signal
// limit (limitEnvelope) and the join pass (limitJoins), not part of tx's interface.

#include <complex>
#include <cstddef>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::tx::detail {

// The analytic signal of real audio at the sample rate (zero-padded; DC and the negative
// frequencies out), in T's arithmetic: float on the air path, double for a read that certifies a
// bound (tx.md, Release invariant).
template <typename T = float>
std::vector<std::complex<T>> analyticAtRate(std::span<const float> audio);
extern template std::vector<std::complex<float>> analyticAtRate<float>(std::span<const float>);
extern template std::vector<std::complex<double>> analyticAtRate<double>(std::span<const float>);

// The envelope's peak between samples, read near the largest; with `skip` (as long as z), of the
// samples it leaves.
double localPeakOf(std::span<const dsp::Complex> z, const std::vector<bool>& skip = {});

// The same read, with the sample it was found around: the peak is between `at` and a neighbour
// (or at `at`), and `at` is the sample nearest it that the read took.
struct PeakRead {
    double peak;
    std::size_t at;
};
PeakRead localPeakRead(std::span<const std::complex<float>> z, const std::vector<bool>& skip = {});
// The same read in double, for a certified read's analytic signal.
PeakRead localPeakRead(std::span<const std::complex<double>> z, const std::vector<bool>& skip = {});

// The intersample read's interpolation half-length: a read between two samples takes this many on
// each side of them.
inline constexpr std::ptrdiff_t kInterpolationHalf = 16;

// The join pass reads each stretch's analytic signal on its own: the stretch and kJoinReadGuard
// samples of the burst on each side. The kernel falls as 1/(pi d), so audio past the guard moves
// the read by at most B / (pi kJoinReadGuard) a side, B the burst's prefix-sum range
// (spreadDesign): 1.1e-3 of the PEP both sides at wideband's measured 44, less at 500 Hz, whose
// band lies farther from DC. That is accuracy, not safety: an inexact read costs a run or a stop,
// never a release over the PEP, which ReleaseBound::append refuses as B is tracked
// (release_bound.cpp). The guard fits inside a neighbouring member of either geometry, so a join
// reads only its neighbours (tx.md, Streaming is on, item 7).
inline constexpr std::size_t kJoinReadGuard = 24576;

// The analytic signal of audio[start, start + length), read on that span and kJoinReadGuard
// samples either side (zero-padded to the guard at the audio's own ends).
std::vector<dsp::Complex> localAnalytic(std::span<const float> audio, std::size_t start,
                                        std::size_t length);

// The PEP of the samples `inside` leaves (the members' own, outside every join's stretch), each gap
// read locally.
double gapsPeak(std::span<const float> audio, const std::vector<bool>& inside);

// The band filter's analytic taps (2 K - 1 for K taps): a correction through them is its filtered
// form and that form's analytic signal at once.
std::vector<dsp::Complex> analyticTaps(std::span<const float> taps);

// d = the analytic taps on the sparse correction c (nonzero at `at`), in c's own time.
void correctionThrough(std::span<const dsp::Complex> htaps, std::span<const float> c,
                       std::span<const std::size_t> at, std::vector<dsp::Complex>& d);

std::vector<bool> referenceMask(std::size_t samples, std::span<const SampleSpan> references);

// One stretch the runs limit: its audio and that audio's analytic signal (the whole signal's, cut
// to the stretch: the transform is linear, so a stretch's own would differ only by its edges),
// its reference samples, and how many samples at each end take no correction. With every
// correction at least the taps' half from either end, the stretch holds all of its corrections'
// effect.
struct RunInput {
    std::span<const float> original;
    std::span<const dsp::Complex> analytic;
    std::span<const dsp::Complex> htaps;
    const std::vector<bool>& reference;
    std::size_t fixed_before;
    std::size_t fixed_after;
    double level;
};

// The runs' outcome (its reference_cut_db unset: the caller's references' power sets it), the
// kept run's energy cut from the references, and the kept run's analytic signal (the input's plus
// its correction through the analytic taps).
struct RunResult {
    LimitOutcome outcome;
    double reference_cut_energy;
    std::vector<dsp::Complex> analytic;
};

// limitEnvelope's runs on one stretch; `audio` (as long as it) takes the kept run.
RunResult limitRuns(const RunInput& in, std::span<float> audio);

// The phase correction (docs/design/tx.md, Streaming a join): after the runs, each peak still over
// the level within the tolerance is removed by one pulse, the band's analytic taps centred on the
// sample nearest it, times the complex gain that brings that sample's envelope down by the peak's
// radial excess at its own phase. A real correction whose analytic signal is g h at the centre
// has two real shapes, h's real part and its negative imaginary part, so one complex gain solves
// both equations. Re-read after each; at most kLimitRuns. A pulse is placed only where it and its
// reach stay in the stretch's correctable part, and on a reference only at a sample over the
// level (the limiter's rule): a peak elsewhere, or one a pulse does not lower (undone), refuses
// the stretch. `audio` and `analytic` (the stretch's, as long as each other) take the pulses.
struct PhaseInput {
    std::span<const dsp::Complex> htaps;
    const std::vector<bool>& reference;
    std::size_t fixed_before;
    std::size_t fixed_after;
    double level;
};
struct PhaseResult {
    int corrections;
    double peak_over_level;
    bool refused;
};
PhaseResult correctPhase(const PhaseInput& in, std::span<float> audio,
                         std::span<dsp::Complex> analytic);

// No taps, no band: the limit's correction is the band filter's, so without one there is none to
// make. The audio stays as it is and the outcome reports its PEP.
LimitOutcome bandless(std::span<const float> audio, double level);
// The references' power (the reference cut's scale), and a cut's energy over it in dB.
double referencePower(std::span<const float> audio, const std::vector<bool>& reference);
double cutDb(double cut, double power);

// The stretches the join pass limits, in order: each join widened on both sides by the taps' reach
// (correctable: a cut there regrows the envelope that far), then by it again (fixed: where those
// corrections' effect ends). Stretches that would overlap merge.
struct Stretch {
    std::size_t start;
    std::size_t correctable_start;
    std::size_t correctable_end;
    std::size_t end;
};
std::vector<Stretch> joinStretches(std::size_t samples, std::span<const SampleSpan> joins,
                                   std::size_t reach);

// What every stretch of one join pass shares: the burst before the pass, its reference mask, the
// band's analytic taps and the level.
struct JoinInput {
    std::span<const float> original;
    const std::vector<bool>& reference;
    std::span<const dsp::Complex> htaps;
    double level;
};
// One join's stretch: limitEnvelope's runs on its local read (the original's, kJoinReadGuard
// either side), then the phase correction on what they left; `audio` takes both, within the
// stretch only.
struct StretchResult {
    RunResult runs;
    PhaseResult phase;
};
StretchResult limitStretch(const JoinInput& join, const Stretch& s, std::vector<float>& audio);

}  // namespace ultra::tx::detail
