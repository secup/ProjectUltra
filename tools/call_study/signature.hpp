#pragma once

// Short-call detection study (scratch, never merged): the call signature of session.md's "A short
// call", a (13, 7) Reed-Solomon code over GF(16) of the callee's 24-bit hash and the caller's
// deaf-after class, one 16-FSK tone per 64 ms segment, and its receiver: per-segment tone energies,
// the fixed-template statistic and a bounded soft decoder.

#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <vector>

namespace cs {

inline constexpr int kSegments = 13;
inline constexpr int kMessage = 7;
inline constexpr int kTones = 16;
inline constexpr std::size_t kSegment = 3072;  // 64 ms at 48 kHz
inline constexpr double kFs = 48000.0;
inline constexpr double kToneBase = 468.75;  // the 16-FSK plan: whole cycles in a segment
inline constexpr double kToneStep = 140.625;
inline constexpr double kAnswerOffsetHz = 62.5;  // the answer bank, 4 cycles above

using Word = std::array<std::uint8_t, kSegments>;
using Message = std::array<std::uint8_t, kMessage>;
// Normalised energy (E / N, N the noise's mean bin energy) per segment and tone.
using Energies = std::array<std::array<double, kTones>, kSegments>;

std::uint8_t gfMul(std::uint8_t a, std::uint8_t b);
std::uint8_t gfInv(std::uint8_t a);
std::uint8_t gfPoint(int i);  // alpha^i, x^4 + x + 1, the evaluation points 0..12

Message messageOf(std::uint32_t hash, int deaf);  // hash nibbles MSB first, then deaf
std::uint32_t hashOf(const Message& m);
Word encode(const Message& m);  // c_i = m(alpha^i), m(x) = sum m_j x^j
// A message whose word agrees with m's on exactly the six segments `agree` (distance 7):
// m + a prod over agree of (x + alpha^i), a in 1..15.
Message neighbour(const Message& m, std::span<const int, 6> agree, std::uint8_t a = 1);
// prod over agree of (x + alpha^i) at every evaluation point: a neighbour's word is w_k + a D_k.
Word agreementPolynomial(std::span<const int, 6> agree);
// The mean phasor of the word's tones through a ray tau later: effective two-ray branches
// 2 / (1 + |c|^2).
double meanPhasor(const Word& w, double tau_s);

// Continuous-phase unit-amplitude audio of the word's tones, offset_hz above the call bank.
std::vector<float> modulate(const Word& w, double offset_hz);

// The receiver's trial CFO bins around the chirp's estimate, Hz.
inline constexpr std::array<double, 3> kCfoBins{0.0, -4.8, 4.8};

// The noise's mean bin energy at each tone: what one tone's energy is normalised by.
using ToneNoise = std::array<double, kTones>;

// Energies of one bank at a start and CFO, each tone normalised by its noise level.
Energies measure(std::span<const std::complex<float>> x, std::size_t first, double cfo_hz,
                 double offset_hz, const ToneNoise& noise);

// The noise's bin energies over whole segments of x in [from, to) at one CFO: per tone, per tone
// with its two neighbouring bins (+-1 / 64 ms, 15.625 Hz), and in total (summed in segment order,
// then tone order).
struct NoiseSums {
    ToneNoise per_tone{};
    ToneNoise per_tone_wide{};
    double total = 0.0;
    int bins_per_tone = 0;
    int bins() const { return bins_per_tone * kTones; }
};
NoiseSums noiseSums(std::span<const std::complex<float>> x, std::size_t from, std::size_t to,
                    double cfo_hz);

// The same at each trial bin (cfo_hz + kCfoBins[b]): a reference on the frequency grid of the
// hypotheses it normalises.
using BinNoiseSums = std::array<NoiseSums, kCfoBins.size()>;
BinNoiseSums noiseSumsPerBin(std::span<const std::complex<float>> x, std::size_t from,
                             std::size_t to, double cfo_hz);

// The noise reference a receiver normalises by, at each trial bin:
// - flat: one mean over every tone (a receive passband's tilt or skirt biases it per tone);
// - local: each tone's own mean (bins_per_tone bins, 29 from the 2 s lead);
// - local87: each tone's bin and its two neighbours (3 x bins_per_tone, 87).
enum class Reference { Flat, Local, Local87 };
using BinNoise = std::array<ToneNoise, kCfoBins.size()>;
BinNoise reference(const BinNoiseSums& sums, Reference kind);

double score(const Energies& e, const Word& w);  // the fixed-template statistic Z
// Bounded ordered-statistics decode: the 7 most reliable segments as the information set, their
// best tones, every single substitution and the pairs among the next three tones (295 words).
// With `admit`, the best of those words it admits (a class filtered before its maximum); none
// when it admits none.
std::optional<Word> decode(const Energies& e,
                           const std::function<bool(const Word&)>& admit = nullptr);
int distance(const Word& a, const Word& b);

double gammaTail(int k, double z);           // P(Gamma(k, 1) > z): Z's law under noise
double gammaThreshold(int k, double alpha);  // z with gammaTail(k, z) = alpha
// Z's law when the noise mean is itself estimated from n independent bins: Z = X / (Y / n),
// X ~ Gamma(k, 1), Y ~ Gamma(n, 1), so Z / k ~ F(2k, 2n) (Codex).
double ratioTail(int k, int n, double z);
double ratioThreshold(int k, int n, double alpha);
// The margin's law (PLAN2.md): P(D > d), D = (G1 - G2) / (Gn / n), G1, G2 ~ Gamma(k, 1),
// Gn ~ Gamma(n, 1); n = 0 for a known floor (Gn / n = 1).
double marginTail(int k, int n, double d);

}  // namespace cs
