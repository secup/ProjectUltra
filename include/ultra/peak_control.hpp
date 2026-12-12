#pragma once

// Peak control for OFDM data bursts (docs/PEAK_CONTROL_DESIGN_2026_11_21.md).
//
// A peak-limited transmitter (every real SSB rig: PEP, ALC; our TX peak-normalizes each burst) loses
// a burst's crest factor in average power. An iterative envelope clip-and-filter trades a
// signal-to-distortion floor D(h) for crest factor; the trade is worth it up to the rung's own
// decode threshold. The headroom h of a rung is DERIVED (design §3):
//
//     gain_r(h) = G(h) + 10 log10(1 - eta_r / D(h))         (dB, PEP-fair)
//     h_r*      = argmax_h gain_r(h)
//
// where G(h) is the wanted data power per unit PEP relative to the unclipped burst and D(h) the
// data-cell signal-to-distortion ratio, both MEASURED on production bursts by
// tools/peak_control_measure (5-pass schedule, filter edge 3 carrier spacings; the same for every
// constellation to ±0.3 dB in D, because after the IDFT every constellation is Gaussian), and eta_r
// is the rung's EVM decode threshold (protocol/evm_rate_selector.hpp). No per-modulation constant.
//
// Knob ULTRA_PEAK_CONTROL: ON by default; 0 = off. Same setting on both stations:
// the receiver's EVM rate selector carries each rung's clip floor (thresholdOnFramesOfRungDb). The
// decode itself needs no receiver change: the first data symbol's channel estimate comes from the
// comb pilots, which see the same Bussgang gain as the data (measured ±0.004).

#include <cstddef>
#include <vector>

namespace ultra::peak_control {

struct CurvePoint {
    float h_db;        // clip level over the burst's RMS envelope
    float gain_db;     // G(h): wanted data power per PEP vs unclipped (dB)
    float sdr_db;      // D(h): data-cell signal-to-distortion (dB)
};

// The measured curve (wideband 1024/59 geometry, 5 passes), h = 0..10 dB.
const std::vector<CurvePoint>& wideband5PassCurve();

// MC-DPSK session geometry (8 carriers 500-2500 Hz, 1024-sample symbols, chirp band 250-2750 Hz),
// production clipper, distortion measured INSIDE the tones' bands (+-1 symbol rate around each
// carrier, `peak_control_measure --mcdpsk`): evenly spaced tones put their intermodulation on
// other tones. h = 0..8 dB.
const std::vector<CurvePoint>& mcDpsk8x1024Curve();

// MC-DPSK decode threshold in the same tone-band domain: the measured in-band AWGN floor
// (DBPSK R1/4 -6 dB on the GUI gate; DQPSK +2.5 dB over DBPSK, the differential BPSK->QPSK gap,
// connection_policy.hpp) moved into the tones' bands, 10 log10(B / (carriers * 2 * baud)), B the
// in-band noise bandwidth (in_band::noiseBandwidthHz, 2606.1 Hz).
float mcDpskToneBandThresholdDb(bool dqpsk, int carriers, int samples_per_symbol);

struct Choice;
Choice chooseHeadroomOnCurve(const std::vector<CurvePoint>& curve, float eta_db);

// The clip level of MC-DPSK control frames (CONNECT, CONNECT_ACK, control frames sent through
// ModemEngine::transmit): the largest h whose data-aided reading stays unbiased (modem_engine.cpp).
inline constexpr float kMcDpskControlHeadroomDb = 6.0f;

// G(h) on a measured curve, linear between its points (clamped to its ends).
float curveGainAtDb(const std::vector<CurvePoint>& curve, float h_db);

// h_r* for a rung whose EVM decode threshold is eta_db; also returns its predicted gain and the
// distortion floor it transmits with. A rung whose threshold no clip level beats returns
// h_db < 0 (send unclipped).
struct Choice {
    float h_db = -1.0f;
    float gain_db = 0.0f;     // net predicted gain at eta (G + distortion penalty)
    float curve_g_db = 0.0f;  // G(h): wanted data power per PEP vs unclipped
    float sdr_db = 99.0f;     // D(h); 99 = unclipped
};
Choice chooseHeadroom(float eta_db);

// The EVM a frame of rung b would read, given a frame of rung a read evm_a_db, both rungs clipped
// at their own chooseHeadroom() choice (design §4.2.3): remove a's distortion floor, move the
// thermal SNR by the PEP-fair power difference G_b - G_a, add b's floor. Returns -99 when a's
// reading is at or below its own floor (no thermal SNR can be inferred) - callers treat that as
// "cannot climb on this frame".
float predictEvmAcrossRungsDb(float evm_a_db, const Choice& a, const Choice& b);

// The threshold, on frames of rung a, that corresponds to rung b's own threshold eta_b_db:
// 1/e = (G_b/G_a)(1/eta_b - 1/D_b) + 1/D_a. 99 when rung b cannot decode at any SNR (D_b <= eta_b).
float thresholdOnFramesOfRungDb(float eta_b_db, const Choice& a, const Choice& b);

// The two numbers of a Choice those models use, linear: 1/D (0 unclipped) and G (1 unclipped). The
// multi-carrier rate selector applies the same model carrier by carrier (effective_snr::ClipCarry).
double invSdrLinear(const Choice& c);
double powerGainLinear(const Choice& c);

struct Result {
    bool applied = false;
    float h_db = 0.0f;
    float pre_crest_db = 0.0f;   // envelope PEP over mean envelope power of the active span
    float post_crest_db = 0.0f;
};

// A half-open range of samples [begin, end).
struct SampleRange {
    size_t begin = 0;
    size_t end = 0;
};

// Clip-and-filter `samples` (real audio at fs) in place: envelope threshold h_db above the RMS
// envelope of the active (non-silent) span, 5 passes with overshoot 1, 1.25, 1.5, 1.75, 2, each
// followed by a band limit to [lo_hz, hi_hz]. The overall level is not renormalized (the TX
// peak-normalizes afterwards).
// `not_reference`: samples left out of the RMS the threshold is set from (still clipped). h is
// defined over the waveform's own symbols (the curves were measured on them), so a burst's sync chirp
// and its settling lead-in are left out: with them in, a burst carrying the 1.2 s chirp anchor was
// clipped up to 2 dB less than the same rung without it (INV-TX-CLIP-REFERENCE-001).
// `unclipped`: training the receiver takes as its reference - an OFDM frame's two LTS symbols, its
// channel estimate's reference and, by their difference, the LTS meter's noise - leaves the clip as
// the input had it, scaled by the clip's gain on the symbols it clips (their Bussgang gain,
// INV-TX-LTS-UNCLIPPED-001): not clipped, not band-limited (the band limit's ringing from its
// neighbours would differ between the pair's two symbols), at the scale of the data's pilots, as on
// a linear transmitter. Clipped, the LTS changed shape with the rung's headroom (SDR 11.7 dB at
// h = 0 to 25.5 dB at h = 6 wideband, BUG-OFDM-LTS-RUNG-HEADROOM), and each copy of the pair caught
// different ringing, so the meter read the difference as channel noise (it floored at 27-38 dB
// wideband, BUG-OFDM-LTS-METER-CLIP-FLOOR). Free only because the LTS's own crest sits below the
// clipped data's at every rung (ofdm_pilots::ltsCells, INV-OFDM-LTS-CREST-001): at the data's gain
// it never sets the burst's peak. Its edges are the input's own symbol boundaries, as on a linear
// transmitter.
Result apply(std::vector<float>& samples, float h_db, float fs, float lo_hz, float hi_hz,
             const std::vector<SampleRange>& not_reference = {},
             const std::vector<SampleRange>& unclipped = {});

// ULTRA_PEAK_CONTROL (read once). It covers OFDM_NARROW data bursts and single frames too.
bool enabled();

}  // namespace ultra::peak_control
