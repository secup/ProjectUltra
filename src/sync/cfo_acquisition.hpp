#pragma once
#include <cstddef>
// The modem's carrier-offset acquisition range: every stage that searches for, or accepts, a dial
// offset it holds no estimate of (the dual chirp's sanity bound, a frame's chirp signature
// (streaming_frame_policy::chirpSignatureReal), the tone ACK's no-prior search, the MC-DPSK
// training refinement) spans +-this many Hz around 0.
//
// Wideband: two transceivers' offset is their reference error times the carrier. Rigs with a TCXO
// hold +-0.5-1 ppm, rigs without one +-4-10 ppm: a TCXO rig against an un-compensated one is
// ~5-7 ppm, 70-100 Hz at 14 MHz (a web SDR heard a 20m test at +73 Hz, a 5.2 ppm receiver
// clock). The dual-chirp estimator resolves it (kappa = 10 samples/Hz, the down-chirp search
// spans several hundred Hz), and the wideband chirp (300-2700 Hz) and OFDM band (140-2906 Hz)
// shifted 100 Hz stay inside a 3 kHz SSB passband but for their outermost ~100 Hz. Beyond that the
// passband edges start to take the band away. A false chirp lock's implied offset is spread over the
// down-chirp search (~2500 Hz), so this window passes ~8 % of false locks (4 % at the former 50 Hz).
//
// Narrowband (500 Hz chirp 1250-1750 Hz and waveform, inside a 500 Hz IF filter): an offset of 50 Hz
// already moves a tenth of the band out of the filter, and a wideband sweep's fragment crossing the
// narrowband band reads as a narrowband pair with a large implied offset (58.9 Hz measured,
// BUG-FALSE-NARROWBAND-LOCK), so the narrowband range stays at 50 Hz.
namespace ultra {
namespace sync {

inline constexpr float kCfoAcquisitionRangeHz = 100.0f;
inline constexpr float kNarrowbandCfoAcquisitionRangeHz = 50.0f;
// The narrowband plan's channel: a chirp whose sweep fits it is a narrowband chirp.
inline constexpr float kNarrowbandChannelHz = 500.0f;

// The acquisition range for a chirp sweeping f_start_hz -> f_end_hz.
inline constexpr float cfoAcquisitionRangeHzForChirp(float f_start_hz, float f_end_hz) {
    const float sweep = f_end_hz > f_start_hz ? f_end_hz - f_start_hz : f_start_hz - f_end_hz;
    return sweep <= kNarrowbandChannelHz ? kNarrowbandCfoAcquisitionRangeHz
                                         : kCfoAcquisitionRangeHz;
}

// INV-CHIRP-003: how many samples a chirp's up-sweep correlation peak can precede the chirp's
// first sample - kappa x the chirp's acquisition range, kappa = fs x duration / sweep samples of peak
// shift per Hz of offset (the dual-chirp CFO estimate is the two peaks' separation over 2 kappa). A
// connected chirp search starts this far before its floor, or a chirp right at the floor loses its up
// peak at a large positive offset. Wideband (300-2700 Hz in 500 ms): 10 x 100 Hz = 1000 samples; the
// 500 Hz OFDM chirp (1250-1750 Hz in 500 ms): 48 x 50 Hz = 2400; the 500 Hz MC-DPSK chirp (1 s): 4800.
inline constexpr size_t chirpCfoPeakLeadSamples(float f_start_hz, float f_end_hz, float duration_ms,
                                                double sample_rate_hz) {
    const double sweep = f_end_hz > f_start_hz ? double(f_end_hz) - double(f_start_hz)
                                               : double(f_start_hz) - double(f_end_hz);
    if (!(sweep > 0.0) || !(duration_ms > 0.0f) || !(sample_rate_hz > 0.0)) return 0;
    const double kappa = sample_rate_hz * (double(duration_ms) / 1000.0) / sweep;
    const double lead = kappa * double(cfoAcquisitionRangeHzForChirp(f_start_hz, f_end_hz));
    const auto whole = static_cast<size_t>(lead);
    return static_cast<double>(whole) < lead ? whole + 1 : whole;
}

}  // namespace sync
}  // namespace ultra
