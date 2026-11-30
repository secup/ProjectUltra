#pragma once

#include "types.hpp"
#include <algorithm>
#include <vector>

namespace ultra {
namespace ofdm_link_adaptation {

inline bool isCoherentModulation(Modulation mod) {
    switch (mod) {
        case Modulation::BPSK:
        case Modulation::QPSK:
        case Modulation::QAM8:
        case Modulation::QAM16:
        case Modulation::QAM32:
        case Modulation::QAM64:
        case Modulation::QAM256:
            return true;
        default:
            return false;
    }
}

// Deterministic pilot profile (must be identical on TX and RX).
// This intentionally uses only signaled mode/rate to avoid cross-station mismatch.
inline int recommendedPilotSpacing(Modulation mod, CodeRate rate) {
    const bool coherent = isCoherentModulation(mod);

    if (coherent) {
        // ADAPTIVE PILOT DENSITY: pilot density is tied to rate.
        // - R3/4, R2/3, R1/2: one sparse grid (sp8) for a higher data-carrier
        //   count; 32QAM/64QAM R3/4 use sp5.
        // - R1/4, R1/3 (survival band): dense pilots for robust tracking. When the
        //   adaptive controller falls to these rates the channel is rough, so
        //   the pilot-density saving is the WRONG trade.
        // ULTRA_R34/R23/R12_PILOT_SPACING override the per-rate default.
        const auto envSpacing = [](const char* name, int default_value) {
            if (const char* env = std::getenv(name)) {
                const int v = std::atoi(env);
                if (v >= 5 && v <= 20) return v;
            }
            return default_value;
        };
        switch (rate) {
            case CodeRate::R3_4:
                if (mod == Modulation::QAM32 || mod == Modulation::QAM64) {
                    return 5;
                }
                return envSpacing("ULTRA_R34_PILOT_SPACING", 8);
            case CodeRate::R2_3:
                // Sparse pilots (8, matching R3/4) — the rate controller only sits at
                // R2/3 on clean channels. GUI-measured (Good@20, 5 seeds): vs dense sp5,
                // sp8 is +45% on 16QAM R2/3 (worst sp8 seed > best sp5 seed) and +3% on
                // QPSK R2/3 — denser pilots cost data carriers with no worst-seed
                // robustness payoff.
                return envSpacing("ULTRA_R23_PILOT_SPACING", 8);
            case CodeRate::R1_2:
                // FIXED-GRID BAND: R1/2 shares the sp8 grid with R2/3/R3/4 across ALL
                // coherent modulations. The 16QAM R1/2 rung is crossed on every
                // mid-ladder climb/descent; a different grid there would force the full
                // chirp+LTS re-anchor (~1.4 s + warm-state loss) on every trip. sp8
                // measured >= sp5 even where dense pilots were assumed to matter, so the
                // whole QPSK-R2/3..16QAM-R2/3 ladder is ONE grid and switches within it
                // are descriptor-only.
                return envSpacing("ULTRA_R12_PILOT_SPACING", 8);
            case CodeRate::R1_4:
            case CodeRate::R1_3:
            default:
                // Survival band (crossed rarely): dense pilots for robust tracking
                // on the channels that drove the ladder to the floor.
                return 5;
        }
    }

    // Differential modes: keep DQPSK/DBPSK profile, densify D8PSK.
    if (mod == Modulation::D8PSK) {
        switch (rate) {
            case CodeRate::R3_4: return 8;
            case CodeRate::R2_3:
            case CodeRate::R1_2: return 8;
            case CodeRate::R1_4:
            case CodeRate::R1_3:
            default:
                return 10;
        }
    }

    switch (rate) {
        case CodeRate::R3_4: return 15;
        case CodeRate::R2_3:
        case CodeRate::R1_2:
        case CodeRate::R1_4:
        case CodeRate::R1_3:
        default:
            return 10;
    }
}

// Code rates below `session` that share its pilot grid, lowest first. On the same grid a frame has
// the same carriers, symbols and length at every one of these rates: only the FEC differs. A DATA
// frame sent on its own carries no burst descriptor to declare its rate, so the sender may code it
// at one of these rates (a short message then gains the lower rate's margin in the same airtime)
// and the receiver decodes the same soft bits at each until one passes its CRC (INV-LONE-RATE-001).
inline std::vector<CodeRate> sameGridLowerRates(Modulation mod, CodeRate session) {
    std::vector<CodeRate> out;
    const int grid = recommendedPilotSpacing(mod, session);
    for (CodeRate r : {CodeRate::R1_4, CodeRate::R1_3, CodeRate::R1_2, CodeRate::R2_3,
                       CodeRate::R3_4, CodeRate::R5_6}) {
        if (static_cast<uint8_t>(r) >= static_cast<uint8_t>(session)) break;
        if (recommendedPilotSpacing(mod, r) == grid) out.push_back(r);
    }
    return out;
}

inline int pilotCount(int total_carriers, int pilot_spacing) {
    if (pilot_spacing <= 0 || total_carriers <= 0) return 0;
    return (total_carriers + pilot_spacing - 1) / pilot_spacing;
}

inline int dataCarrierCount(int total_carriers, bool use_pilots, int pilot_spacing) {
    if (total_carriers <= 0) return 0;
    if (!use_pilots) return total_carriers;

    const int pilots = pilotCount(total_carriers, pilot_spacing);
    return std::max(1, total_carriers - pilots);
}

inline int bitsPerOFDMSymbol(int total_carriers,
                             bool use_pilots,
                             int pilot_spacing,
                             Modulation mod) {
    const int data_carriers = dataCarrierCount(total_carriers, use_pilots, pilot_spacing);
    if (data_carriers <= 0) return 0;
    return data_carriers * static_cast<int>(getBitsPerSymbol(mod));
}

// ============================================================================
// PURE FRAME-AIRTIME QUERY (BUG-BURST-STALE-GEOMETRY)
// ============================================================================
// Frame airtime in samples for an EXPLICIT geometry tuple. No live waveform
// object, no configure() dependency — this is the SAME closed form
// OFDMChirpWaveform::getMinSamplesForCWCount computes from its own configured
// state (2 LTS training symbols + ceil(cw*n / bitsPerOFDMSymbol) data symbols),
// and that method now delegates here so the two can never drift.
//
// WHY IT EXISTS: the burst-descriptor path CANNOT apply a mod/rate change inline
// (it rebuilds modulator_/demodulator_/chirp_sync_ under live references →
// SIGSEGV in HilbertTransform::process, streaming_ofdm_decode.cpp §14.36). The
// receiver therefore has to SIZE a frame for a profile it has not configured yet.
//
// samples_per_symbol is supplied by the caller from IWaveform::getSamplesPerSymbol().
// That value is INVARIANT under the profile change being predicted: configure()
// rewrites only modulation / code_rate / use_pilots / pilot_spacing, and
// initComponents() rebuilds the modulator from the unchanged fft_size / cp_mode /
// symbol_guard. Do NOT re-derive it locally — the modulator's value and the
// config-derived fallback disagree (1120 vs 1280 at the GUI default), and only the
// modulator's is correct for slicing.
inline int minSamplesForCWCountExplicit(int num_cw,
                                        Modulation mod,
                                        int lifting_z,
                                        int total_carriers,
                                        bool use_pilots,
                                        int pilot_spacing,
                                        int samples_per_symbol) {
    if (samples_per_symbol <= 0) return 0;
    const int training_samples = 2 * samples_per_symbol;
    if (num_cw <= 0 || total_carriers <= 0) return training_samples;
    // Active codeword length for the current burst: z=27 -> n=648, z=81 -> n=1944.
    const int codeword_bits = (lifting_z == 81) ? 1944 : 648;
    const int bits_per_symbol =
        bitsPerOFDMSymbol(total_carriers, use_pilots, pilot_spacing, mod);
    if (bits_per_symbol <= 0) return training_samples;
    const int data_symbols =
        (num_cw * codeword_bits + bits_per_symbol - 1) / bits_per_symbol;
    return training_samples + data_symbols * samples_per_symbol;
}

// Rung-derived form: the pilot profile follows configurePilotsForCodeRate exactly
// (ofdm_chirp_waveform.cpp is the sole writer of use_pilots/pilot_spacing, and it
// always sets use_pilots=true + recommendedPilotSpacing(mod, rate)).
inline int minSamplesForCWCount(int num_cw,
                                Modulation mod,
                                CodeRate rate,
                                int lifting_z,
                                int total_carriers,
                                int samples_per_symbol) {
    return minSamplesForCWCountExplicit(num_cw, mod, lifting_z, total_carriers,
                                        /*use_pilots=*/true,
                                        recommendedPilotSpacing(mod, rate),
                                        samples_per_symbol);
}

// Experimental burst interleaver group sizing helper.
inline int recommendedBurstGroupSize(Modulation mod, CodeRate rate, float fading_index = 0.0f) {
    if (mod == Modulation::D8PSK &&
        (rate == CodeRate::R1_2 || rate == CodeRate::R2_3 || rate == CodeRate::R3_4)) {
        if (fading_index >= 0.45f) return 8;
        return 8;
    }
    return 8;
}

inline int sanitizeBurstGroupSize(int value) {
    // Range 2..32: a Good HF fade (Tc ~= 4 s at 0.1 Hz Doppler) needs a group
    // spanning MULTIPLE coherence times to turn a slow deep fade into
    // recoverable spread loss; N=8 ~= 1xTc. The genie depth sweep
    // (tests/bench_fade_interleave.cpp) shows the FER gain only at D >= 16-32.
    // Default group size is 8; deeper groups are opt-in via setBurstGroupSize.
    return std::clamp(value, 2, 32);
}

// Estimate the maximum payload rate (bits/sec) for the given OFDM geometry,
// modulation, and code rate. Bookkeeping helper kept here (used by tests + any
// future link-adaptation logic). The 0.9 factor is the historical overhead
// reservation for framing/preamble/pilots; it is the legacy nominal value
// inherited from the original Modem API.
inline float calculateMaxDataRate(const ModemConfig& config, Modulation mod, CodeRate rate) {
    const std::size_t bits_per_carrier = getBitsPerSymbol(mod);
    const std::size_t data_carriers    = config.getDataCarriers();
    const std::size_t bits_per_symbol  = data_carriers * bits_per_carrier;
    const float symbol_samples  = static_cast<float>(config.getSymbolDuration());
    const float symbol_duration = symbol_samples / static_cast<float>(config.sample_rate);
    const float raw_bps         = static_cast<float>(bits_per_symbol) / symbol_duration;
    return raw_bps * getCodeRateValue(rate) * 0.9f;
}

} // namespace ofdm_link_adaptation
} // namespace ultra
