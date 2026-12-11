// waveform_selection.hpp - Waveform and rate selection algorithm
//
// Centralized algorithm for selecting waveform mode and code rate
// based on SNR and fading index. Used by both protocol negotiation
// and ModemEngine.

#pragma once

#include "protocol/frame_v2.hpp"  // WaveformMode
#include "protocol/rung_catalog.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/snr_scale.hpp"
#include "ultra/types.hpp"        // CodeRate

#include <array>
#include <cstddef>
#include <cstdlib>
#include <string>

namespace ultra {
namespace protocol {

// OFDM "is the wideband waveform viable?" ENTRY floors (in-band SNR, dB), keyed by
// channel class. SINGLE source of truth: both recommendWaveformAndRate() below
// (fading-index-keyed) and connection_policy::selectLadderRung() (enum-keyed)
// reference these, so the OFDM-vs-MC-DPSK entry decision cannot drift between the
// two call sites. Classification thresholds: kFadingAwgnMax / kFadingGoodMax (below).
inline constexpr float kOFDMEntryFloorModerateDb = 14.0f;
// The AWGN OFDM entry floor consulted by the two entry decisions (recommendWaveformAndRate,
// selectLadderRung). Below the ladder's lowest anchor selectCoherentOFDM already returns QPSK
// R1/4, so lowering it only moves the OFDM-vs-MC-DPSK boundary.
//
// MEASURED FLOOR: the single-frame FER is the wrong reference for an ARQ link that
// chase-combines its resends (measure_ack_fer, single shot, production geometry, 7.3 Hz: QPSK
// R1/4 42 % at 3 dB). The control plane at the edge decodes every acquired descriptor with its 82
// fixed bits pinned (~2 dB, INV-DESC-KNOWN-001), so it needs no extra margin over the data rung.
// The floor is the measured crossover on a peak-limited TX (`--tx-model hardware`): forced OFDM
// against forced MC-DPSK, 2 KB, two seeds - dial 1 dB MC-DPSK ahead (201/179 s against 349/206),
// 3 dB even (109/82 against 106/111), 5 dB OFDM (53/51 against 101/64), 7 dB OFDM (51/49 against
// 63/64). On that TX the DBPSK CONNECT reads ~dial - 5.45 dB and the OFDM judgment adds the 2.9 dB
// PAPR correction, so the crossover at dial ~3 dB is a judged 0.5 dB. A 2.5 dB floor keeps dial
// 3-5 dB links on MC-DPSK (GUI auto, 2.5 against 0.5, same seeds: dial 4 dB 137 -> 97 s, 5 dB
// 82 -> 58 s, 2 dB 210 -> 145 s with the follow crossing earlier).
// Rig-dependent (a real radio's distortion moves the OFDM waterfall):
// ULTRA_OFDM_FLOOR_AWGN_DB overrides. Read once.
inline constexpr float kOFDMEntryFloorAwgnMeasuredDb = 0.5f;
inline float ofdmEntryFloorAwgnDb() {
    static const float v = [] {
        if (const char* e = std::getenv("ULTRA_OFDM_FLOOR_AWGN_DB")) {
            const float f = std::strtof(e, nullptr);
            if (f >= 0.0f && f <= 20.0f) return f;
        }
        return kOFDMEntryFloorAwgnMeasuredDb;
    }();
    return v;
}
// The Good-class OFDM entry floor consulted by the two entry decisions (and the waveform-follow
// pick, which goes through selectLadderRung). As for AWGN, below the ladder's lowest anchor
// selectCoherentOFDM returns QPSK R1/4 anyway, so this moves only the OFDM-vs-MC-DPSK boundary.
//
// MEASURED FLOOR: the crossover on a peak-limited TX - forced OFDM against forced MC-DPSK on ITU
// Good, 2 KB, three seeds - dial 0 dB OFDM 488/455/439 s against MC-DPSK 542/604/428, 2 dB
// 442/293/489 against 521/536/1121, 4-8 dB even (152-173 against 113-221). The selection value on
// Good reads ~dial - 3.5 dB at these SNRs (the fading basis included) and the OFDM judgment adds
// 2.9, so a 2 dB floor enters OFDM from dial ~2.5 dB (GUI auto, 2 against 5 dB: dial 2 dB
// 565 -> 179 s, 4 dB 182 -> 159 s). Below the floor the follow still catches every reading that
// clears it. ULTRA_OFDM_FLOOR_GOOD_DB overrides. Read once.
inline constexpr float kOFDMEntryFloorGoodMeasuredDb = 2.0f;
inline float ofdmEntryFloorGoodDb() {
    static const float v = [] {
        if (const char* e = std::getenv("ULTRA_OFDM_FLOOR_GOOD_DB")) {
            const float f = std::strtof(e, nullptr);
            if (f >= 0.0f && f <= 20.0f) return f;
        }
        return kOFDMEntryFloorGoodMeasuredDb;
    }();
    return v;
}

// THE OFDM FLOORS ON THE CHANNEL SNR (INV-SNR-SCALE-001; the connect pick and the waveform follow
// alike, one scale). Measured on the dial (the gate's --snr-db, which the channel SNR estimates),
// 2026-12-11: forced OFDM QPSK R1/4 against forced MC-DPSK DQPSK R1/4, peak-limited TX, 2 KB, seeds
// 42-44, time to deliver (OFDM / MC-DPSK, summed over seeds):
//   AWGN      -1 dB 1.38   0 dB 1.63   1 dB 0.32   2 dB 0.31   3 dB 0.49
//   ITU Good   0 dB 1.23   1 dB 0.39   2 dB 0.37   3 dB 0.42
// OFDM's QPSK R1/4 waterfall lies between 0 and 1 dB on both channels (fading costs it no more than
// MC-DPSK there: both pay the flat fade), so one floor serves AWGN and Good: 0.5 dB, the crossover's
// midpoint (the pooled estimate's error at the floor is a fraction of the 1 dB bracket). The
// automatic MC-DPSK rung there is 16-FSK-F, slower than the DQPSK of the race, so OFDM's margin above
// the floor is wider than measured. Until 2026-12-11 they were 3.0 / 2.5 dB: the 2026-12-01
// crossovers, read on the old judged scale and carried to the dial. Moderate: no crossover measured;
// 11.5 dB is where the judged floor of 14 sat (a Moderate DBPSK reading with its +5 dB fading basis,
// then the PAPR correction: dial - 5.45 + 5 + 2.9). The class only exists once the coherence verdict
// has OFDM data, so it binds the follow, never the connect pick. The AWGN / Good class still sets the
// OFDM entry rate and the 16-FSK crossover. ULTRA_OFDM_FLOOR_AWGN_DB / ULTRA_OFDM_FLOOR_GOOD_DB
// (rig-dependent: a real radio's distortion moves the OFDM waterfall) set these, on the dial. Read once.
inline constexpr float kOfdmChannelFloorAwgnDb = 0.5f;
inline constexpr float kOfdmChannelFloorFadingDb = 0.5f;
inline constexpr float kOfdmChannelFloorModerateDb = 11.5f;
inline float ofdmChannelFloorDb(int fading_class /* FadingClass */) {
    static const float awgn = [] {
        if (const char* e = std::getenv("ULTRA_OFDM_FLOOR_AWGN_DB")) {
            const float f = std::strtof(e, nullptr);
            if (f >= -10.0f && f <= 30.0f) return f;
        }
        return kOfdmChannelFloorAwgnDb;
    }();
    static const float good = [] {
        if (const char* e = std::getenv("ULTRA_OFDM_FLOOR_GOOD_DB")) {
            const float f = std::strtof(e, nullptr);
            if (f >= -10.0f && f <= 30.0f) return f;
        }
        return kOfdmChannelFloorFadingDb;
    }();
    return fading_class == 0 ? awgn : fading_class == 1 ? good : kOfdmChannelFloorModerateDb;
}

// Fading-class boundaries on the amplitude-equivalent scale (power CV / 2): the OFDM index
// (INV-OFDM-FADING-INDEX-001) and the MC-DPSK index (frequency CV of its carriers + temporal CV)
// both read it. There is no Poor class: no index identifies ITU Poor (it reads like Good / Moderate,
// wideband and 500 Hz alike), and the coherence verdict separates Good from Moderate only.
//
// Good vs Moderate: no fading index separates them. The noise-corrected MC-DPSK CONNECT index reads
// them alike (16-FSK 0.47-0.64 / 0.58-0.68, DBPSK 0.39-0.53 / 0.48-0.57, 500 Hz 0.37-0.43 /
// 0.50-0.56 with ITU Poor 0.54-0.56; tools/lowsnr_floor --connect, 2026-12-06), and the OFDM index
// reads Good, Moderate and Poor alike (medians 0.27-0.30). The index alone classes AWGN or fading
// (connection_policy::fadingIndexClassInput); Good vs Moderate is the Doppler-coherence verdict's
// (coherenceAdjustedFadingIndex). (The July calibration's centers, Good 0.62 / Moderate 0.90,
// belonged to an estimator no longer in the code.)

// AWGN<->fading boundary: the balanced-error decision boundary between the OFDM index's measured
// per-frame distributions on a channel that does not fade (AWGN, also under the GUI's TX filter and a
// 300-2700 Hz IF filter) and on ITU Good / Moderate / Poor, wideband, 0-30 dB in-band, 5 seeds x 24
// frames per cell through the production receiver (tools/fading_index_sweep; CHANGELOG 2026-12-05):
// 0.13, balanced per-frame error 2.3 % (pooled readings). The old index's best boundary on the same
// frames (0.235) erred on 22 %. The MC-DPSK CONNECT index reads AWGN 0.08-0.11 at 0-20 dB (0.15 at
// -6) and ITU Good / Moderate 0.39-0.61 (tools/lowsnr_floor --connect), clear of it.
inline constexpr float kFadingAwgnMax = 0.13f;
// Good<->Moderate boundary: between the coherence verdict's representative indices (Good 0.40,
// Moderate 0.85), and the cap of what the index alone may say (fadingIndexClassInput). Any value
// between the two representatives classes the same; 0.76 is the July ML midpoint, kept so the
// index-alone class of a reading 0.40-0.76 is unchanged.
inline constexpr float kFadingGoodMax = 0.76f;
// The WAVEFORM FOLLOW's OFDM floors (the up-crossing in a session): 2.5 / 5 dB, validated on the
// session's DPSK DATA-scale readings (Connection::sessionLadderPick, BUG-FOLLOW-ENTRY-TWO-SCALES).
// The entry floors above are measured on the CONNECT's control-frame reading; judged against them
// the follow crosses at dial ~0 dB, so it keeps its own until its crossover is measured on one
// scale with the entry's. Returned as the shift over the active entry floor for the class.
inline constexpr float kOFDMFollowFloorAwgnDb = 2.5f;
inline constexpr float kOFDMFollowFloorGoodDb = 5.0f;
inline float ofdmFollowFloorShiftDb(float fading_index) {
    if (fading_index < kFadingAwgnMax) return std::max(0.0f, kOFDMFollowFloorAwgnDb - ofdmEntryFloorAwgnDb());
    if (fading_index < kFadingGoodMax) return std::max(0.0f, kOFDMFollowFloorGoodDb - ofdmEntryFloorGoodDb());
    return 0.0f;
}

enum class FadingClass { AWGN = 0, GOOD = 1, MODERATE = 2 };
inline FadingClass classifyFading(float fading_index) {
    if (fading_index < kFadingAwgnMax) return FadingClass::AWGN;
    if (fading_index < kFadingGoodMax) return FadingClass::GOOD;
    return FadingClass::MODERATE;
}

// kRungDisabledDb (a connect anchor never cleared): rung_catalog.hpp.

// Waveform + rate recommendation
struct WaveformRecommendation {
    WaveformMode waveform;
    CodeRate rate;
    float estimated_throughput_bps;
};

inline constexpr uint32_t kOFDMWideSampleRate = 48000;
inline constexpr uint32_t kOFDMWideSymbolSamples = 1024 + 128;
inline constexpr uint32_t kOFDMWideCarriers = 59;

// Per-rate METADATA only — selection is the coherent ladder below, not per-rate gates.
// Kept for the frame's codeword count (recommendCWCount), the window rule
// (connection_policy ofdmWindowSize) and the raw-rate estimate (estimateWideOFDMRawBps).
struct OFDMCodeRateDescriptor {
    CodeRate rate = CodeRate::R1_4;
    float code_rate = 0.25f;
    int wide_cw_count = v2::kDefaultFixedFrameCodewords;
};

inline constexpr std::array<OFDMCodeRateDescriptor, 5> kOFDMCodeRateDescriptors{{
    // rate           code_rate    cw
    {CodeRate::R1_4, 0.25f,       v2::kDefaultFixedFrameCodewords},
    {CodeRate::R1_2, 0.50f,       8},
    {CodeRate::R2_3, 2.0f / 3.0f, 8},
    {CodeRate::R3_4, 0.75f,       8},
    {CodeRate::R5_6, 5.0f / 6.0f, 8},
}};

inline const OFDMCodeRateDescriptor* ofdmCodeRateDescriptor(CodeRate rate) {
    for (const auto& descriptor : kOFDMCodeRateDescriptors) {
        if (descriptor.rate == rate) {
            return &descriptor;
        }
    }
    return nullptr;
}

inline const OFDMCodeRateDescriptor& fallbackOFDMCodeRateDescriptor() {
    return kOFDMCodeRateDescriptors.front();
}

// ============================================================================
// COHERENT OFDM RATE LADDERS — the CONNECT-time (mod, rate) pick, and the set of
// rungs the receiver authority may command in a session.
//
// The OFDM band is coherent-only (differential modulation is MC-DPSK's). One ordered
// ladder of (modulation, code-rate) rungs, each with a per-fading-class minimum
// in-band SNR "anchor" (dB). recommendDataMode() walks it HIGH throughput → LOW
// and picks the first rung the (snr, fading_class) clears; below every anchor the
// pick is the QPSK R1/4 floor rung, so once OFDM is selected at all it always
// qualifies. In a session the receiver authority chooses the rung
// (connection_rate.cpp: the latent controller and the EVM/mutual-information selector);
// it reads these tables only for which rungs are enabled (coherentRungLocallyEnabled).
// Each rung's anchors are in its rung catalog record (rung_catalog.hpp, CONNECT ANCHORS, with their
// measurements); the two ladders below are built from it, fastest first (rung::kBySpeed).
// kRungDisabledDb = not auto-selected (forceable).
// ============================================================================
struct CoherentRung {
    Modulation mod;
    CodeRate rate;
    float min_snr_db[3];  // indexed by FadingClass: [AWGN, GOOD, MODERATE]
};

constexpr std::size_t narrowCoherentLadderSize() {
    std::size_t n = 0;
    for (const auto& r : rung::kOfdm) n += rung::onNarrowLadder(r) ? 1 : 0;
    return n;
}
// The 500 Hz ladder: the rungs with a 500 Hz anchor, fastest first; one threshold for every channel
// class. Below its last rung the pick is QPSK R1/4.
constexpr std::array<CoherentRung, narrowCoherentLadderSize()> buildNarrowCoherentLadder() {
    std::array<CoherentRung, narrowCoherentLadderSize()> out{};
    std::size_t n = 0;
    for (std::size_t k = rung::kOfdmCount; k-- > 0;) {
        const rung::OfdmRung& r = rung::kOfdm[rung::kBySpeed[k] - 1];
        if (!rung::onNarrowLadder(r)) continue;
        const float t = r.narrow_connect_db;
        out[n++] = {r.mod, r.rate, {t, t, t}};
    }
    return out;
}
// The wideband ladder: every OFDM rung, fastest first, with its per-class anchors; the last row is
// the QPSK R1/4 floor.
constexpr std::array<CoherentRung, rung::kOfdmCount> buildWideCoherentLadder() {
    std::array<CoherentRung, rung::kOfdmCount> out{};
    std::size_t n = 0;
    for (std::size_t k = rung::kOfdmCount; k-- > 0;) {
        const rung::OfdmRung& r = rung::kOfdm[rung::kBySpeed[k] - 1];
        out[n++] = {r.mod, r.rate, {r.connect_db[0], r.connect_db[1], r.connect_db[2]}};
    }
    return out;
}
inline constexpr auto kNarrowCoherentLadder = buildNarrowCoherentLadder();
inline constexpr auto kWideCoherentLadder = buildWideCoherentLadder();
static_assert(kWideCoherentLadder[rung::kOfdmCount - 1].mod == Modulation::QPSK &&
                  kWideCoherentLadder[rung::kOfdmCount - 1].rate == CodeRate::R1_4,
              "the wideband ladder ends on the QPSK R1/4 floor");
static_assert(rung::kOfdm[kRungIdxQpskR14 - 1].connect_db[2] == kOFDMEntryFloorModerateDb,
              "the floor rung's Moderate anchor is the OFDM Moderate entry floor");

struct CoherentPick {
    Modulation mod;
    CodeRate rate;
};

// The ladders' picks read each rung at an SNR given by rung_snr(mod, rate): one scalar for every
// rung (selectCoherentOFDM, the reading-scale callers), or on the channel SNR each rung's own data
// span (OfdmDataSnrOnChannel).
//
// The connect-time narrowband pick: the highest kNarrowCoherentLadder rung the SNR clears, else
// QPSK R1/4. One column for every fading class.
template <typename RungSnr>
inline CoherentPick selectNarrowCoherentOFDMBy(const RungSnr& rung_snr) {
    for (const auto& row : kNarrowCoherentLadder) {
        if (rung_snr(row.mod, row.rate) >= row.min_snr_db[0]) {
            return {row.mod, row.rate};
        }
    }
    return {Modulation::QPSK, CodeRate::R1_4};
}
inline CoherentPick selectNarrowCoherentOFDM(float snr_db, float /*fading_index*/) {
    return selectNarrowCoherentOFDMBy([snr_db](Modulation, CodeRate) { return snr_db; });
}

// Highest wideband ladder rung whose per-class anchor the (snr, fading) clears. Falls back
// to the QPSK R1/4 floor (the last entry always qualifies once above the entry floor).
template <typename RungSnr>
inline CoherentPick selectCoherentOFDMBy(const RungSnr& rung_snr, float fading_index) {
    const int cls = static_cast<int>(classifyFading(fading_index));
    for (const auto& rung : kWideCoherentLadder) {
        if (rung_snr(rung.mod, rung.rate) >= rung.min_snr_db[cls]) {
            return {rung.mod, rung.rate};
        }
    }
    return {Modulation::QPSK, CodeRate::R1_4};
}
inline CoherentPick selectCoherentOFDM(float snr_db, float fading_index) {
    return selectCoherentOFDMBy([snr_db](Modulation, CodeRate) { return snr_db; }, fading_index);
}

// A rung judged on the CHANNEL SNR (INV-SNR-SCALE-001): the in-band SNR its own data span gets
// there, channel + the peak-over-channel constant + the span's level under the peak
// (snr_scale::spanSnrDb, levels measured on the production render). The anchors are on that scale:
// each was measured on the data's in-band SNR (rung_catalog.hpp, CONNECT ANCHORS). Peak control
// backs the denser constellations further off the peak (64QAM data 3.3 dB under QPSK R1/4's,
// wideband), so a channel clears a dense rung later than one scalar would say - the job the PAPR
// correction did with one offset for every rung. NaN for a rung the scale does not table (never
// picked).
struct OfdmDataSnrOnChannel {
    float channel_db;
    bool narrow;
    float operator()(Modulation mod, CodeRate rate) const {
        snr_scale::SpanId id{snr_scale::Span::OfdmData, mod, rate};
        id.narrow = narrow;
        return snr_scale::spanSnrDb(channel_db, id);
    }
};

// The canonical rung index (kRungIdx*) and every per-rung property: rung_catalog.hpp.

// The authority field is five bits wide while canonical rung indices occupy only the
// low nibble. Bit 4 marks the bounded R1/2->R2/3 startup command as a one-shot physical
// probe. An upgraded sender rolls back before retransmitting if that probe receives no
// ACK; an older sender safely ignores the out-of-range value.
inline constexpr uint8_t kRungAuthorityStartupProbeFlag = 0x10;
inline constexpr uint8_t kRungAuthorityIndexMask = 0x0F;
static_assert(kRungIdxCount <= kRungAuthorityStartupProbeFlag,
              "canonical rung indices must fit below the startup-probe flag");

// (mod, rate) -> canonical index; kRungIdxNone when the pair is not a coherent rung.
inline uint8_t coherentRungIndexFor(Modulation mod, CodeRate rate) {
    return rung::ofdmId(mod, rate);
}

// canonical index -> (mod, rate); QPSK R1/4 floor for anything unknown.
inline CoherentPick coherentRungFromIndex(uint8_t idx) {
    if (const rung::OfdmRung* r = rung::ofdm(idx)) return {r->mod, r->rate};
    return {Modulation::QPSK, CodeRate::R1_4};
}

// Parse the live measurement overrides atomically.  A present-but-invalid field makes
// the whole environment profile malformed: accepting the other half would silently turn
// a typo into a different physical experiment.  A valid field with the other field
// UNSET remains a supported partial override; its complement is selected automatically.
struct EnvironmentForcedDataProfile {
    Modulation modulation = Modulation::AUTO;
    CodeRate code_rate = CodeRate::AUTO;
    bool malformed = false;

    bool forced() const {
        return !malformed &&
               (modulation != Modulation::AUTO || code_rate != CodeRate::AUTO);
    }
};

inline EnvironmentForcedDataProfile forcedDataProfileFromEnvironment() {
    EnvironmentForcedDataProfile profile;
    if (const char* env = std::getenv("ULTRA_FORCE_DATA_MOD")) {
        const std::string s(env);
        if      (s == "DBPSK")                  profile.modulation = Modulation::DBPSK;
        else if (s == "BPSK")                   profile.modulation = Modulation::BPSK;
        else if (s == "DQPSK")                  profile.modulation = Modulation::DQPSK;
        else if (s == "QPSK")                   profile.modulation = Modulation::QPSK;
        else if (s == "D8PSK")                  profile.modulation = Modulation::D8PSK;
        else if (s == "QAM8" || s == "8PSK")   profile.modulation = Modulation::QAM8;
        else if (s == "QAM16" || s == "16QAM") profile.modulation = Modulation::QAM16;
        else if (s == "QAM32" || s == "32QAM") profile.modulation = Modulation::QAM32;
        else if (s == "QAM64" || s == "64QAM") profile.modulation = Modulation::QAM64;
        else                                      profile.malformed = true;
    }
    if (const char* env = std::getenv("ULTRA_FORCE_DATA_RATE")) {
        const std::string s(env);
        // Only a rate the data-frame code implements (v2::isImplementedCodeRate): R1/3 has no
        // code, and forcing it sized frames for a codeword the codec does not produce
        // (BUG-R13-FRAME-SIZE-VS-CODEC). An unimplemented rate is malformed like a typo.
        if      (s == "R1_4" || s == "r1_4") profile.code_rate = CodeRate::R1_4;
        else if (s == "R1_2" || s == "r1_2") profile.code_rate = CodeRate::R1_2;
        else if (s == "R2_3" || s == "r2_3") profile.code_rate = CodeRate::R2_3;
        else if (s == "R3_4" || s == "r3_4") profile.code_rate = CodeRate::R3_4;
        else if (s == "R5_6" || s == "r5_6") profile.code_rate = CodeRate::R5_6;
        else                                    profile.malformed = true;
        static_assert(v2::isImplementedCodeRate(CodeRate::R1_4) &&
                      v2::isImplementedCodeRate(CodeRate::R1_2) &&
                      v2::isImplementedCodeRate(CodeRate::R2_3) &&
                      v2::isImplementedCodeRate(CodeRate::R3_4) &&
                      v2::isImplementedCodeRate(CodeRate::R5_6),
                      "every forceable rate has a code");
    }
    if (profile.malformed) {
        // Fail the environment override as one unit; never preserve a valid half next
        // to a typo.  Callers that own logging can diagnose `malformed` explicitly.
        profile.modulation = Modulation::AUTO;
        profile.code_rate = CodeRate::AUTO;
    }
    return profile;
}

inline CodeRate forcedDataCodeRateFromEnvironment() {
    return forcedDataProfileFromEnvironment().code_rate;
}

inline bool environmentForcesDataProfile() {
    return forcedDataProfileFromEnvironment().forced();
}

// ULTRA_LOCK_RATE: a non-zero value pins the negotiated rate for the QSO. Read live on every
// call (never cached): a lock applied while connected takes effect.
inline bool operatorLocksRate() {
    const char* lock = std::getenv("ULTRA_LOCK_RATE");
    return lock != nullptr && std::atoi(lock) != 0;
}

// ULTRA_MAX_OFDM_RATE: the operator's ceiling on the automatic OFDM code rate (R1_2, R2_3 or
// R3_4, either case). CodeRate::AUTO = no cap (unset or anything else). Read live on every call.
inline CodeRate operatorMaxOfdmRate() {
    const char* env = std::getenv("ULTRA_MAX_OFDM_RATE");
    if (env == nullptr) return CodeRate::AUTO;
    const std::string s(env);
    return (s == "R1_2" || s == "r1_2") ? CodeRate::R1_2
         : (s == "R2_3" || s == "r2_3") ? CodeRate::R2_3
         : (s == "R3_4" || s == "r3_4") ? CodeRate::R3_4
         : CodeRate::AUTO;  // anything else = no cap (AUTO sentinel)
}

// The first coherent group runs at QPSK R1/2 (capRxAuthorityInitialRung). At 20-25 dB the
// QPSK R1/2 first group supports the pick in 243/243 GUI sessions (at ~3-5 s per session,
// BUG-ENTRY-PROBE-COST); on the rig, MPG@20 transfers starting at R3/4 leave every first
// group incomplete.
// The CONNECT measurement is made on MC-DPSK and does not predict the first
// coherent-OFDM payload margin reliably on a fading channel.  RX authority has
// no coherent observations yet, so its automatic bootstrap is deliberately the
// proven QPSK R1/2 rung; the first real OFDM group then hands control to the
// measured-outcome ladder.  An already-resolved operator force bypasses this cap.
inline CoherentPick capRxAuthorityInitialRung(Modulation mod,
                                              CodeRate rate,
                                              bool authority_enabled,
                                              bool operator_forced = false) {
    if (!authority_enabled || operator_forced) return {mod, rate};
    const uint8_t idx = coherentRungIndexFor(mod, rate);
    if (idx == kRungIdxNone || idx <= kRungIdxQpskR12) return {mod, rate};
    return {Modulation::QPSK, CodeRate::R1_2};
}

// A commanded rung is obeyable only if the LOCAL ladder knows it: clamp defensively
// rather than transmit a rung the local tables never validated.
inline bool coherentRungLocallyEnabled(Modulation mod, CodeRate rate) {
    const rung::OfdmRung* r = rung::ofdm(rung::ofdmId(mod, rate));
    return r != nullptr && rung::commandable(*r);  // a fully-disabled row is a placeholder
}

// Nearest locally-enabled rung at or below idx (canonical order is monotone in
// speed), kRungIdxNone if nothing at/below is enabled. EVERY consumer of rung
// INDEX ARITHMETIC must snap through this: raw index steps (cur-2 strides,
// down-limits) are blind to anchor-table holes: a demote that lands on a disabled
// rung (e.g. QAM8 R3/4) is refused by the sender's enabled-guard, and the link keeps
// re-cratering the current rung with a correct DOWN verdict standing the whole time.
inline uint8_t snapRungIndexDownToEnabled(uint8_t idx) {
    if (idx >= kRungIdxCount) idx = kRungIdxCount - 1;
    for (int i = static_cast<int>(idx); i >= kRungIdxQpskR14; --i) {
        const CoherentPick p = coherentRungFromIndex(static_cast<uint8_t>(i));
        if (coherentRungLocallyEnabled(p.mod, p.rate)) return static_cast<uint8_t>(i);
    }
    return kRungIdxNone;
}
// First ENABLED rung strictly above idx, or kRungIdxNone: the climb's mirror of
// snapRungIndexDownToEnabled (disabled anchor rows are HOLES; raw arithmetic on rung indices is a
// known deadlock source).
inline uint8_t snapRungIndexUpToEnabled(uint8_t idx) {
    for (int r = static_cast<int>(idx) + 1; r < static_cast<int>(kRungIdxCount); ++r) {
        const CoherentPick p = coherentRungFromIndex(static_cast<uint8_t>(r));
        if (coherentRungLocallyEnabled(p.mod, p.rate)) return static_cast<uint8_t>(r);
    }
    return kRungIdxNone;
}

// RX-AUTHORITY (always on): the receiver maps its fresh per-group channel
// measurements through the rate selector and commands the sender's next rung on every group ACK
// ([rate_hint|rung_cmd] = one absolute 5-bit rung word); the sender obeys (descriptor commit).

// The stuck-frame escape's one-rung step on the OFDM code-rate ladder (R1/4 < R1/2 < R2/3 < R3/4,
// the rates a coherent rung uses below the modulation steps): the next more robust rate, or `r`
// itself at the floor or off the ladder.
inline CodeRate moreRobustOfdmCodeRate(CodeRate r) {
    switch (r) {
        case CodeRate::R1_2: return CodeRate::R1_4;
        case CodeRate::R2_3: return CodeRate::R1_2;
        case CodeRate::R3_4: return CodeRate::R2_3;
        default: return r;
    }
}

inline float estimateWideOFDMRawBps(Modulation mod, CodeRate rate) {
    const auto* descriptor = ofdmCodeRateDescriptor(rate);
    if (descriptor == nullptr) {
        descriptor = &fallbackOFDMCodeRateDescriptor();
    }
    const int pilot_spacing = ofdm_link_adaptation::recommendedPilotSpacing(mod, rate);
    const auto bits_per_symbol = static_cast<float>(
        ofdm_link_adaptation::bitsPerOFDMSymbol(
            static_cast<int>(kOFDMWideCarriers), true, pilot_spacing, mod));
    const float symbol_rate =
        static_cast<float>(kOFDMWideSampleRate) / static_cast<float>(kOFDMWideSymbolSamples);
    return bits_per_symbol * symbol_rate * descriptor->code_rate;
}

inline float ofdmCodeRateValue(CodeRate rate) {
    if (const auto* descriptor = ofdmCodeRateDescriptor(rate)) {
        return descriptor->code_rate;
    }
    return fallbackOFDMCodeRateDescriptor().code_rate;
}

// The code rate of the connect-time wideband ladder pick at (snr, fading): the rate half of
// selectCoherentOFDM (kWideCoherentLadder), for recommendWaveformAndRate() and the bootstrap
// cap below. The in-session rate is the receiver authority's (connection_rate.cpp).
inline CodeRate selectOFDMCodeRate(float snr_db, float fading_index) {
    return selectCoherentOFDM(snr_db, fading_index).rate;
}

// Initial OFDM rate at handshake bootstrap: start at the LADDER rate for the measured
// (snr, fading) — never above what the ladder supports, but no more conservative either.
// The per-class anchors (kWideCoherentLadder: AWGN from measure_ack_fer, GOOD measured)
// ARE the measured connect-time reliability for that channel, so the connect-time
// SNR+fading already picks the right starting rung. (A blanket "on fading, pin to R1/2
// and climb" rule would freeze fading channels at R1/2 whenever adaptation is off, even
// where the ladder has a measured R2/3+.)
inline CodeRate capInitialOFDMRate(float snr_db, float fading_index, CodeRate candidate) {
    const CodeRate ladder_rate = selectOFDMCodeRate(snr_db, fading_index);
    return (ofdmCodeRateValue(candidate) < ofdmCodeRateValue(ladder_rate))
               ? candidate
               : ladder_rate;
}

inline CodeRate capInitialOFDMRate(float snr_db,
                                   float fading_index,
                                   CodeRate candidate,
                                   Modulation modulation) {
    // ULTRA_FORCE_DATA_RATE: the operator is probing a specific rung — no demotion.
    if (forcedDataCodeRateFromEnvironment() != CodeRate::AUTO) {
        return candidate;
    }
    // R2/3 entry basis: decouple the ENTRY rate from the Good/Moderate classifier, which is
    // unreliable on real hardware (it coin-flips a genuinely-Good channel between Good and
    // Moderate, dropping the entry from R3/4 to R1/2). On any FADING channel at usable SNR
    // (>=18 dB) start every coherent-QPSK
    // connection at the robust R2/3 basis regardless of the (unreliable) Good-vs-Moderate
    // class, and let the closed-loop adaptive ladder climb to R3/4 on MEASURED headroom.
    //   GATED ON FADING PRESENT (fading_index >= kFadingAwgnMax): on a genuine AWGN channel
    //   there is no fade margin to recover and R3/4 is the measured-correct rung — a blanket
    //   R2/3 pin there is a pure ~11% throughput loss (OTASim AWGN@20: R3/4 2150 vs R2/3 1920
    //   bps). The fading_index cannot split Good from Moderate but it cleanly separates AWGN
    //   (~0) from any fading channel (~0.5), which is exactly the distinction this gate needs.
    // Entry-only: called from the responder's entry pick (connection_handlers.cpp
    // pickConnectEntryRung, which a manual accept runs too) and the waveform follow's OFDM entry
    // pick (connection_follow.cpp); the receiver's rate commands are not gated,
    // so R2/3->R3/4 still happens on measured headroom.
    if (modulation == Modulation::QPSK && snr_db >= 18.0f &&
        fading_index >= kFadingAwgnMax) {
        return CodeRate::R2_3;
    }
    // Coherent-only band: modulation does not change the cap.
    return capInitialOFDMRate(snr_db, fading_index, candidate);
}

// Recommend waveform and rate based on SNR and fading index
//
// The fading index is on the class scale of kFading*Max (OFDM: INV-OFDM-FADING-INDEX-001; MC-DPSK:
// frequency + temporal CV). Raw-PHY estimates below use the strict definition
// `data_carriers × bits/sym × sym_rate × code_rate` against the
// production geometry (8-car MC-DPSK; 1024-FFT 59-car OFDM-CHIRP with
// CP=LONG, 1152 samples/symbol; pilots from
// `ofdm_link_adaptation::recommendedPilotSpacing()`).
//
// - Below the class's OFDM entry floor (ofdmEntryFloorAwgnDb / ofdmEntryFloorGoodDb /
//   kOFDMEntryFloorModerateDb; Poor never): MC-DPSK.
// - At or above it: OFDM_CHIRP at the ladder rate (selectOFDMCodeRate).
// The throughput estimates are raw-PHY placeholders, not the selected rung's rate.
//
// Fading classes: kFadingAwgnMax / kFadingGoodMax (single source above).
inline WaveformRecommendation recommendWaveformAndRate(float snr_db, float fading_index) {
    WaveformRecommendation rec;
    const float ofdm_floor =
        (fading_index < kFadingAwgnMax) ? ofdmEntryFloorAwgnDb() :
        (fading_index < kFadingGoodMax) ? ofdmEntryFloorGoodDb() : kOFDMEntryFloorModerateDb;

    if (snr_db < ofdm_floor) {
        // Low SNR: MC-DPSK 8 carriers is most robust
        rec.waveform = WaveformMode::MC_DPSK;
        rec.rate = CodeRate::R1_4;
        rec.estimated_throughput_bps = 375.0f;
    }
    else {
        // At or above the class's floor: OFDM_CHIRP at the class's ladder rate (the class enters
        // through the floor above and the ladder column).
        rec.waveform = WaveformMode::OFDM_CHIRP;
        rec.rate = selectOFDMCodeRate(snr_db, fading_index);
        rec.estimated_throughput_bps = estimateWideOFDMRawBps(Modulation::DQPSK, rec.rate);
    }

    return rec;
}

// Recommend modulation and code rate for data mode within an established connection
// This is used after waveform negotiation to set the data transmission parameters.
// Its OFDM_CHIRP rate is selectOFDMCodeRate(), the rate recommendWaveformAndRate() reports.
//
// For OFDM_CHIRP: the wideband ladder (selectCoherentOFDM over kWideCoherentLadder) picks
// modulation and rate.
// For OFDM_NARROW: the narrowband ladder (selectNarrowCoherentOFDM).
// For MC-DPSK: Always DQPSK R1/4
//
template <typename RungSnr>
inline void recommendDataModeBy(const RungSnr& rung_snr, WaveformMode waveform,
                                Modulation& mod, CodeRate& rate, float fading_index) {
    // Test-only override: ULTRA_FORCE_DATA_MOD / ULTRA_FORCE_DATA_RATE
    // bypass the corresponding automatic choice so we can probe a specific rung on a
    // live channel.  A complete pair short-circuits the selector; a one-field force
    // resolves the unforced half normally instead of returning it uninitialized.
    const EnvironmentForcedDataProfile environment_force =
        forcedDataProfileFromEnvironment();
    const Modulation forced_mod = environment_force.modulation;
    const CodeRate forced_rate = environment_force.code_rate;
    const auto apply_environment_force = [&] {
        if (forced_mod != Modulation::AUTO) {
            mod = forced_mod;
        }
        if (forced_rate != CodeRate::AUTO) {
            rate = forced_rate;
        }
    };
    if (forced_mod != Modulation::AUTO && forced_rate != CodeRate::AUTO) {
        apply_environment_force();
        return;
    }

    // MC-DPSK always uses DQPSK R1/4 for robustness
    if (waveform == WaveformMode::MC_DPSK) {
        mod = Modulation::DQPSK;
        rate = CodeRate::R1_4;
        apply_environment_force();
        return;
    }

    // OFDM_NARROW: the measured narrowband ladder (kNarrowCoherentLadder).
    if (waveform == WaveformMode::OFDM_NARROW) {
        const CoherentPick pick = selectNarrowCoherentOFDMBy(rung_snr);
        mod = pick.mod;
        rate = pick.rate;
        apply_environment_force();
        return;
    }

    // OFDM band is COHERENT-ONLY. The single coherent ladder picks BOTH modulation and rate
    // from the measured per-fading-class anchors. See docs/RATE_LADDER_ANCHORS.md.
    const CoherentPick pick = selectCoherentOFDMBy(rung_snr, fading_index);
    mod = pick.mod;
    rate = pick.rate;
    apply_environment_force();
}
inline void recommendDataMode(float snr_db, WaveformMode waveform,
                              Modulation& mod, CodeRate& rate, float fading_index = 0.0f) {
    recommendDataModeBy([snr_db](Modulation, CodeRate) { return snr_db; }, waveform, mod, rate,
                        fading_index);
}
// The same on the link's channel SNR: every OFDM rung judged at its own data span's SNR.
inline void recommendDataModeOnChannel(float channel_db, WaveformMode waveform,
                                       Modulation& mod, CodeRate& rate, float fading_index = 0.0f) {
    recommendDataModeBy(OfdmDataSnrOnChannel{channel_db, waveform == WaveformMode::OFDM_NARROW},
                        waveform, mod, rate, fading_index);
}

// Conservative raw-PHY bitrate estimate per waveform mode. Used by
// TNC STATS and GUI wire-time estimators that need a single bps
// number without knowing the active rate/modulation pair. The numbers
// are the documented "raw PHY (theoretical maximum)" from
// README.md for the production geometry — they are deliberately
// pessimistic vs the per-rate ladder, so use selectOFDMCodeRate()
// when the caller wants per-rate precision.
inline int estimatedBitrateBpsForMode(WaveformMode mode) {
    switch (mode) {
    case WaveformMode::OFDM_NARROW:
        return 386;   // DQPSK R1/2, 18 data carriers @ 21.429 sym/s
    case WaveformMode::MC_DPSK:
        return 375;   // 8 carriers DQPSK R1/4 @ 93.75 sym/s
    case WaveformMode::OFDM_CHIRP:
        return 2208;  // DQPSK R1/2, 53 data carriers @ 41.667 sym/s
    case WaveformMode::OTFS_EQ:
    case WaveformMode::OTFS_RAW:
    case WaveformMode::MFSK:
    case WaveformMode::AUTO:
        return 0;
    }
    return 0;
}

} // namespace protocol
} // namespace ultra
