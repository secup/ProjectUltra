// airtime.cpp - the airtime model (include/ultra/airtime.hpp, INV-AIRTIME-001), from the geometry the
// encoder builds on. CTest Airtime pins every shape to ModemEngine's output.

#include "ultra/airtime.hpp"

#include "ofdm_chirp_waveform.hpp"
#include "protocol/mcdpsk_frame.hpp"
#include "psk/multi_carrier_dpsk_config.hpp"
#include "sync/chirp_sync.hpp"
#include "tone_burst_ack/tone_burst_constants.hpp"
#include "ultra/control_profile.hpp"
#include "ultra/ofdm_link_adaptation.hpp"
#include "ultra/station_clock.hpp"

#include <algorithm>

namespace ultra::airtime {

namespace {

namespace tba = waveform::tone_burst_ack;

// The OFDM geometry a session runs (ModemEngine::applyOfdmGeometryFor): the wideband preset, or the
// 500 Hz one.
const ModemConfig& ofdmGeometry(Waveform w) {
    static const ModemConfig wide = presets::balanced();
    static const ModemConfig narrow = presets::narrowbandOFDM();
    return w == Waveform::OfdmNarrow ? narrow : wide;
}

// The MC-DPSK geometry: the 500 Hz handshake preset, or the wideband one at the rung's carriers and
// baud, on the modulation's constellation.
MultiCarrierDPSKConfig mcDpskGeometry(Waveform w, Modulation mod, int carriers, int samples_per_symbol) {
    MultiCarrierDPSKConfig cfg = mc_dpsk_presets::robust_mid();
    if (w == Waveform::McDpskNarrow) {
        cfg = mc_dpsk_presets::narrowband();
    } else {
        cfg.num_carriers = std::max(1, carriers);
        cfg.samples_per_symbol = std::max(1, samples_per_symbol);
    }
    cfg.setModulation(mod);
    return cfg;
}

// OFDM: an LTS pair and the data symbols for `codewords` x 648 coded bits on the rung's pilot grid.
uint64_t ofdmFrame(Waveform w, Modulation mod, CodeRate rate, int codewords) {
    const ModemConfig& g = ofdmGeometry(w);
    return static_cast<uint64_t>(ofdm_link_adaptation::minSamplesForCWCountExplicit(
        std::max(1, codewords), mod, g.num_carriers, /*use_pilots=*/true,
        ofdm_link_adaptation::recommendedPilotSpacing(mod, rate),
        static_cast<int>(g.getSymbolDuration())));
}

// MC-DPSK: the data symbols for `bits` coded bits (the modulator packs the whole frame, then rounds
// up to a whole symbol time).
uint64_t mcDpskSymbols(const MultiCarrierDPSKConfig& cfg, int bits) {
    const int per_symbol = cfg.bitsPerSymbolTime();
    const int symbols = (std::max(0, bits) + per_symbol - 1) / per_symbol;
    return static_cast<uint64_t>(symbols) * static_cast<uint64_t>(cfg.samples_per_symbol);
}

constexpr int kLdpcCodewordBits = 648;

}  // namespace

bool isOfdm(Waveform w) { return w == Waveform::OfdmWide || w == Waveform::OfdmNarrow; }

uint64_t ofdmSymbolSamples(Waveform w) {
    return isOfdm(w) ? static_cast<uint64_t>(ofdmGeometry(w).getSymbolDuration()) : 0;
}

uint64_t anchorSamples(Waveform w) {
    if (isOfdm(w)) {
        return sync::ChirpSync::totalSamplesFor(OFDMChirpWaveform::chirpConfigFor(ofdmGeometry(w)));
    }
    const MultiCarrierDPSKConfig cfg =
        mcDpskGeometry(w, control_profile::kMcDpsk.modulation, 8, 1024);
    const uint64_t training =
        static_cast<uint64_t>(cfg.training_symbols + 1) * static_cast<uint64_t>(cfg.samples_per_symbol);
    return sync::ChirpSync::totalSamplesFor(cfg.getChirpConfig()) + training;
}

uint64_t frameSamples(const FrameShape& f) {
    if (isOfdm(f.waveform)) return ofdmFrame(f.waveform, f.modulation, f.rate, f.codewords);
    const MultiCarrierDPSKConfig cfg =
        mcDpskGeometry(f.waveform, f.modulation, f.mc_dpsk_carriers, f.mc_dpsk_samples_per_symbol);
    return mcDpskSymbols(cfg, protocol::mcdpsk_frame::airBitsFor(std::max(1, f.codewords), f.modulation));
}

uint64_t loneFrameSamples(const FrameShape& f) { return anchorSamples(f.waveform) + frameSamples(f); }

uint64_t controlFrameSamples(Waveform w, int codewords, Modulation mc_dpsk_constellation) {
    if (isOfdm(w)) {
        return ofdmFrame(w, control_profile::kOfdm.modulation, control_profile::kOfdm.rate, codewords);
    }
    // v2 control frames are not compact: every codeword's 648 bits, at any constellation.
    const MultiCarrierDPSKConfig cfg = mcDpskGeometry(w, mc_dpsk_constellation, 8, 1024);
    return mcDpskSymbols(cfg, std::max(1, codewords) * kLdpcCodewordBits);
}

uint64_t burstSamples(const BurstShape& b) {
    const size_t frames = std::max<size_t>(1, b.frames);
    if (frames == 1) return loneFrameSamples(b.frame);
    const Waveform w = b.frame.waveform;
    const uint64_t frame = frameSamples(b.frame);
    if (!isOfdm(w)) return anchorSamples(w) + static_cast<uint64_t>(frames) * frame;
    uint64_t total = 0;
    if (b.descriptor) total += (b.chirp ? anchorSamples(w) : 0) + controlFrameSamples(w);
    if (b.full_group_start) total += anchorSamples(w);
    return total + static_cast<uint64_t>(frames) * frame;
}

uint64_t toneAckSamples(uint32_t symbol_ms) {
    return static_cast<uint64_t>(tba::kTotalSymbols) *
           (static_cast<uint64_t>(tba::kSampleRate) * symbol_ms / 1000u);
}

uint64_t longestToneAckSamples() { return toneAckSamples(tba::kStaircaseSymbolMs.back()); }

uint64_t guardSamples(uint32_t ms) { return static_cast<uint64_t>(StationClock::msToSamples(ms)); }

uint64_t emittedSamples(const Keying& k, uint64_t waveform_samples) {
    return guardSamples(k.lead_ms) + waveform_samples + guardSamples(k.tail_ms);
}

uint64_t keyedSamples(const Keying& k, uint64_t waveform_samples) {
    return emittedSamples(k, waveform_samples) + guardSamples(k.vox_hang_ms);
}

}  // namespace ultra::airtime
