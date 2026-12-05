// WaveformFactory - Implementation

#include "waveform_factory.hpp"
#include "mc_dpsk_waveform.hpp"
#include "ofdm_chirp_waveform.hpp"
#include "ultra/logging.hpp"

namespace ultra {

WaveformPtr WaveformFactory::create(protocol::WaveformMode mode) {
    switch (mode) {
        case protocol::WaveformMode::MC_DPSK:
            return std::make_unique<MCDPSKWaveform>();

        case protocol::WaveformMode::OFDM_CHIRP:
            return std::make_unique<OFDMChirpWaveform>();

        case protocol::WaveformMode::OFDM_NARROW:
            return std::make_unique<OFDMChirpWaveform>(
                presets::narrowbandOFDM(), protocol::WaveformMode::OFDM_NARROW);

        case protocol::WaveformMode::AUTO:
            // Default to MC-DPSK for AUTO (most robust for connection)
            return std::make_unique<MCDPSKWaveform>();

        case protocol::WaveformMode::OTFS_EQ:
        case protocol::WaveformMode::OTFS_RAW:
            LOG_MODEM(WARN, "WaveformFactory: OTFS is not part of the production build");
            return nullptr;

        case protocol::WaveformMode::MFSK:
            LOG_MODEM(WARN, "WaveformFactory: MFSK is reserved but not implemented");
            return nullptr;

        default:
            LOG_MODEM(ERROR, "WaveformFactory: Unknown mode %d", static_cast<int>(mode));
            return nullptr;
    }
}

WaveformPtr WaveformFactory::create(protocol::WaveformMode mode, const ModemConfig& config) {
    switch (mode) {
        case protocol::WaveformMode::MC_DPSK: {
            MultiCarrierDPSKConfig mc_cfg;
            mc_cfg.sample_rate = static_cast<float>(config.sample_rate);
            // Other fields use defaults
            return std::make_unique<MCDPSKWaveform>(mc_cfg);
        }

        case protocol::WaveformMode::OFDM_CHIRP:
            return std::make_unique<OFDMChirpWaveform>(config);

        case protocol::WaveformMode::OFDM_NARROW:
            return std::make_unique<OFDMChirpWaveform>(config, protocol::WaveformMode::OFDM_NARROW);

        default:
            return create(mode);
    }
}

WaveformPtr WaveformFactory::createMCDPSK(int num_carriers) {
    return std::make_unique<MCDPSKWaveform>(num_carriers);
}

WaveformPtr WaveformFactory::createMCDPSK(const MultiCarrierDPSKConfig& config) {
    return std::make_unique<MCDPSKWaveform>(config);
}

WaveformPtr WaveformFactory::createNarrowbandMCDPSK() {
    return std::make_unique<MCDPSKWaveform>(mc_dpsk_presets::narrowband());
}

WaveformPtr WaveformFactory::createNarrowbandMCDPSK(const MultiCarrierDPSKConfig& session) {
    // Take the session's constellation, not the preset's (DQPSK): the handshake rides DBPSK
    // (streaming_control_profile::profileForMCDPSK), and a preset-only waveform demodulates
    // every narrowband CONNECT with the wrong constellation (BUG-NARROW-MCDPSK-CONNECT).
    MultiCarrierDPSKConfig cfg = mc_dpsk_presets::narrowband();
    cfg.bits_per_symbol = session.bits_per_symbol;
    cfg.track_clock_offset = session.track_clock_offset;
    cfg.tx_cfo_hz = session.tx_cfo_hz;
    return std::make_unique<MCDPSKWaveform>(cfg);
}

} // namespace ultra
