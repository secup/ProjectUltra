#pragma once

#include "ota_channel_core/models.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <queue>
#include <random>
#include <vector>

namespace ultra::ota_channel_core {

class SimulatedChannel {
public:
    SimulatedChannel();

    void setSeed(uint64_t seed);
    uint64_t seed() const { return seed_; }
    void setTxCFO(float cfo_hz);

    void configure(float snr_db, ChannelType channel_type = ChannelType::AWGN);
    ChannelType channelType() const { return channel_type_; }
    float snrDb() const { return snr_db_; }

    // On by default: each transmitFromA() burst is scaled to the modem reference in-band RMS (0.3048),
    // the OLD average-level TX model (--tx-model sim). A caller that keys its bursts at a fixed PEAK,
    // as a radio and --tx-model hardware do (radio::normalizeTxBurstForHardware), must turn it off, or
    // the burst's PAPR is normalized away: a clip's power gain, a louder chirp, a constant-envelope
    // waveform's PEP advantage all vanish from the measurement (BUG-TOOLS-PEAK-MODEL-UNDONE).
    void setTxBurstNormalizationEnabled(bool enabled) {
        tx_burst_normalization_enabled_ = enabled;
    }

    void transmitFromA(const std::vector<float>& samples);
    std::vector<float> receiveForB(size_t count);

private:
    void rebuildModels();
    std::vector<float> normalizeTxBurst(std::span<const float> samples,
                                        const char* direction) const;
    std::vector<float> applyChannel(std::span<const float> samples,
                                    IChannelModel& model);
    void addReceiveNoise(std::vector<float>& samples, bool for_a);
    std::vector<float> applyTxCFO(std::span<const float> samples, float& phase_acc);

    uint64_t seed_ = 42;
    float snr_db_ = 20.0f;
    ChannelType channel_type_ = ChannelType::PASSTHROUGH;
    float noise_stddev_ = 0.0f;
    float tx_cfo_hz_ = 0.0f;
    bool tx_burst_normalization_enabled_ = true;
    float cfo_phase_a_to_b_ = 0.0f;

    std::mt19937 awgn_rng_{42};
    std::normal_distribution<float> noise_dist_{0.0f, 1.0f};
    std::mutex rng_mutex_;
    // Diagnostic accessor (declared public below via friend-free
    // getter); kept adjacent to the member it exposes.
public:
    const IChannelModel* modelAToBForDiagnostics() const { return channel_a_to_b_.get(); }

private:
    std::unique_ptr<IChannelModel> channel_a_to_b_;

    std::mutex mutex_b_rx_;
    // A's transmitted air signal (after its level and dial offset) not yet heard by B: the channel
    // runs on it as B receives, silence included (BUG-SIMCHANNEL-FADED-TAIL-HELD).
    std::queue<float> air_a_to_b_;
};

}  // namespace ultra::ota_channel_core
