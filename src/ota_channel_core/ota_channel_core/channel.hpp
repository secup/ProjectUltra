#pragma once

#include "ota_channel_core/mixer.hpp"
#include "ota_channel_core/models.hpp"
#include "ota_channel_core/rng.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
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
    float getTxCFO() const { return tx_cfo_hz_; }

    void configure(float snr_db, ChannelType channel_type = ChannelType::AWGN);
    ChannelType channelType() const { return channel_type_; }
    float snrDb() const { return snr_db_; }

    void setTxBurstNormalizationEnabled(bool enabled) {
        tx_burst_normalization_enabled_ = enabled;
    }
    bool txBurstNormalizationEnabled() const {
        return tx_burst_normalization_enabled_;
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
    std::queue<float> buffer_b_rx_;
};

}  // namespace ultra::ota_channel_core
