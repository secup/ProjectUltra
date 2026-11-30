#pragma once

#include "ota_channel_core/mixer.hpp"
#include "ota_channel_core/models.hpp"
#include "ota_channel_core/rng.hpp"
#include "ota_channel_core/session_config.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace ultra::ota_channel_core {

inline constexpr std::string_view kInjectedAudioStationId = "__inject__";
inline constexpr uint32_t kSessionTickIntervalMs = 10;
inline constexpr uint32_t kMaxTxQueuedAudioMs = 20'000;
inline constexpr uint32_t kMaxRxQueuedAudioMs = 200;

struct SessionEvent {
    uint64_t sequence = 0;
    uint64_t sample_index = 0;
    std::string type;
    std::string station_id;
};

struct CaptureState {
    bool enabled = false;
    uint64_t tx_samples = 0;
    uint64_t rx_samples = 0;
};

struct SessionAudioBlock {
    std::string station_id;
    uint64_t start_sample = 0;
    std::vector<float> samples;
};

struct SessionClockTick {
    uint64_t start_sample = 0;
    size_t sample_count = 0;
    std::vector<SessionAudioBlock> tx_blocks;
    std::vector<SessionAudioBlock> rx_blocks;
};

class SessionContext {
public:
    explicit SessionContext(SessionConfig config);

    const SessionConfig& config() const { return config_; }
    const std::string& id() const { return config_.session_id; }
    ChannelType channelType() const { return config_.default_channel_model; }
    float snrDb() const { return config_.default_snr_db; }
    uint64_t seed() const { return config_.seed; }
    ChannelConfig currentChannelConfig() const;
    void setChannel(ChannelConfig config);

    bool registerStation(std::string station_id);
    bool leaveStation(std::string_view station_id);
    bool hasStation(std::string_view station_id) const;
    size_t stationCount() const;
    std::vector<std::string> listStations() const;

    bool submitTransmit(std::string_view station_id,
                        uint64_t start_sample,
                        std::span<const float> samples);
    bool injectAudio(uint64_t start_sample,
                     std::span<const float> samples);
    bool receiveForStation(std::string_view station_id,
                           uint64_t start_sample,
                           size_t count,
                           std::vector<float>& output);
    std::vector<float> receiveForStation(std::string_view station_id,
                                         uint64_t start_sample,
                                         size_t count);
    void discardBefore(uint64_t sample_index);
    size_t pendingAudioBlocks() const;

    bool enqueueTransmit(std::string_view station_id,
                         std::span<const float> samples);
    SessionClockTick advanceSessionClock();
    std::vector<SessionAudioBlock> drainReceiveOutbox();
    uint64_t sessionClockSamples() const;
    size_t sessionTickSamples() const { return tick_samples_; }
    size_t maxQueuedSamples() const { return max_tx_queue_samples_; }
    size_t pendingTransmitSamples(std::string_view station_id) const;

    RngStream rngStream(std::string_view name, uint64_t index = 0) const;
    uint32_t rngChildSeed(std::string_view name, uint64_t index = 0) const;

    void setCaptureEnabled(bool enabled);
    CaptureState captureState() const;

    void appendEvent(std::string type,
                     std::string station_id = {},
                     uint64_t sample_index = 0);
    std::vector<SessionEvent> eventLog() const;

private:
    struct QueuedAudioBlock {
        uint64_t start_sample = 0;
        std::vector<float> samples;
    };

    struct StationAudioQueues {
        std::deque<float> tx_inbox;
        std::deque<QueuedAudioBlock> rx_outbox;
    };

    std::unique_ptr<IChannelModel> createRxChannelLocked(std::string_view receiver_id) const;
    IChannelModel* rxChannelForLocked(std::string_view receiver_id);
    void maybeSetChannelEpochLocked(uint64_t start_sample, std::span<const float> samples);
    uint64_t channelSampleIndexLocked(uint64_t session_sample) const;
    void trimTxQueueLocked(StationAudioQueues& queues) const;
    void trimOutboxLocked(std::deque<QueuedAudioBlock>& queue) const;
    void appendEventLocked(std::string type,
                           std::string station_id,
                           uint64_t sample_index);

    SessionConfig config_;
    RngRoot rng_root_;
    std::map<std::string, std::unique_ptr<IChannelModel>> rx_channels_;
    SampleIndexedMixer mixer_;
    std::set<std::string> stations_;
    std::map<std::string, StationAudioQueues> audio_queues_;
    // Half-duplex radios: the session sample just past each station's last non-zero transmitted
    // sample (its PTT hang and T/R recovery run from there; the mixer forgets past blocks).
    std::map<std::string, uint64_t> own_tx_last_end_;
    // VOX keying: per station, the sample the transmitter stays keyed until (last audio + hang)
    // and the end of the current key-up delay (audio before it never reaches the air).
    std::map<std::string, uint64_t> vox_keyed_until_;
    std::map<std::string, uint64_t> vox_attack_end_;
    // Each VOX key-up as [keyed from, keyed until): the transmitter is keyed (its receiver deaf)
    // even where nothing it sends reaches the air, e.g. a burst shorter than the attack.
    std::map<std::string, std::vector<std::pair<uint64_t, uint64_t>>> vox_key_intervals_;
    void applyVoxKeyingLocked(const std::string& station_id, uint64_t start_sample,
                              std::vector<float>& tx);
    void blankWhileKeyedLocked(const std::string& station_id, uint64_t start_sample,
                               std::vector<float>& rx);
    CaptureState capture_;
    std::vector<SessionEvent> events_;
    uint64_t session_clock_samples_ = 0;
    bool channel_epoch_set_ = false;
    uint64_t channel_epoch_sample_ = 0;
    size_t tick_samples_ = 0;
    size_t max_tx_queue_samples_ = 0;
    size_t max_rx_queue_samples_ = 0;
    uint64_t next_event_sequence_ = 0;
    mutable std::mutex mutex_;
};

}  // namespace ultra::ota_channel_core
