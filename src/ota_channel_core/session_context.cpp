#include "ota_channel_core/session_context.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace ultra::ota_channel_core {

namespace {

std::string streamNameForSession(std::string_view session_id,
                                 std::string_view stream_name) {
    std::string name;
    name.reserve(session_id.size() + stream_name.size() + 1);
    name.append(session_id);
    name.push_back(':');
    name.append(stream_name);
    return name;
}

size_t samplesForMs(uint32_t sample_rate, uint32_t ms) {
    return std::max<size_t>(1, static_cast<size_t>(
        (static_cast<uint64_t>(sample_rate) * ms) / 1000u));
}

void e2eDebugLine(const std::string& line) {
    const char* path = std::getenv("ULTRA_E2E_DEBUG_LOG");
    if (path == nullptr || *path == '\0') {
        return;
    }
    static std::mutex mutex;
    std::lock_guard<std::mutex> lock(mutex);
    static std::string open_path;
    static std::ofstream out;
    if (!out.is_open() || open_path != path) {
        out.close();
        open_path = path;
        out.open(open_path, std::ios::app);
    }
    if (!out) {
        return;
    }
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const auto epoch_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
    out << "epoch_ms=" << epoch_ms << ' ' << line << '\n';
}

float rms(std::span<const float> samples) {
    if (samples.empty()) {
        return 0.0f;
    }
    double sum = 0.0;
    for (float sample : samples) {
        sum += static_cast<double>(sample) * static_cast<double>(sample);
    }
    return static_cast<float>(std::sqrt(sum / static_cast<double>(samples.size())));
}

bool allZero(std::span<const float> samples) {
    return std::all_of(samples.begin(), samples.end(), [](float sample) {
        return sample == 0.0f;
    });
}

}  // namespace

SessionContext::SessionContext(SessionConfig config)
    : config_(std::move(config)),
      rng_root_(config_.seed),
      tick_samples_(samplesForMs(config_.sample_rate, kSessionTickIntervalMs)),
      max_tx_queue_samples_(samplesForMs(config_.sample_rate, kMaxTxQueuedAudioMs)),
      max_rx_queue_samples_(samplesForMs(config_.sample_rate, kMaxRxQueuedAudioMs)) {
    if (config_.session_id.empty()) {
        throw std::invalid_argument("session_id is required");
    }
    if (config_.display_name.empty()) {
        config_.display_name = config_.session_id;
    }
    appendEventLocked("session_created", {}, 0);
}

bool SessionContext::registerStation(std::string station_id) {
    if (station_id.empty() || station_id == kInjectedAudioStationId) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (stations_.size() >= config_.station_cap) {
        return false;
    }

    auto [_, inserted] = stations_.insert(station_id);
    if (!inserted) {
        return false;
    }
    const std::string station_key = station_id;
    audio_queues_.try_emplace(station_key);
    rx_channels_[station_key] = createReceiverChainLocked(station_key);
    appendEventLocked("station_registered", std::move(station_id), 0);
    return true;
}

bool SessionContext::registerListener(std::string station_id) {
    const std::string id = station_id;
    if (!registerStation(std::move(station_id))) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    listen_only_.insert(id);
    return true;
}

bool SessionContext::isListenOnly(std::string_view station_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return listen_only_.count(std::string(station_id)) != 0;
}

bool SessionContext::leaveStation(std::string_view station_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = stations_.find(std::string(station_id));
    if (it == stations_.end()) {
        return false;
    }
    stations_.erase(it);
    listen_only_.erase(std::string(station_id));
    audio_queues_.erase(std::string(station_id));
    rx_channels_.erase(std::string(station_id));
    for (auto& [receiver, chain] : rx_channels_) {
        (void)receiver;
        chain.paths.erase(std::string(station_id));  // its signal-only paths fall silent with it
    }
    own_tx_last_end_.erase(std::string(station_id));
    vox_keyed_until_.erase(std::string(station_id));
    vox_attack_end_.erase(std::string(station_id));
    vox_key_intervals_.erase(std::string(station_id));
    appendEventLocked("station_left", std::string(station_id), 0);
    return true;
}

bool SessionContext::hasStation(std::string_view station_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stations_.find(std::string(station_id)) != stations_.end();
}

ChannelConfig SessionContext::currentChannelConfig() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_.channelConfig();
}

void SessionContext::setChannel(ChannelConfig config) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_.default_channel_model = config.type;
    config_.default_snr_db = config.snr_db;
    config_.seed = config.seed;
    config_.sample_rate = config.sample_rate;
    config_.real_hf_loop_noise = std::move(config.real_hf_loop_noise);
    config_.snr_profile = std::move(config.snr_profile);  // a new channel replaces the profile too
    tick_samples_ = samplesForMs(config_.sample_rate, kSessionTickIntervalMs);
    max_tx_queue_samples_ = samplesForMs(config_.sample_rate, kMaxTxQueuedAudioMs);
    max_rx_queue_samples_ = samplesForMs(config_.sample_rate, kMaxRxQueuedAudioMs);
    rng_root_ = RngRoot(config_.seed);
    channel_epoch_set_ = false;
    channel_epoch_sample_ = 0;
    if (stations_.empty()) {
        session_clock_samples_ = 0;
        mixer_.clear();
        audio_queues_.clear();
        rx_channels_.clear();
    } else {
        rx_channels_.clear();
        for (const auto& station_id : stations_) {
            rx_channels_[station_id] = createReceiverChainLocked(station_id);
        }
    }
    appendEventLocked("channel_set", {}, 0);
}

void SessionContext::applyVoxKeyingLocked(const std::string& station_id, uint64_t start_sample,
                                          std::vector<float>& tx) {
    const auto samples_for = [&](float ms) {
        return static_cast<uint64_t>(std::max(0.0f, ms) * static_cast<float>(config_.sample_rate) /
                                     1000.0f);
    };
    const uint64_t attack = samples_for(config_.vox_attack_ms);
    const uint64_t hang = samples_for(config_.vox_hang_ms);
    uint64_t& keyed_until = vox_keyed_until_[station_id];
    uint64_t& attack_end = vox_attack_end_[station_id];
    auto& intervals = vox_key_intervals_[station_id];
    for (size_t i = 0; i < tx.size(); ++i) {
        const uint64_t abs = start_sample + i;
        if (tx[i] != 0.0f) {
            if (abs >= keyed_until) {  // a new key-up from silence
                attack_end = abs + attack;
                intervals.emplace_back(attack_end, attack_end);
            }
            keyed_until = abs + 1 + hang;
            intervals.back().second = std::max(intervals.back().first, keyed_until);
        }
        if (abs < attack_end) tx[i] = 0.0f;  // not on the air yet
    }
    // Keep a bounded history: intervals that ended well before this audio cannot matter again.
    const uint64_t horizon = start_sample > 10 * 48000 ? start_sample - 10 * 48000 : 0;
    while (intervals.size() > 1 && intervals.front().second < horizon) {
        intervals.erase(intervals.begin());
    }
}

void SessionContext::blankWhileKeyedLocked(const std::string& station_id, uint64_t start_sample,
                                           std::vector<float>& rx) {
    const auto samples_for = [&](float ms) {
        return static_cast<uint64_t>(std::max(0.0f, ms) * static_cast<float>(config_.sample_rate) /
                                     1000.0f);
    };
    // PTT: the modem keys ptt_lead_ms ahead of its audio and drops ptt_tail_ms after it. VOX: the
    // transmitter keys on the (already attack-muted) audio itself and holds for the VOX delay.
    if (config_.voxKeying()) {
        // VOX: deaf while the VOX holds the transmitter keyed, then tr_recovery_ms more.
        const uint64_t recovery = samples_for(config_.tr_recovery_ms);
        const auto& intervals = vox_key_intervals_[station_id];
        for (size_t i = 0; i < rx.size(); ++i) {
            const uint64_t abs = start_sample + i;
            for (const auto& [from, until] : intervals) {
                if (abs >= from && abs < until + recovery) {
                    rx[i] = 0.0f;
                    break;
                }
            }
        }
        return;
    }
    const uint64_t lead = samples_for(config_.ptt_lead_ms);
    const uint64_t hang = samples_for(config_.ptt_tail_ms + config_.tr_recovery_ms);
    const size_t n = rx.size();
    // The station's own transmission over this tick plus the lead ahead (already-scheduled audio
    // is in the mixer; past ticks are not, hence own_tx_last_end_ for the hang).
    std::vector<float> own;
    mixer_.mixForStation(station_id, start_sample, n + static_cast<size_t>(lead), own);
    std::vector<uint32_t> nonzero(own.size() + 1, 0);
    for (size_t k = 0; k < own.size(); ++k) {
        nonzero[k + 1] = nonzero[k] + (own[k] != 0.0f ? 1u : 0u);
    }
    uint64_t& last_end = own_tx_last_end_[station_id];
    for (size_t i = 0; i < n; ++i) {
        const uint64_t abs = start_sample + i;
        // Keyed (or recovering) when a non-zero transmitted sample lies in [abs - hang, abs + lead].
        const size_t lo = (i > hang) ? i - static_cast<size_t>(hang) : 0;
        const size_t hi = std::min(own.size(), i + static_cast<size_t>(lead) + 1);
        const bool keyed_here = nonzero[hi] > nonzero[lo];
        const bool hanging = last_end > 0 && abs < last_end + hang;
        if (keyed_here || hanging) {
            rx[i] = 0.0f;
        }
    }
    for (size_t i = n; i-- > 0;) {
        if (own[i] != 0.0f) {
            last_end = std::max(last_end, start_sample + i + 1);
            break;
        }
    }
}

SessionContext::ReceiverChain SessionContext::createReceiverChainLocked(
    std::string_view receiver_id) const {
    ReceiverChain chain;
    chain.noise_path_config =
        config_.pathConfig(config_.noisePathSourceFor(receiver_id), receiver_id);
    chain.noise_path = createPathChannelModel(
        chain.noise_path_config, rng_root_,
        streamNameForSession(config_.session_id,
                             std::string("channel:rx:").append(receiver_id)));
    chain.receiver = createReceiverChannelModel(chain.noise_path_config);
    return chain;
}

SessionContext::ReceiverChain& SessionContext::receiverChainLocked(std::string_view receiver_id) {
    auto it = rx_channels_.find(std::string(receiver_id));
    if (it == rx_channels_.end()) {
        it = rx_channels_.emplace(std::string(receiver_id), createReceiverChainLocked(receiver_id))
                 .first;
    }
    return it->second;
}

void SessionContext::renderReceiveLocked(const std::string& receiver_id, uint64_t start_sample,
                                         size_t count, std::vector<float>& rx) {
    ReceiverChain& chain = receiverChainLocked(receiver_id);
    const uint64_t channel_index = channelSampleIndexLocked(start_sample);

    // Each sender's audio over the block, kept apart: every sender reaches this receiver on its
    // own path.
    std::map<std::string, std::vector<float>> heard;
    for (const auto& sender : mixer_.sendersOverlapping(start_sample, count)) {
        if (sender == receiver_id) continue;
        std::vector<float> audio;
        mixer_.mixForStation(sender, start_sample, count, audio);
        heard.emplace(sender, std::move(audio));
    }
    // A sender's path is made the first time it transmits: the noise path takes the first sender
    // whose offsets match it, every other sender gets a signal-only path of its own (its own
    // fading realisation, from its own stream).
    const auto same_offsets = [](const ChannelConfig& a, const ChannelConfig& b) {
        if (a.cfo_hz != b.cfo_hz || a.clock_ppm != b.clock_ppm ||
            a.cfo_profile.size() != b.cfo_profile.size()) {
            return false;
        }
        for (size_t i = 0; i < a.cfo_profile.size(); ++i) {
            if (a.cfo_profile[i].t_s != b.cfo_profile[i].t_s ||
                a.cfo_profile[i].hz != b.cfo_profile[i].hz) {
                return false;
            }
        }
        return true;
    };
    for (const auto& [sender, audio] : heard) {
        if (sender == chain.noise_path_source || chain.paths.count(sender) != 0 ||
            allZero(audio)) {
            continue;
        }
        ChannelConfig path = config_.pathConfig(sender, receiver_id);
        if (chain.noise_path_source.empty() && same_offsets(path, chain.noise_path_config)) {
            chain.noise_path_source = sender;
            continue;
        }
        path.noise = false;
        chain.paths.emplace(
            sender, createPathChannelModel(
                        path, rng_root_,
                        streamNameForSession(config_.session_id,
                                             std::string("channel:path:")
                                                 .append(sender)
                                                 .append(">")
                                                 .append(receiver_id))));
    }

    std::vector<float> antenna;
    const auto on_noise_path = heard.find(chain.noise_path_source);
    if (!chain.noise_path_source.empty() && on_noise_path != heard.end()) {
        chain.noise_path->process(on_noise_path->second, channel_index, antenna);
    } else {
        chain.noise_path->process(std::vector<float>(count, 0.0f), channel_index, antenna);
    }
    std::vector<float> path_out;
    for (auto& [sender, model] : chain.paths) {
        const auto it = heard.find(sender);
        if (it != heard.end()) {
            model->process(it->second, channel_index, path_out);
        } else {
            model->process(std::vector<float>(count, 0.0f), channel_index, path_out);
        }
        for (size_t i = 0; i < antenna.size() && i < path_out.size(); ++i) {
            antenna[i] += path_out[i];
        }
    }
    if (chain.receiver) {
        chain.receiver->process(antenna, channel_index, rx);
    } else {
        rx = std::move(antenna);
    }
}

void SessionContext::maybeSetChannelEpochLocked(uint64_t start_sample,
                                                std::span<const float> samples) {
    if (channel_epoch_set_ || samples.empty() || allZero(samples)) {
        return;
    }
    channel_epoch_set_ = true;
    channel_epoch_sample_ = start_sample;
    std::ostringstream oss;
    oss << "session_channel_epoch session=" << config_.session_id
        << " start=" << channel_epoch_sample_
        << " rms=" << rms(samples);
    e2eDebugLine(oss.str());
}

uint64_t SessionContext::channelSampleIndexLocked(uint64_t session_sample) const {
    if (!channel_epoch_set_ || session_sample < channel_epoch_sample_) {
        return session_sample;
    }
    return session_sample - channel_epoch_sample_;
}

size_t SessionContext::stationCount() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stations_.size();
}

std::vector<std::string> SessionContext::listStations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {stations_.begin(), stations_.end()};
}

bool SessionContext::submitTransmit(std::string_view station_id,
                                    uint64_t start_sample,
                                    std::span<const float> samples) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stations_.find(std::string(station_id)) == stations_.end() ||
        listen_only_.count(std::string(station_id)) != 0) {
        return false;
    }
    if (config_.voxKeying()) {
        // Scheduled audio arrives in stream order per station, so the VOX state carries across
        // submissions the same way it does across queued ticks.
        std::vector<float> keyed(samples.begin(), samples.end());
        applyVoxKeyingLocked(std::string(station_id), start_sample, keyed);
        maybeSetChannelEpochLocked(start_sample, keyed);
        mixer_.submit(std::string(station_id), start_sample, keyed);
    } else {
        maybeSetChannelEpochLocked(start_sample, samples);
        mixer_.submit(std::string(station_id), start_sample, samples);
    }
    if (capture_.enabled) {
        capture_.tx_samples += samples.size();
    }
    appendEventLocked("tx", std::string(station_id), start_sample);
    return true;
}

bool SessionContext::injectAudio(uint64_t start_sample,
                                 std::span<const float> samples) {
    if (samples.empty()) {
        return false;
    }
    if (start_sample > std::numeric_limits<uint64_t>::max() -
                           static_cast<uint64_t>(samples.size())) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    maybeSetChannelEpochLocked(start_sample, samples);
    mixer_.submit(std::string(kInjectedAudioStationId), start_sample, samples);
    appendEventLocked("audio_injected", std::string(kInjectedAudioStationId), start_sample);
    return true;
}

bool SessionContext::receiveForStation(std::string_view station_id,
                                       uint64_t start_sample,
                                       size_t count,
                                       std::vector<float>& output) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stations_.find(std::string(station_id)) == stations_.end()) {
        output.clear();
        return false;
    }

    renderReceiveLocked(std::string(station_id), start_sample, count, output);
    if (capture_.enabled) {
        capture_.rx_samples += output.size();
    }
    appendEventLocked("rx", std::string(station_id), start_sample);
    return true;
}

std::vector<float> SessionContext::receiveForStation(std::string_view station_id,
                                                     uint64_t start_sample,
                                                     size_t count) {
    std::vector<float> output;
    receiveForStation(station_id, start_sample, count, output);
    return output;
}

void SessionContext::discardBefore(uint64_t sample_index) {
    std::lock_guard<std::mutex> lock(mutex_);
    mixer_.discardBefore(sample_index);
    appendEventLocked("discard_before", {}, sample_index);
}

size_t SessionContext::pendingAudioBlocks() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return mixer_.pendingBlocks();
}

bool SessionContext::enqueueTransmit(std::string_view station_id,
                                     std::span<const float> samples) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = audio_queues_.find(std::string(station_id));
    if (it == audio_queues_.end() || listen_only_.count(std::string(station_id)) != 0) {
        return false;
    }
    if (samples.empty()) {
        return true;
    }
    auto& queues = it->second;
    queues.tx_inbox.insert(queues.tx_inbox.end(), samples.begin(), samples.end());
    {
        std::ostringstream oss;
        oss << "session_tx_inbox station=" << station_id
            << " session=" << config_.session_id
            << " clock=" << session_clock_samples_
            << " samples=" << samples.size()
            << " rms=" << rms(samples)
            << " queued_after=" << queues.tx_inbox.size();
        e2eDebugLine(oss.str());
    }
    trimTxQueueLocked(queues);
    appendEventLocked("tx_enqueued", std::string(station_id), session_clock_samples_);
    return true;
}

SessionClockTick SessionContext::advanceSessionClock() {
    std::lock_guard<std::mutex> lock(mutex_);

    SessionClockTick tick;
    tick.start_sample = session_clock_samples_;
    tick.sample_count = tick_samples_;
    if (tick_samples_ == 0 || stations_.empty()) {
        return tick;
    }

    for (const auto& station_id : stations_) {
        auto& queues = audio_queues_[station_id];
        auto& queue = queues.tx_inbox;
        std::vector<float> samples(tick_samples_, 0.0f);
        const size_t available = std::min(tick_samples_, queue.size());
        for (size_t i = 0; i < available; ++i) {
            samples[i] = queue.front();
            queue.pop_front();
        }
        if (available > 0) {
            if (config_.voxKeying()) applyVoxKeyingLocked(station_id, tick.start_sample, samples);
            maybeSetChannelEpochLocked(tick.start_sample, samples);
            if (capture_.enabled) {
                capture_.tx_samples += samples.size();
            }
            mixer_.submit(station_id, tick.start_sample, samples);
        }
    }

    for (const auto& station_id : stations_) {
        std::vector<float> own_tx;
        if (mixer_.mixForStation(station_id, tick.start_sample, tick_samples_, own_tx)) {
            const bool all_zero = std::all_of(own_tx.begin(), own_tx.end(), [](float sample) {
                return sample == 0.0f;
            });
            if (!all_zero) {
                tick.tx_blocks.push_back({
                    .station_id = station_id,
                    .start_sample = tick.start_sample,
                    .samples = std::move(own_tx),
                });
            }
        }
    }

    for (const auto& receiver_id : stations_) {
        std::vector<float> rx;
        renderReceiveLocked(receiver_id, tick.start_sample, tick_samples_, rx);
        if (config_.half_duplex_radios) {
            // A keyed transceiver hears nothing (the medium still carries the peer, and the
            // channel model keeps running so its state stays continuous).
            blankWhileKeyedLocked(receiver_id, tick.start_sample, rx);
        }
        auto& outbox = audio_queues_[receiver_id].rx_outbox;
        outbox.push_back({
            .start_sample = tick.start_sample,
            .samples = rx,
        });
        const float rx_rms = rms(rx);
        if (receiver_id == "BRAVO" || rx_rms > 0.001f) {
            std::ostringstream oss;
            oss << "session_outbox_enqueue receiver=" << receiver_id
                << " session=" << config_.session_id
                << " start=" << tick.start_sample
                << " samples=" << rx.size()
                << " rms=" << rx_rms
                << " outbox_blocks_before_trim=" << outbox.size();
            e2eDebugLine(oss.str());
        }
        trimOutboxLocked(outbox);
        tick.rx_blocks.push_back({
            .station_id = receiver_id,
            .start_sample = tick.start_sample,
            .samples = std::move(rx),
        });
        if (capture_.enabled) {
            capture_.rx_samples += tick_samples_;
        }
    }

    session_clock_samples_ += tick_samples_;
    mixer_.discardBefore(session_clock_samples_);
    return tick;
}

std::vector<SessionAudioBlock> SessionContext::drainReceiveOutbox() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<SessionAudioBlock> out;
    for (auto& [station_id, queues] : audio_queues_) {
        while (!queues.rx_outbox.empty()) {
            auto block = std::move(queues.rx_outbox.front());
            queues.rx_outbox.pop_front();
            out.push_back({
                .station_id = station_id,
                .start_sample = block.start_sample,
                .samples = std::move(block.samples),
            });
        }
    }
    return out;
}

uint64_t SessionContext::sessionClockSamples() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return session_clock_samples_;
}

size_t SessionContext::pendingTransmitSamples(std::string_view station_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = audio_queues_.find(std::string(station_id));
    return it == audio_queues_.end() ? 0 : it->second.tx_inbox.size();
}

RngStream SessionContext::rngStream(std::string_view name, uint64_t index) const {
    return rng_root_.stream(streamNameForSession(config_.session_id, name), index);
}

uint32_t SessionContext::rngChildSeed(std::string_view name, uint64_t index) const {
    return rng_root_.childSeed(streamNameForSession(config_.session_id, name), index);
}

void SessionContext::setCaptureEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    capture_.enabled = enabled;
    appendEventLocked(enabled ? "capture_enabled" : "capture_disabled", {}, 0);
}

CaptureState SessionContext::captureState() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return capture_;
}

void SessionContext::appendEvent(std::string type,
                                 std::string station_id,
                                 uint64_t sample_index) {
    std::lock_guard<std::mutex> lock(mutex_);
    appendEventLocked(std::move(type), std::move(station_id), sample_index);
}

std::vector<SessionEvent> SessionContext::eventLog() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return events_;
}

void SessionContext::trimTxQueueLocked(StationAudioQueues& queues) const {
    while (queues.tx_inbox.size() > max_tx_queue_samples_) {
        queues.tx_inbox.pop_front();
    }
}

void SessionContext::trimOutboxLocked(std::deque<QueuedAudioBlock>& queue) const {
    size_t total = 0;
    for (const auto& block : queue) {
        total += block.samples.size();
    }
    while (total > max_rx_queue_samples_ && !queue.empty()) {
        total -= queue.front().samples.size();
        queue.pop_front();
    }
}

void SessionContext::appendEventLocked(std::string type,
                                       std::string station_id,
                                       uint64_t sample_index) {
    events_.push_back({
        .sequence = next_event_sequence_++,
        .sample_index = sample_index,
        .type = std::move(type),
        .station_id = std::move(station_id),
    });
}

}  // namespace ultra::ota_channel_core
