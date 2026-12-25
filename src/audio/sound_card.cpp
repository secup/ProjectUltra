#include "audio/sound_card.hpp"

#include <algorithm>
#include <span>
#include <utility>

#include "base/units.hpp"
#include "miniaudio.h"

namespace ultra::audio {

namespace {

struct Listed {
    std::vector<ma_device_info> capture;
    std::vector<ma_device_info> playback;
    // The backend's own answer, kept by value whether listed or not.
    std::optional<ma_device_id> capture_default;
    std::optional<ma_device_id> playback_default;
};

// Each direction's default as the backend resolves it at open (a null id), when it names one: the
// enumerator's flags can be wrong (CoreAudio leaves a duplex output default flagged as a default
// input too). ALSA names none, and its query opens and probes a PCM: never asked there.
std::optional<ma_device_id> resolvedDefault(ma_context& context, ma_device_type type) {
    if (context.backend == ma_backend_alsa) return std::nullopt;
    ma_device_info info{};
    if (ma_context_get_device_info(&context, type, nullptr, &info) != MA_SUCCESS)
        return std::nullopt;
    const ma_device_id none{};
    // Both zeroed before they were filled (miniaudio zeroes the info it returns), so equal bytes
    // mean no id: miniaudio's own comparison.
    if (ma_device_id_equal(&info.id, &none) != MA_FALSE) return std::nullopt;
    return info.id;
}

// The default's place in `infos` (soleDefault).
std::optional<std::size_t> defaultIn(ma_backend backend, const std::vector<ma_device_info>& infos,
                                     const std::optional<ma_device_id>& resolved) {
    std::vector<bool> flagged(infos.size());
    ResolvedDefault answer{.named = resolved.has_value(),
                           .at = std::nullopt,
                           .flags_trusted = backend != ma_backend_coreaudio};
    for (std::size_t i = 0; i < infos.size(); ++i) {
        flagged[i] = infos[i].isDefault != 0;
        if (resolved && ma_device_id_equal(&infos[i].id, &*resolved)) answer.at = i;
    }
    return soleDefault(flagged, answer);
}

// Which directions to ask the backend for its default: those the operator did not name.
struct Ask {
    bool capture = true;
    bool playback = true;
};

// The context's devices, the default first in each direction, flagged alone.
bool listOn(ma_context& context, Listed& listed, std::string& error, Ask ask = {}) {
    ma_device_info* playback = nullptr;
    ma_device_info* capture = nullptr;
    ma_uint32 playbacks = 0;
    ma_uint32 captures = 0;
    if (ma_context_get_devices(&context, &playback, &playbacks, &capture, &captures) !=
        MA_SUCCESS) {
        error = "cannot list the sound devices";
        return false;
    }
    const auto sorted = [backend = context.backend](ma_device_info* first, ma_uint32 count,
                                                    const std::optional<ma_device_id>& resolved) {
        std::vector<ma_device_info> infos(first, first + count);
        const std::optional<std::size_t> at = defaultIn(backend, infos, resolved);
        for (std::size_t i = 0; i < infos.size(); ++i)
            infos[i].isDefault = at == i ? MA_TRUE : MA_FALSE;
        std::stable_partition(infos.begin(), infos.end(),
                              [](const ma_device_info& info) { return info.isDefault != 0; });
        return infos;
    };
    // Copied before the questions: another enumeration would invalidate miniaudio's lists.
    listed.capture_default =
        ask.capture ? resolvedDefault(context, ma_device_type_capture) : std::nullopt;
    listed.playback_default =
        ask.playback ? resolvedDefault(context, ma_device_type_playback) : std::nullopt;
    listed.capture = sorted(capture, captures, listed.capture_default);
    listed.playback = sorted(playback, playbacks, listed.playback_default);
    return true;
}

std::vector<std::string> namesOf(const std::vector<ma_device_info>& infos) {
    std::vector<std::string> names;
    names.reserve(infos.size());
    for (const ma_device_info& info : infos)
        names.emplace_back(static_cast<const char*>(info.name));
    return names;
}

// The id a direction opens with: the operator's device, else the backend's default by its id
// (listed or not: the backends find a device by id at open), else the lone flagged one where the
// flags are trusted (listOn keeps only those; ALSA's "default" PCM), else no id where the backend
// then pins its choice at open (WASAPI, routing off; ALSA) - refused where a null id follows the
// system default afterwards (CoreAudio tracks the whole duplex device if either id is null;
// PulseAudio moves an unpinned stream). `id` stays empty for the no-id open.
struct Direction {
    const std::vector<ma_device_info>* infos;
    const std::optional<ma_device_id>* resolved;
    const std::string* named;
    const char* name;
};
bool idOf(ma_backend backend, const Direction& direction, std::optional<ma_device_id>& id,
          std::string& error) {
    const std::vector<ma_device_info>& infos = *direction.infos;
    const std::optional<ma_device_id>& resolved = *direction.resolved;
    const std::string& named = *direction.named;
    if (!named.empty()) {
        const auto at = cardDeviceNamed(namesOf(infos), named, error);
        if (!at) return false;
        id = infos[*at].id;
        return true;
    }
    const bool lone_flag = !infos.empty() && infos.front().isDefault != 0;
    const bool follows = backend == ma_backend_coreaudio || backend == ma_backend_pulseaudio;
    switch (defaultOpen(resolved.has_value(), lone_flag, follows)) {
        case DefaultOpen::ById:
            id = resolved ? *resolved : infos.front().id;
            return true;
        case DefaultOpen::BackendDefault:
            return true;
        case DefaultOpen::Refused:
            break;
    }
    error = std::string("the system's default ") + direction.name +
            " device cannot be told: name it (--list shows the names)";
    return false;
}

}  // namespace

struct SoundCard::Impl {
    Impl(CardCallback& station, std::size_t period)
        : periods(station, period), period_samples(period) {}
    ~Impl() {
        if (device_open) ma_device_uninit(device.get());
        if (context_open) ma_context_uninit(&context);
    }
    Impl(const Impl&) = delete;
    Impl& operator=(const Impl&) = delete;

    // miniaudio's audio thread: never allocates, locks or waits.
    void run(float* out, const float* in, ma_uint32 frames) {
        if (out == nullptr) {
            periods.listen(std::span<const float>(in, frames));
            return;
        }
        const bool up =
            periods.run(std::span<const float>(in, frames), std::span<float>(out, frames));
        const std::uint64_t edges = ptt_edges.load(std::memory_order_relaxed);
        if (up != ((edges & 1U) != 0)) ptt_edges.store(edges + 1, std::memory_order_relaxed);
    }

    // miniaudio's notification, on any of its threads: a stop or reroute we did not ask for.
    void notified(ma_device_notification_type type) {
        CardLoss lost = CardLoss::None;
        if (type == ma_device_notification_type_stopped &&
            !stopping.load(std::memory_order_acquire))
            lost = CardLoss::Stopped;
        if (type == ma_device_notification_type_rerouted) lost = CardLoss::Rerouted;
        if (lost == CardLoss::None) return;
        periods.lose();  // before anyone can read the loss: no period reaches the station after
        CardLoss none = CardLoss::None;
        (void)loss.compare_exchange_strong(none, lost, std::memory_order_acq_rel);
    }

    CardPeriods periods;
    std::size_t period_samples;
    std::atomic<bool> stopping{false};  // set before our own stop: its notification is no loss
    std::atomic<CardLoss> loss{CardLoss::None};
    SampleTime buffered = 0;
    ma_context context{};
    // Filled by ma_device_init, which every use follows.
    std::unique_ptr<ma_device> device = std::make_unique_for_overwrite<ma_device>();
    bool context_open = false;
    bool device_open = false;
    std::atomic<std::uint64_t> ptt_edges{0};
};

namespace {

void onPeriod(ma_device* device, void* out, const void* in, ma_uint32 frames) {
    auto* impl = static_cast<SoundCard::Impl*>(device->pUserData);
    impl->run(static_cast<float*>(out), static_cast<const float*>(in), frames);
}

void onNotification(const ma_device_notification* notification) {
    auto* impl = static_cast<SoundCard::Impl*>(notification->pDevice->pUserData);
    impl->notified(notification->type);
}

// The ids are borrowed: they outlive the device's opening.
ma_device_config deviceConfig(const SoundCardConfig& config,
                              const std::optional<ma_device_id>& capture,
                              const std::optional<ma_device_id>& playback, SoundCard::Impl* impl) {
    ma_device_config device =
        ma_device_config_init(config.capture_only ? ma_device_type_capture : ma_device_type_duplex);
    device.capture.pDeviceID = capture ? &*capture : nullptr;
    device.capture.format = ma_format_f32;
    device.capture.channels = 1;
    device.playback.pDeviceID = playback ? &*playback : nullptr;
    device.playback.format = ma_format_f32;
    device.playback.channels = 1;
    device.sampleRate = static_cast<ma_uint32>(kSampleRateHz);
    device.periodSizeInFrames = static_cast<ma_uint32>(config.period_samples);
    device.periods = config.periods;
    device.dataCallback = onPeriod;
    device.notificationCallback = onNotification;
    device.wasapi.noAutoStreamRouting = MA_TRUE;
    device.pUserData = impl;
    return device;
}

}  // namespace

DefaultOpen defaultOpen(bool resolved_id, bool lone_flag, bool null_follows_default) {
    if (resolved_id || lone_flag) return DefaultOpen::ById;
    return null_follows_default ? DefaultOpen::Refused : DefaultOpen::BackendDefault;
}

std::optional<std::size_t> soleDefault(const std::vector<bool>& flagged,
                                       const ResolvedDefault& resolved) {
    if (resolved.named) return resolved.at;  // unlisted: unresolved, never a stale flag
    if (!resolved.flags_trusted) return std::nullopt;
    std::optional<std::size_t> at;
    for (std::size_t i = 0; i < flagged.size(); ++i) {
        if (!flagged[i]) continue;
        if (at) return std::nullopt;  // ambiguous: the backend picks at open
        at = i;
    }
    return at;
}

bool CardPeriods::run(std::span<const float> heard, std::span<float> played) {
    delivered_.fetch_add(1, std::memory_order_relaxed);
    if (lost_.load(std::memory_order_acquire)) {
        std::fill(played.begin(), played.end(), 0.0F);
        return false;
    }
    faulted_ = faulted_ || heard.size() != period_samples_ || played.size() != period_samples_;
    if (!faulted_) {
        const bool key = callback_.period(heard, played);
        // A loss published while the station rendered: this period is muted too. One that arrives
        // after this check is the backend's (docs: sound_card.hpp).
        if (!lost_.load(std::memory_order_acquire)) return key;
        std::fill(played.begin(), played.end(), 0.0F);
        return false;
    }
    std::fill(played.begin(), played.end(), 0.0F);
    bad_.fetch_add(1, std::memory_order_relaxed);
    return false;
}

namespace {

// The devices `matches` names: one, or the choice is the operator's to make.
std::optional<std::size_t> onlyMatch(std::span<const std::string> names,
                                     const std::vector<std::size_t>& matches,
                                     const std::string& wanted, std::string& error) {
    if (matches.size() == 1) return matches.front();
    error = matches.empty() ? "no sound device matches \"" + wanted + "\" (list them with --list)"
                            : "\"" + wanted + "\" matches several sound devices:";
    for (const std::size_t i : matches)
        error += "\n  " + names[i];
    return std::nullopt;
}

std::vector<std::size_t> namesEqual(std::span<const std::string> names, const std::string& name) {
    std::vector<std::size_t> matches;
    for (std::size_t i = 0; i < names.size(); ++i)
        if (names[i] == name) matches.push_back(i);
    return matches;
}

}  // namespace

std::optional<std::size_t> cardDeviceNamed(std::span<const std::string> names,
                                           const std::string& name, std::string& error) {
    return onlyMatch(names, namesEqual(names, name), name, error);
}

std::optional<std::size_t> pickCardDevice(std::span<const std::string> names,
                                          const std::string& wanted, std::string& error) {
    std::vector<std::size_t> matches = namesEqual(names, wanted);
    if (matches.empty())
        for (std::size_t i = 0; i < names.size(); ++i)
            if (names[i].find(wanted) != std::string::npos) matches.push_back(i);
    return onlyMatch(names, matches, wanted, error);
}

std::optional<CardDevices> listCardDevices(std::string& error) {
    ma_context context{};
    if (ma_context_init(nullptr, 0, nullptr, &context) != MA_SUCCESS) {
        error = "no audio backend";
        return std::nullopt;
    }
    Listed listed;
    const bool ok = listOn(context, listed, error);
    ma_context_uninit(&context);
    if (!ok) return std::nullopt;
    const auto first_is_default = [](const std::vector<ma_device_info>& infos) {
        return !infos.empty() && infos.front().isDefault != 0;
    };
    return CardDevices{.capture = namesOf(listed.capture),
                       .playback = namesOf(listed.playback),
                       .capture_default = first_is_default(listed.capture),
                       .playback_default = first_is_default(listed.playback)};
}

std::unique_ptr<SoundCard> SoundCard::open(const SoundCardConfig& config, CardCallback& callback,
                                           std::string& error) {
    auto impl = std::make_unique<Impl>(callback, config.period_samples);
    if (ma_context_init(nullptr, 0, nullptr, &impl->context) != MA_SUCCESS) {
        error = "no audio backend";
        return nullptr;
    }
    impl->context_open = true;
    Listed listed;
    if (!listOn(impl->context, listed, error,
                {.capture = config.capture.empty(),
                 .playback = !config.capture_only && config.playback.empty()}))
        return nullptr;
    // Each direction's device by its id: the station's sample clock is one device's, so the
    // backend must never move it to another (it stops instead, a loss the station sees).
    std::optional<ma_device_id> capture;
    std::optional<ma_device_id> playback;
    const ma_backend backend = impl->context.backend;
    const Direction in{&listed.capture, &listed.capture_default, &config.capture, "capture"};
    const Direction out{&listed.playback, &listed.playback_default, &config.playback, "playback"};
    if (!idOf(backend, in, capture, error) ||
        (!config.capture_only && !idOf(backend, out, playback, error)))
        return nullptr;
    const ma_device_config device = deviceConfig(config, capture, playback, impl.get());
    if (ma_device_init(&impl->context, &device, impl->device.get()) != MA_SUCCESS) {
        error = "cannot open the sound devices at 48 kHz mono";
        return nullptr;
    }
    impl->device_open = true;
    impl->buffered = static_cast<SampleTime>(config.period_samples) * config.periods;
    return std::unique_ptr<SoundCard>(new SoundCard(std::move(impl)));
}

SoundCard::SoundCard(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}

SoundCard::~SoundCard() {
    stop();
}

bool SoundCard::start(std::string& error) {
    impl_->stopping.store(false, std::memory_order_release);
    if (ma_device_start(impl_->device.get()) == MA_SUCCESS) return true;
    error = "cannot start the sound devices";
    return false;
}

void SoundCard::stop() {
    impl_->stopping.store(true, std::memory_order_release);
    if (ma_device_is_started(impl_->device.get()) != 0) (void)ma_device_stop(impl_->device.get());
}

std::string SoundCard::captureName() const {
    return static_cast<const char*>(impl_->device->capture.name);
}

std::string SoundCard::playbackName() const {
    return static_cast<const char*>(impl_->device->playback.name);
}

SampleTime SoundCard::bufferedSamples() const {
    return impl_->buffered;
}

std::uint64_t SoundCard::badPeriods() const {
    return impl_->periods.badPeriods();
}

std::uint64_t SoundCard::periodsDelivered() const {
    return impl_->periods.delivered();
}

CardLoss SoundCard::loss() const {
    return impl_->loss.load(std::memory_order_acquire);
}

std::uint64_t SoundCard::pttEdges() const {
    const std::uint64_t edges = impl_->ptt_edges.load(std::memory_order_relaxed);
    // A lost card keys nothing, even if no period comes after the loss to lower the line.
    const bool lost = impl_->loss.load(std::memory_order_acquire) != CardLoss::None;
    return lost ? edges + (edges & 1U) : edges;
}

}  // namespace ultra::audio
