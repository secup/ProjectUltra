#include "ota_simulator_service/ota_simulator_service.hpp"

#include "io/wav_io.hpp"
#include "ota_channel_core/models.hpp"
#include "ota_simulator_service/audio_packet.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace ultra::ota_simulator_service {
namespace {

namespace pb = projectultra::otasim::v1;
namespace channel = ultra::ota_channel_core;

constexpr const char* kRealHfLoopMissingMessage =
    "real_hf_loop requires the server's --noise-bed-wav flag";
constexpr uint64_t kDefaultToneDurationSamples = 3ull * channel::kDefaultSampleRate;
constexpr uint64_t kNowInjectionLeadTicks = 2;
constexpr double kTwoPi = 6.283185307179586476925286766559;
constexpr double kMaxInjectionGain = 4.0;

struct BuiltEffectAudio {
    std::string kind;
    std::vector<float> samples;
};

google::protobuf::Timestamp nowTimestamp() {
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(now);
    const auto nanos = std::chrono::duration_cast<std::chrono::nanoseconds>(now - seconds);
    google::protobuf::Timestamp ts;
    ts.set_seconds(seconds.count());
    ts.set_nanos(static_cast<int32_t>(nanos.count()));
    return ts;
}

std::string jsonPair(std::string_view key, std::string_view value) {
    std::ostringstream out;
    out << "{\"" << key << "\":\"" << value << "\"}";
    return out.str();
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

std::string trim(std::string_view value) {
    size_t begin = 0;
    while (begin < value.size() &&
           std::isspace(static_cast<unsigned char>(value[begin]))) {
        ++begin;
    }
    size_t end = value.size();
    while (end > begin &&
           std::isspace(static_cast<unsigned char>(value[end - 1]))) {
        --end;
    }
    return std::string(value.substr(begin, end - begin));
}

std::map<std::string, std::string> parseEffectParams(std::string_view raw) {
    std::map<std::string, std::string> params;
    size_t cursor = 0;
    while (cursor <= raw.size()) {
        const size_t next = raw.find(';', cursor);
        const std::string_view token = raw.substr(
            cursor, next == std::string_view::npos ? std::string_view::npos : next - cursor);
        const auto equals = token.find('=');
        if (equals != std::string_view::npos) {
            const std::string key = trim(token.substr(0, equals));
            const std::string value = trim(token.substr(equals + 1));
            if (!key.empty()) {
                params[key] = value;
            }
        } else if (!trim(token).empty()) {
            throw std::invalid_argument(
                "params_json must use key=value;... tokens");
        }
        if (next == std::string_view::npos) {
            break;
        }
        cursor = next + 1;
    }
    return params;
}

std::optional<std::string> paramValue(const std::map<std::string, std::string>& params,
                                      std::string_view key) {
    const auto it = params.find(std::string(key));
    if (it == params.end()) {
        return std::nullopt;
    }
    return it->second;
}

double parseDoubleParam(const std::map<std::string, std::string>& params,
                        std::string_view key,
                        double default_value) {
    const auto value = paramValue(params, key);
    if (!value) {
        return default_value;
    }
    size_t pos = 0;
    const double parsed = std::stod(*value, &pos);
    if (pos != value->size() || !std::isfinite(parsed)) {
        throw std::invalid_argument(std::string(key) + " must be a finite number");
    }
    return parsed;
}

std::string normalizedEffectKind(std::string effect_type,
                                 const std::map<std::string, std::string>& params) {
    if (auto kind = paramValue(params, "kind")) {
        effect_type = *kind;
    }
    std::string out;
    out.reserve(effect_type.size());
    for (const char c : effect_type) {
        out.push_back(c == '-' ? '_' : static_cast<char>(
            std::tolower(static_cast<unsigned char>(c))));
    }
    if (out == "inject_tone") {
        return "tone";
    }
    if (out == "inject_wav") {
        return "wav";
    }
    return out;
}

void validateGain(double gain) {
    if (!std::isfinite(gain) || gain < 0.0 || gain > kMaxInjectionGain) {
        std::ostringstream oss;
        oss << "gain must be finite and in [0," << kMaxInjectionGain << "]";
        throw std::invalid_argument(oss.str());
    }
}

size_t checkedSampleCount(uint64_t samples, std::string_view field) {
    if (samples == 0) {
        throw std::invalid_argument(std::string(field) + " must be non-zero");
    }
    if (samples > static_cast<uint64_t>(std::numeric_limits<size_t>::max())) {
        throw std::invalid_argument(std::string(field) + " is too large");
    }
    return static_cast<size_t>(samples);
}

std::vector<float> buildToneSamples(const std::map<std::string, std::string>& params,
                                    uint64_t requested_duration_samples) {
    const double hz = parseDoubleParam(params, "hz", 1500.0);
    const double gain = parseDoubleParam(params, "gain", 0.35);
    if (!std::isfinite(hz) || hz <= 0.0 ||
        hz >= static_cast<double>(channel::kDefaultSampleRate) * 0.5) {
        throw std::invalid_argument("hz must be finite and below Nyquist");
    }
    validateGain(gain);

    const uint64_t duration_samples =
        requested_duration_samples == 0 ? kDefaultToneDurationSamples
                                        : requested_duration_samples;
    const size_t count = checkedSampleCount(duration_samples, "duration_samples");
    std::vector<float> samples(count);
    const double phase_step = kTwoPi * hz /
                              static_cast<double>(channel::kDefaultSampleRate);
    for (size_t i = 0; i < samples.size(); ++i) {
        samples[i] = static_cast<float>(gain * std::sin(phase_step * static_cast<double>(i)));
    }
    return samples;
}

std::vector<float> buildWavSamples(const std::map<std::string, std::string>& params,
                                   uint64_t requested_duration_samples) {
    const auto path = paramValue(params, "path");
    if (!path || path->empty()) {
        throw std::invalid_argument("wav injection requires path=FILE");
    }
    const double gain = parseDoubleParam(params, "gain", 1.0);
    validateGain(gain);

    auto wav = ultra::tools::io::loadWavMono48k(*path);
    if (wav.samples_48k.empty()) {
        throw std::invalid_argument("WAV contains no samples");
    }
    const uint64_t available = static_cast<uint64_t>(wav.samples_48k.size());
    const uint64_t duration_samples =
        requested_duration_samples == 0 ? available
                                        : std::min(requested_duration_samples, available);
    const size_t count = checkedSampleCount(duration_samples, "duration_samples");
    std::vector<float> samples(count);
    for (size_t i = 0; i < samples.size(); ++i) {
        samples[i] = static_cast<float>(static_cast<double>(wav.samples_48k[i]) * gain);
    }
    return samples;
}

BuiltEffectAudio buildEffectAudio(const pb::InjectEffectRequest& request) {
    const auto params = parseEffectParams(request.params_json());
    const std::string kind = normalizedEffectKind(request.effect_type(), params);
    if (kind == "tone") {
        return {.kind = kind,
                .samples = buildToneSamples(params, request.duration_samples())};
    }
    if (kind == "wav") {
        return {.kind = kind,
                .samples = buildWavSamples(params, request.duration_samples())};
    }
    throw std::invalid_argument(
        "unsupported effect kind; use kind=tone or kind=wav");
}

void fillCaptureInfo(const CaptureSummary& summary, pb::CaptureInfo* response) {
    response->set_session_id(summary.session_id);
    response->set_active(summary.active);
    response->set_capture_path(summary.capture_path.string());
    response->set_manifest_path(summary.manifest_path.string());
    response->set_started_at_sample(summary.started_at_sample);
    response->set_stopped_at_sample(summary.stopped_at_sample);
    response->set_tx_sample_count(summary.tx_sample_count);
    response->set_rx_sample_count(summary.rx_sample_count);
}

}  // namespace

OtaSimulatorService::OtaSimulatorService(AuthAllowlist auth,
                                         OtaSimulatorServiceConfig config)
    : auth_(std::move(auth)),
      config_(std::move(config)),
      sessions_(config_.lobby_config) {}

OtaSimulatorService::~OtaSimulatorService() {
    shutdown();
}

bool OtaSimulatorService::start(std::string* error) {
    stopSessionClock();
    draining_.store(false);
    if (!config_.lobby_listeners.empty()) {
        auto lobby = sessions_.getSession(config_.lobby_config.session_id);
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& [station_id, path] : config_.lobby_listeners) {
            if (listener_files_.count(station_id) != 0) continue;
            if (!lobby || !lobby->registerListener(station_id)) {
                if (error) *error = "cannot register lobby listener " + station_id;
                return false;
            }
            std::ofstream out(path, std::ios::binary | std::ios::trunc);
            if (!out) {
                if (error) *error = "cannot open " + path.string() + " for listener " + station_id;
                return false;
            }
            listener_files_.emplace(station_id, std::move(out));
        }
    }
    if (!audio_plane_.start(
        config_.udp_bind_host,
        config_.udp_bind_port,
        [this](const ReceivedAudioPacket& packet) { onAudioPacket(packet); },
        error)) {
        return false;
    }
    startSessionClock();
    return true;
}

void OtaSimulatorService::beginDraining() {
    draining_.store(true);
    events_cv_.notify_all();
}

void OtaSimulatorService::shutdown() {
    beginDraining();
    stopSessionClock();
    audio_plane_.stop();
    stopActiveCaptures();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& [station_id, out] : listener_files_) {
            (void)station_id;
            out.flush();
            out.close();
        }
    }
    events_cv_.notify_all();
}

bool OtaSimulatorService::healthy() const {
    return !draining_.load() && audio_plane_.running();
}

grpc::Status OtaSimulatorService::RegisterStation(
    grpc::ServerContext* context,
    const pb::RegisterStationRequest* request,
    pb::StationLease* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }

    const std::string station_id = stationIdFor(request->station_id(), principal);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto it = registered_.find(station_id);
        if (it != registered_.end() && it->second.principal.token != principal.token) {
            return grpc::Status(grpc::StatusCode::ALREADY_EXISTS,
                                "station id is registered by another token");
        }
        registered_[station_id] = RegisteredStation{.principal = principal};
    }

    fillStationLease(station_id, principal, response);
    emitEvent({}, 0, "station_registered", jsonPair("station_id", station_id));
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::NegotiateAudio(
    grpc::ServerContext* context,
    const pb::NegotiateAudioRequest* request,
    pb::AudioLease* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }

    auto session = sessions_.getSession(request->session_id());
    if (!session) {
        return grpc::Status(grpc::StatusCode::NOT_FOUND, "session not found");
    }
    const std::string station_id = stationIdFor(request->station_id(), principal);
    if (!session->hasStation(station_id)) {
        return grpc::Status(grpc::StatusCode::FAILED_PRECONDITION,
                            "station must join the session before negotiating audio");
    }

    // One audio lease per (session, station). A TNC that dies or is relaunched without a clean
    // LeaveSession (e.g. Winlink relaunching the modem, a crash, or a dropped link) otherwise
    // leaves a stale lease behind whose dead UDP endpoint keeps receiving the channel fan-out —
    // scattering this station's RX audio across every prior endpoint so the live socket starves.
    // Evict the station's prior lease(s) (and their TX-clock bridges) before granting a fresh one,
    // mirroring LeaveSession's cleanup, so exactly one live endpoint is ever served per station.
    audio_plane_.removeLeases(request->session_id(), station_id);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto it = tx_clock_bridges_.begin(); it != tx_clock_bridges_.end();) {
            if (it->second.session_id == request->session_id() &&
                it->second.station_id == station_id) {
                it = tx_clock_bridges_.erase(it);
            } else {
                ++it;
            }
        }
    }

    const uint64_t lease_id = audio_plane_.addLease(request->session_id(), station_id);
    const uint64_t negotiate_session_sample = session->sessionClockSamples();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        tx_clock_bridges_[lease_id] = TxClockBridgeState{
            .session_id = request->session_id(),
            .station_id = station_id,
        };
    }
    {
        std::ostringstream oss;
        oss << "audio_negotiated_clock station=" << station_id
            << " session=" << request->session_id()
            << " lease=" << lease_id
            << " session_clock=" << negotiate_session_sample;
        e2eDebugLine(oss.str());
    }
    response->set_lease_id(lease_id);
    response->set_session_id(request->session_id());
    response->set_station_id(station_id);
    response->set_udp_host(config_.udp_bind_host);
    response->set_udp_port(audio_plane_.port());
    response->set_sample_rate(ultra::ota_channel_core::kDefaultSampleRate);
    response->set_sample_format(kOtaAudioFormatF32LE);
    response->set_channel_count(kOtaAudioChannelCountMono);
    response->set_max_packet_samples(
        static_cast<uint32_t>((8192 - kOtaAudioHeaderBytes) / sizeof(float)));
    emitEvent(request->session_id(), 0, "audio_negotiated", jsonPair("station_id", station_id));
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::Heartbeat(
    grpc::ServerContext* context,
    const pb::HeartbeatRequest* request,
    pb::HeartbeatResponse* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }
    (void)request;
    response->set_ok(true);
    response->set_message("ok");
    *response->mutable_server_time() = nowTimestamp();
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::CreateSession(
    grpc::ServerContext* context,
    const pb::CreateSessionRequest* request,
    pb::SessionInfo* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }
    if (auto admin_status = requireAdmin(principal); !admin_status.ok()) {
        return admin_status;
    }
    (void)principal;

    if (request->session_id().empty()) {
        return grpc::Status(grpc::StatusCode::INVALID_ARGUMENT, "session_id is required");
    }
    auto channel_type = channel::parseChannelType(request->channel_model());
    if (!channel_type) {
        return grpc::Status(grpc::StatusCode::INVALID_ARGUMENT, "unknown channel model");
    }
    if (*channel_type == channel::ChannelType::REAL_HF_LOOP &&
        (!config_.real_hf_loop_noise || config_.real_hf_loop_noise->empty())) {
        return grpc::Status(grpc::StatusCode::INVALID_ARGUMENT, kRealHfLoopMissingMessage);
    }

    channel::SessionConfig config;
    config.display_name = request->display_name().empty()
        ? request->session_id()
        : request->display_name();
    config.default_channel_model = *channel_type;
    config.default_snr_db = request->snr_db() == 0.0 ? 20.0f
                                                     : static_cast<float>(request->snr_db());
    config.seed = request->seed();
    config.station_cap = request->station_cap() == 0 ? 16 : request->station_cap();
    config.real_hf_loop_noise = config_.real_hf_loop_noise;

    auto session = sessions_.createSession(request->session_id(), std::move(config));
    if (!session) {
        return grpc::Status(grpc::StatusCode::ALREADY_EXISTS, "session already exists");
    }
    *response = sessionInfo(session);
    emitEvent(request->session_id(), 0, "session_created", "{}");
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::ListSessions(
    grpc::ServerContext* context,
    const pb::ListSessionsRequest* request,
    pb::ListSessionsResponse* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }
    (void)request;

    for (const auto& id : sessions_.listSessions()) {
        if (auto session = sessions_.getSession(id)) {
            *response->add_sessions() = sessionInfo(session);
        }
    }
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::JoinSession(
    grpc::ServerContext* context,
    const pb::JoinSessionRequest* request,
    pb::JoinSessionResponse* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }

    auto session = sessions_.getSession(request->session_id());
    if (!session) {
        return grpc::Status(grpc::StatusCode::NOT_FOUND, "session not found");
    }

    const std::string station_id = stationIdFor(request->station_id(), principal);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        registered_[station_id] = RegisteredStation{.principal = principal};
    }
    if (!session->hasStation(station_id) && !session->registerStation(station_id)) {
        return grpc::Status(grpc::StatusCode::RESOURCE_EXHAUSTED,
                            "station cap reached or duplicate station");
    }
    {
        std::ostringstream oss;
        oss << "station_join_clock station=" << station_id
            << " session=" << request->session_id()
            << " session_clock=" << session->sessionClockSamples();
        e2eDebugLine(oss.str());
    }

    *response->mutable_session() = sessionInfo(session);
    fillStationLease(station_id, principal, response->mutable_station());
    emitEvent(request->session_id(), 0, "station_joined", jsonPair("station_id", station_id));
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::LeaveSession(
    grpc::ServerContext* context,
    const pb::LeaveSessionRequest* request,
    google::protobuf::Empty* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }
    (void)response;

    auto session = sessions_.getSession(request->session_id());
    if (!session) {
        return grpc::Status(grpc::StatusCode::NOT_FOUND, "session not found");
    }
    const std::string station_id = stationIdFor(request->station_id(), principal);
    if (!session->leaveStation(station_id)) {
        return grpc::Status(grpc::StatusCode::NOT_FOUND, "station not in session");
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto it = tx_clock_bridges_.begin(); it != tx_clock_bridges_.end();) {
            const auto& bridge = it->second;
            if (bridge.session_id == request->session_id() &&
                bridge.station_id == station_id) {
                it = tx_clock_bridges_.erase(it);
            } else {
                ++it;
            }
        }
    }
    audio_plane_.removeLeases(request->session_id(), station_id);
    emitEvent(request->session_id(), 0, "station_left", jsonPair("station_id", station_id));
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::GetChannel(
    grpc::ServerContext* context,
    const pb::GetChannelRequest* request,
    pb::ChannelState* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }
    auto session = sessions_.getSession(request->session_id());
    if (!session) {
        return grpc::Status(grpc::StatusCode::NOT_FOUND, "session not found");
    }
    *response = channelState(session);
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::SetChannel(
    grpc::ServerContext* context,
    const pb::SetChannelRequest* request,
    pb::CommandAck* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }
    if (auto admin_status = requireAdmin(principal); !admin_status.ok()) {
        return admin_status;
    }
    auto session = sessions_.getSession(request->session_id());
    if (!session) {
        return grpc::Status(grpc::StatusCode::NOT_FOUND, "session not found");
    }
    auto channel_type = channel::parseChannelType(request->model());
    if (!channel_type) {
        return grpc::Status(grpc::StatusCode::INVALID_ARGUMENT, "unknown channel model");
    }
    if (*channel_type == channel::ChannelType::REAL_HF_LOOP &&
        (!config_.real_hf_loop_noise || config_.real_hf_loop_noise->empty())) {
        return grpc::Status(grpc::StatusCode::INVALID_ARGUMENT, kRealHfLoopMissingMessage);
    }

    session->setChannel({
        .type = *channel_type,
        .snr_db = static_cast<float>(request->snr_db()),
        .seed = request->seed(),
        .sample_rate = channel::kDefaultSampleRate,
        .real_hf_loop_noise = config_.real_hf_loop_noise,
    });
    if (request->has_sample_clock_pacing()) {
        setSampleClockPacing(request->session_id(), request->sample_clock_pacing());
    }

    uint64_t command_id = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        command_id = next_command_id_++;
        active_effects_[request->session_id()].clear();
    }
    response->set_accepted(true);
    response->set_message("channel updated");
    response->set_command_id("cmd-" + std::to_string(command_id));
    emitEvent(request->session_id(), 0, "channel_set", jsonPair("model", request->model()));
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::InjectEffect(
    grpc::ServerContext* context,
    const pb::InjectEffectRequest* request,
    pb::CommandAck* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }
    if (auto admin_status = requireAdmin(principal); !admin_status.ok()) {
        return admin_status;
    }
    auto session = sessions_.getSession(request->session_id());
    if (!session) {
        return grpc::Status(grpc::StatusCode::NOT_FOUND, "session not found");
    }
    if (request->effect_type().empty()) {
        return grpc::Status(grpc::StatusCode::INVALID_ARGUMENT, "effect_type is required");
    }

    BuiltEffectAudio audio;
    try {
        audio = buildEffectAudio(*request);
    } catch (const std::exception& e) {
        return grpc::Status(grpc::StatusCode::INVALID_ARGUMENT, e.what());
    }

    uint64_t start_sample = request->start_sample();
    if (start_sample == 0) {
        start_sample = session->sessionClockSamples() +
                       kNowInjectionLeadTicks * session->sessionTickSamples();
    }
    if (!session->injectAudio(start_sample, audio.samples)) {
        return grpc::Status(grpc::StatusCode::INVALID_ARGUMENT,
                            "effect produced no audio samples");
    }

    uint64_t command_id = 0;
    std::string effect_id;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        command_id = next_command_id_++;
        effect_id = "effect-" + std::to_string(command_id);
        pb::ActiveEffect effect;
        effect.set_effect_id(effect_id);
        effect.set_effect_type(audio.kind);
        effect.set_start_sample(start_sample);
        effect.set_duration_samples(static_cast<uint64_t>(audio.samples.size()));
        effect.set_params_json(request->params_json());
        active_effects_[request->session_id()].push_back(std::move(effect));
    }
    session->appendEvent("effect_injected", {}, start_sample);
    response->set_accepted(true);
    {
        std::ostringstream message;
        message << "effect injected start_sample=" << start_sample
                << " duration_samples=" << audio.samples.size();
        response->set_message(message.str());
    }
    response->set_command_id(effect_id);
    emitEvent(request->session_id(), start_sample,
              "effect_injected", jsonPair("effect_id", effect_id));
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::CancelEffect(
    grpc::ServerContext* context,
    const pb::CancelEffectRequest* request,
    pb::CommandAck* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }
    if (auto admin_status = requireAdmin(principal); !admin_status.ok()) {
        return admin_status;
    }
    auto session = sessions_.getSession(request->session_id());
    if (!session) {
        return grpc::Status(grpc::StatusCode::NOT_FOUND, "session not found");
    }

    bool removed = false;
    uint64_t command_id = 0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        command_id = next_command_id_++;
        auto& effects = active_effects_[request->session_id()];
        for (auto it = effects.begin(); it != effects.end(); ++it) {
            if (it->effect_id() == request->effect_id()) {
                effects.erase(it);
                removed = true;
                break;
            }
        }
    }
    if (removed) {
        session->appendEvent("effect_cancelled", {}, 0);
        emitEvent(request->session_id(), 0, "effect_cancelled",
                  jsonPair("effect_id", request->effect_id()));
    }
    response->set_accepted(removed);
    response->set_message(removed ? "effect cancelled" : "effect not found");
    response->set_command_id("cmd-" + std::to_string(command_id));
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::StartCapture(
    grpc::ServerContext* context,
    const pb::StartCaptureRequest* request,
    pb::CaptureInfo* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }
    if (auto admin_status = requireAdmin(principal); !admin_status.ok()) {
        return admin_status;
    }
    auto session = sessions_.getSession(request->session_id());
    if (!session) {
        return grpc::Status(grpc::StatusCode::NOT_FOUND, "session not found");
    }

    std::string error;
    CaptureSummary summary;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto& writer = captures_[request->session_id()];
        if (!writer.start(config_.capture_root,
                          request->session_id(),
                          request->start_sample(),
                          session->config(),
                          session->listStations(),
                          &error)) {
            return grpc::Status(grpc::StatusCode::INTERNAL, error);
        }
        summary = writer.summary();
    }
    session->setCaptureEnabled(true);
    fillCaptureInfo(summary, response);
    emitEvent(request->session_id(), request->start_sample(), "capture_started", "{}");
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::StopCapture(
    grpc::ServerContext* context,
    const pb::StopCaptureRequest* request,
    pb::CaptureInfo* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }
    if (auto admin_status = requireAdmin(principal); !admin_status.ok()) {
        return admin_status;
    }
    auto session = sessions_.getSession(request->session_id());
    if (!session) {
        return grpc::Status(grpc::StatusCode::NOT_FOUND, "session not found");
    }

    session->setCaptureEnabled(false);
    std::string error;
    CaptureSummary summary;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = captures_.find(request->session_id());
        if (it == captures_.end()) {
            return grpc::Status(grpc::StatusCode::FAILED_PRECONDITION, "capture not active");
        }
        summary = it->second.stop(session->config(), session->listStations(), &error);
    }
    if (!error.empty()) {
        return grpc::Status(grpc::StatusCode::INTERNAL, error);
    }
    fillCaptureInfo(summary, response);
    emitEvent(request->session_id(), summary.stopped_at_sample, "capture_stopped", "{}");
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::StreamEvents(
    grpc::ServerContext* context,
    const pb::StreamEventsRequest* request,
    grpc::ServerWriter<pb::ServerEvent>* writer) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }

    size_t cursor = 0;
    while (!context->IsCancelled()) {
        StoredEvent event;
        bool have_event = false;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            events_cv_.wait_for(lock, std::chrono::milliseconds(100), [&] {
                return cursor < events_.size() || context->IsCancelled();
            });
            while (cursor < events_.size()) {
                const auto& candidate = events_[cursor++];
                if (request->session_id().empty() ||
                    candidate.proto.session_id() == request->session_id()) {
                    event = candidate;
                    have_event = true;
                    break;
                }
            }
        }
        if (have_event && !writer->Write(event.proto)) {
            break;
        }
    }
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::Health(
    grpc::ServerContext* context,
    const pb::HealthRequest* request,
    pb::HealthResponse* response) {
    AuthPrincipal principal;
    auto status = authenticate(context, &principal);
    if (!status.ok()) {
        return status;
    }
    (void)request;
    const bool ok = healthy();
    response->set_ok(ok);
    response->set_message(ok ? "ok" : "not serving");
    *response->mutable_server_time() = nowTimestamp();
    return grpc::Status::OK;
}

grpc::Status OtaSimulatorService::requireAdmin(const AuthPrincipal& principal) const {
    if (principal.admin) {
        return grpc::Status::OK;
    }
    return grpc::Status(grpc::StatusCode::PERMISSION_DENIED,
                        "admin role required for this RPC; token '" +
                            principal.callsign + "' is operator-only");
}

grpc::Status OtaSimulatorService::authenticate(grpc::ServerContext* context,
                                               AuthPrincipal* principal) const {
    const auto& metadata = context->client_metadata();
    const auto it = metadata.find("authorization");
    if (it == metadata.end()) {
        return grpc::Status(grpc::StatusCode::UNAUTHENTICATED,
                            "missing authorization bearer token");
    }
    const std::string authorization(it->second.data(), it->second.length());
    auto token = bearerTokenFromAuthorization(authorization);
    if (!token) {
        return grpc::Status(grpc::StatusCode::UNAUTHENTICATED,
                            "invalid authorization bearer token");
    }
    auto authenticated = auth_.authenticate(*token);
    if (!authenticated) {
        return grpc::Status(grpc::StatusCode::UNAUTHENTICATED,
                            "unknown authorization bearer token");
    }
    if (principal) {
        *principal = *authenticated;
    }
    return grpc::Status::OK;
}

std::string OtaSimulatorService::stationIdFor(const std::string& requested,
                                              const AuthPrincipal& principal) const {
    return requested.empty() ? principal.callsign : requested;
}

pb::SessionInfo OtaSimulatorService::sessionInfo(
    const std::shared_ptr<ultra::ota_channel_core::SessionContext>& session) const {
    pb::SessionInfo info;
    info.set_session_id(session->id());
    info.set_display_name(session->config().display_name);
    info.set_is_lobby(session->config().is_lobby);
    info.set_station_count(static_cast<uint32_t>(session->stationCount()));
    info.set_station_cap(static_cast<uint32_t>(session->config().station_cap));
    *info.mutable_channel() = channelState(session);
    info.set_state(pb::SESSION_STATE_ACTIVE);
    *info.mutable_created_at() = nowTimestamp();
    for (const auto& station : session->listStations()) {
        info.add_stations(station);
    }
    return info;
}

pb::ChannelState OtaSimulatorService::channelState(
    const std::shared_ptr<ultra::ota_channel_core::SessionContext>& session) const {
    const auto config = session->currentChannelConfig();
    pb::ChannelState state;
    state.set_session_id(session->id());
    state.set_model(ultra::ota_channel_core::channelTypeName(config.type));
    state.set_snr_db(config.snr_db);
    state.set_channel_seed(config.seed);
    state.set_applied_at_sample(0);
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = active_effects_.find(session->id());
    if (it != active_effects_.end()) {
        for (const auto& effect : it->second) {
            *state.add_active_effects() = effect;
        }
    }
    return state;
}

void OtaSimulatorService::fillStationLease(const std::string& station_id,
                                           const AuthPrincipal& principal,
                                           pb::StationLease* lease) const {
    lease->set_station_id(station_id);
    lease->set_callsign(principal.callsign);
    lease->set_label(principal.label);
}

void OtaSimulatorService::emitEvent(std::string session_id,
                                    uint64_t sample_index,
                                    std::string type,
                                    std::string payload_json) {
    StoredEvent stored;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stored.proto.set_event_id("ev-" + std::to_string(next_event_id_++));
        stored.proto.set_session_id(session_id);
        stored.proto.set_sample_index(sample_index);
        stored.proto.set_type(type);
        stored.proto.set_payload_json(payload_json);
        stored.payload_json = payload_json;
        events_.push_back(stored);
        if (!session_id.empty()) {
            if (auto* capture = captureForSessionLocked(session_id)) {
                capture->recordEvent({
                    .event_id = stored.proto.event_id(),
                    .session_id = session_id,
                    .sample_index = sample_index,
                    .type = type,
                    .payload_json = payload_json,
                });
            }
        }
    }
    events_cv_.notify_all();
}

void OtaSimulatorService::onAudioPacket(const ReceivedAudioPacket& packet) {
    auto session = sessions_.getSession(packet.session_id);
    if (!session) {
        return;
    }
    const bool sample_clock_pacing = sampleClockPacingEnabled(packet.session_id);
    const uint64_t earliest_session_sample =
        session->sessionClockSamples() +
        (sample_clock_pacing ? 0 : session->sessionTickSamples());
    std::vector<ScheduledAudioBlock> scheduled;
    uint64_t next_local_sample = 0;
    uint64_t next_session_sample = 0;
    uint64_t local_gap_samples = 0;
    const size_t max_gap_fill_samples = session->maxQueuedSamples();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto& bridge = tx_clock_bridges_[packet.lease_id];
        if (bridge.session_id.empty()) {
            bridge.session_id = packet.session_id;
            bridge.station_id = packet.station_id;
        }
        const uint64_t expected_local_sample = bridge.bridge.nextLocalSample();
        if (packet.start_sample > expected_local_sample) {
            local_gap_samples = packet.start_sample - expected_local_sample;
        }
        scheduled = bridge.bridge.push(packet.start_sample,
                                       packet.samples,
                                       earliest_session_sample,
                                       max_gap_fill_samples);
        next_local_sample = bridge.bridge.nextLocalSample();
        next_session_sample = bridge.bridge.nextSessionSample();
    }

    bool enqueued = false;
    for (const auto& block : scheduled) {
        if (sample_clock_pacing) {
            enqueued = session->enqueueTransmit(packet.station_id, block.samples) || enqueued;
        } else {
            enqueued = session->submitTransmit(packet.station_id, block.start_sample, block.samples) ||
                       enqueued;
        }
    }
    const uint64_t first_scheduled_start =
        scheduled.empty() ? 0 : scheduled.front().start_sample;
    std::ostringstream oss;
    oss << "server_on_audio station=" << packet.station_id
        << " session=" << packet.session_id
        << " lease=" << packet.lease_id
        << " seq=" << packet.seq
        << " local_start=" << packet.start_sample
        << " earliest_session=" << earliest_session_sample
        << " scheduled_blocks=" << scheduled.size()
        << " first_scheduled_start=" << first_scheduled_start
        << " next_local=" << next_local_sample
        << " next_session=" << next_session_sample
        << " samples=" << packet.samples.size()
        << " rms=" << rms(packet.samples)
        << " local_gap=" << local_gap_samples
        << " max_gap_fill=" << max_gap_fill_samples
        << " enqueued=" << (enqueued ? 1 : 0);
    e2eDebugLine(oss.str());
    if (!enqueued) {
        return;
    }
    if (sample_clock_pacing) {
        processSampleClockSessionTicks(session);
    }
}

void OtaSimulatorService::startSessionClock() {
    session_clock_running_.store(true);
    session_clock_thread_ = std::thread(&OtaSimulatorService::runSessionClock, this);
}

void OtaSimulatorService::stopSessionClock() {
    session_clock_running_.store(false);
    if (session_clock_thread_.joinable()) {
        session_clock_thread_.join();
    }
}

void OtaSimulatorService::runSessionClock() {
    constexpr auto kTickInterval = std::chrono::milliseconds(10);
    auto next_tick = std::chrono::steady_clock::now() + kTickInterval;
    while (session_clock_running_.load()) {
        std::this_thread::sleep_until(next_tick);
        if (!session_clock_running_.load()) {
            break;
        }
        next_tick += kTickInterval;

        for (const auto& session_id : sessions_.listSessions()) {
            if (sampleClockPacingEnabled(session_id)) {
                continue;
            }
            auto session = sessions_.getSession(session_id);
            if (session) {
                processSessionClockTick(session);
            }
        }
    }
}

bool OtaSimulatorService::sampleClockPacingEnabled(std::string_view session_id) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sample_clock_pacing_sessions_.find(std::string(session_id)) !=
           sample_clock_pacing_sessions_.end();
}

void OtaSimulatorService::setSampleClockPacing(std::string session_id, bool enabled) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (enabled) {
            sample_clock_pacing_sessions_.insert(session_id);
        } else {
            sample_clock_pacing_sessions_.erase(session_id);
        }
    }
    emitEvent(session_id, 0,
              enabled ? "sample_clock_pacing_enabled" : "sample_clock_pacing_disabled",
              "{}");
}

void OtaSimulatorService::processSampleClockSessionTicks(
    const std::shared_ptr<ultra::ota_channel_core::SessionContext>& session) {
    while (true) {
        // A listen-only station never transmits: the clock waits on the transmitting ones.
        auto stations = session->listStations();
        stations.erase(std::remove_if(stations.begin(), stations.end(),
                                      [&](const std::string& station_id) {
                                          return session->isListenOnly(station_id);
                                      }),
                       stations.end());
        if (stations.size() < 2) {
            return;
        }
        const size_t tick_samples = session->sessionTickSamples();
        const bool ready = std::all_of(
            stations.begin(), stations.end(), [&](const std::string& station_id) {
                return session->pendingTransmitSamples(station_id) >= tick_samples;
            });
        if (!ready) {
            return;
        }
        processSessionClockTick(session);
    }
}

void OtaSimulatorService::processSessionClockTick(
    const std::shared_ptr<ultra::ota_channel_core::SessionContext>& session) {
    const auto tick = session->advanceSessionClock();
    const auto rx_blocks = session->drainReceiveOutbox();
    const auto leases = audio_plane_.leasesForSession(session->id());

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (auto* capture = captureForSessionLocked(session->id())) {
            for (const auto& block : tick.tx_blocks) {
                capture->recordTx(block.station_id, block.start_sample, block.samples);
            }
            for (const auto& block : rx_blocks) {
                capture->recordRx(block.station_id, block.start_sample, block.samples);
            }
        }
        if (!listener_files_.empty() && session->id() == config_.lobby_config.session_id) {
            for (const auto& block : rx_blocks) {
                auto it = listener_files_.find(block.station_id);
                if (it == listener_files_.end() || !it->second.is_open()) continue;
                it->second.write(reinterpret_cast<const char*>(block.samples.data()),
                                 static_cast<std::streamsize>(block.samples.size() * sizeof(float)));
            }
        }
    }

    for (const auto& block : rx_blocks) {
        for (const auto& lease : leases) {
            if (!lease.has_endpoint || lease.station_id != block.station_id) {
                continue;
            }
            (void)audio_plane_.sendAudio(lease.lease_id, block.start_sample, block.samples);
        }
    }

    for (const auto& block : tick.tx_blocks) {
        std::ostringstream oss;
        oss << "session_tick_tx station=" << block.station_id
            << " session=" << session->id()
            << " start=" << block.start_sample
            << " samples=" << block.samples.size()
            << " rms=" << rms(block.samples);
        e2eDebugLine(oss.str());
    }
    for (const auto& block : rx_blocks) {
        std::ostringstream oss;
        oss << "session_tick_rx station=" << block.station_id
            << " session=" << session->id()
            << " start=" << block.start_sample
            << " samples=" << block.samples.size()
            << " rms=" << rms(block.samples);
        e2eDebugLine(oss.str());
    }
}

void OtaSimulatorService::stopActiveCaptures() {
    std::vector<std::string> session_ids;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        session_ids.reserve(captures_.size());
        for (const auto& [session_id, _] : captures_) {
            session_ids.push_back(session_id);
        }
    }

    for (const auto& session_id : session_ids) {
        auto session = sessions_.getSession(session_id);
        if (!session) {
            continue;
        }
        const auto config = session->config();
        const auto stations = session->listStations();
        std::string error;
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = captures_.find(session_id);
        if (it != captures_.end() && it->second.active()) {
            (void)it->second.stop(config, stations, &error);
        }
    }
}

SessionCaptureWriter* OtaSimulatorService::captureForSessionLocked(
    std::string_view session_id) {
    auto it = captures_.find(std::string(session_id));
    if (it == captures_.end()) {
        return nullptr;
    }
    return &it->second;
}

}  // namespace ultra::ota_simulator_service
