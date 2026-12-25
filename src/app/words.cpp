#include "app/words.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

namespace ultra::app {

namespace {

std::string onLine(const char* doing, const std::string& peer) {
    return std::string(doing) + (peer.empty() ? "Unknown Station" : peer);
}

// A signal with no frequency of its own.
const char* kindText(rx::ChannelSignal kind) {
    switch (kind) {
        case rx::ChannelSignal::Ofdm:
        case rx::ChannelSignal::Spread:
        case rx::ChannelSignal::Chirp:
            return "another modem like this one";
        case rx::ChannelSignal::Change:
            return "a voice or keying";
        case rx::ChannelSignal::Line:
        case rx::ChannelSignal::Hump:
        case rx::ChannelSignal::Rise:
            break;
    }
    return "a signal over the noise";
}

// The same for the window: "modem signal"; empty: nothing to add.
const char* sourceText(rx::ChannelSignal kind) {
    switch (kind) {
        case rx::ChannelSignal::Ofdm:
        case rx::ChannelSignal::Spread:
        case rx::ChannelSignal::Chirp:
            return "modem signal";
        case rx::ChannelSignal::Change:
            return "voice or CW";
        case rx::ChannelSignal::Line:
        case rx::ChannelSignal::Hump:
        case rx::ChannelSignal::Rise:
            break;
    }
    return "";
}

// A byte inside a UTF-8 character, not its first.
bool continues(char byte) {
    return (static_cast<unsigned char>(byte) & 0xC0U) == 0x80U;
}

}  // namespace

const char* modulationText(Modulation modulation) {
    switch (modulation) {
        case Modulation::Spread:
            return "spread spectrum";
        case Modulation::Dqpsk:
            return "DQPSK";
        case Modulation::Qpsk:
            return "QPSK";
        case Modulation::Psk8:
            return "8PSK";
        case Modulation::Qam16:
            return "16QAM";
        case Modulation::Qam32:
            return "32QAM";
        case Modulation::Qam64:
            return "64QAM";
    }
    return "?";
}

std::string rateText(const CodeRate& rate) {
    return std::to_string(rate.numerator) + "/" + std::to_string(rate.denominator);
}

Headline headlineOf(const StationSnapshot& snapshot) {
    const CallStatus& call = snapshot.call;
    if (snapshot.power == Power::Off) return {StationState::Off, "Off", {}};
    if (snapshot.power == Power::Connecting)
        return {StationState::Connecting, "Connecting to Radio", {}};
    if (snapshot.power == Power::Testing) return {StationState::Testing, "Testing PTT", {}};
    std::string with;
    if (call.phase == CallPhase::Calling) with = onLine("Calling ", call.peer);
    if (call.answers) with = "Incoming Call";
    if (call.phase == CallPhase::Connected) with = onLine("Connected to ", call.peer);
    const bool stopping = snapshot.power == Power::Stopping;
    if (snapshot.transmitting)
        return {StationState::Transmitting, "TRANSMITTING", stopping ? "Stopping" : with};
    if (stopping) return {StationState::Stopping, "Stopping", with.empty() ? "" : "Disconnecting"};
    const std::string waiting = waitingText(snapshot);
    if (call.phase == CallPhase::Calling) return {StationState::Calling, with, waiting};
    if (call.phase == CallPhase::Connected) return {StationState::InContact, with, {}};
    if (call.answers) return {StationState::Calling, with, {}};
    if (!waiting.empty()) return {StationState::Listening, "Listening", waiting};
    return {StationState::Listening, "Listening",
            snapshot.frequency ? channelText(snapshot.frequency->reading) : std::string{}};
}

std::string signalText(const rx::HeardSignal& signal) {
    if (!signal.frequency_hz) return kindText(signal.kind);
    std::string text = numberText(*signal.frequency_hz, 0) + " Hz";
    if (signal.over_noise_db)
        text += ", " + numberText(*signal.over_noise_db, 0) + " dB over the noise";
    return text;
}

std::string channelText(const rx::ChannelReading& reading) {
    if (reading.use == rx::ChannelUse::Clear) return "No Signal Heard";
    if (reading.use == rx::ChannelUse::Unknown) return {};
    if (!reading.signal) return "Channel Busy";
    const rx::HeardSignal& signal = *reading.signal;
    const std::string what = signal.frequency_hz ? signalText(signal) : sourceText(signal.kind);
    return what.empty() ? "Channel Busy" : "Channel Busy: " + what;
}

std::string waitingText(const StationSnapshot& snapshot) {
    if (snapshot.waits_for_radio) return "Waiting for Radio";
    if (snapshot.call_waits) {
        const std::optional<double>& left = snapshot.call_waits->left_s;
        return "Closing Previous Call" +
               (left ? ", " + numberText(std::ceil(*left), 0) + " s" : "");
    }
    if (!snapshot.frequency || !snapshot.frequency->waiting_s) return {};
    const std::string what = snapshot.call.phase == CallPhase::Idle ? "Station ID Pending: " : "";
    if (snapshot.frequency->reading.use != rx::ChannelUse::Busy) return what + kCheckingChannel;
    return what + "Channel Busy, " + numberText(*snapshot.frequency->waiting_s, 0) + " s";
}

std::string inputChannelText(int channel) {
    if (channel == 0) return "Mix";
    if (channel == 1) return "Left";
    if (channel == 2) return "Right";
    return "Channel " + std::to_string(channel);
}

std::string answeringText(session::Answering answering) {
    switch (answering) {
        case session::Answering::Off:
            return "Do Not Answer";
        case session::Answering::Ask:
            return "Ask First";
        case session::Answering::Automatic:
            return "Auto-Answer";
    }
    return "?";
}

std::string recordingText(const StationSnapshot& snapshot) {
    if (snapshot.recording_failed) return "Recording stopped: folder not writable";
    if (!snapshot.recording) return {};
    if (snapshot.recording_lost_s <= 0.0) return "Recording";
    return "Recording, " + numberText(snapshot.recording_lost_s, 1) + " s lost: disk too slow";
}

std::string keyingText(audio::PttKind kind) {
    switch (kind) {
        case audio::PttKind::Vox:
            return "VOX";
        case audio::PttKind::SerialRts:
            return "RTS";
        case audio::PttKind::SerialDtr:
            return "DTR";
        case audio::PttKind::Cat:
            return "CAT";
    }
    return "?";
}

std::string callerText(const Caller& caller) {
    std::string text;
    if (caller.snr_db) text = "SNR " + numberText(*caller.snr_db, 0) + " dB, ";
    text += caller.band == Band::Narrow ? "500 Hz, " : "2.8 kHz, ";
    if (caller.accepted) return text + "accepted, answering at the next call";
    if (caller.seconds_left < 1.0) return text + "less than 1 s left";
    return text + numberText(caller.seconds_left, 0) + " s left";
}

std::string rungText(RungCode code) {
    const Rung* rung = rungOfCode(code);
    if (rung == nullptr) return "none";
    return (isOfdm(*rung) ? "OFDM " : "Robust ") + std::string(modulationText(rung->modulation)) +
           ", rate " + rateText(rung->rate);
}

std::string shortRungText(RungCode code) {
    const Rung* rung = rungOfCode(code);
    if (rung == nullptr) return "none";
    return modulationText(rung->modulation) + (" " + rateText(rung->rate));
}

std::string memberText(const engine::MemberPoints& member) {
    std::string text = modulationText(member.modulation);
    if (std::isfinite(member.evm_db)) text += ", EVM " + numberText(member.evm_db, 0) + " dB";
    return text + (member.decoded ? ", decoded" : ", not decoded");
}

std::string noMemberText(const CallStatus& call, bool hears) {
    const Rung* const rung = call.rung ? rungOfCode(*call.rung) : nullptr;
    if (rung != nullptr && isOfdm(*rung)) return "No signal";
    return hears ? "Not OFDM" : "";
}

std::string speedText(const Speed& speed) {
    if (speed.measured_bps) return numberText(*speed.measured_bps, 0) + " bps";
    return speed.rung_bps ? "up to " + numberText(*speed.rung_bps, 0) + " bps" : "";
}

std::string soundText(const StationSnapshot& snapshot) {
    if (snapshot.capture == snapshot.playback) return snapshot.capture;
    return "Input: " + snapshot.capture + "\nOutput: " + snapshot.playback;
}

std::string sizeText(std::size_t bytes) {
    if (bytes == 1) return "1 byte";
    if (bytes < 1000) return std::to_string(bytes) + " bytes";
    return numberText(static_cast<double>(bytes) / 1000.0, 1) + " kB";
}

std::string timeText(std::chrono::system_clock::time_point at) {
    return clockText(at).substr(0, 5);
}

std::string clockText(std::chrono::system_clock::time_point at) {
    using namespace std::chrono;
    const hh_mm_ss time{floor<seconds>(at - floor<days>(at))};
    std::array<char, 16> text{};
    static_cast<void>(std::snprintf(
        text.data(), text.size(), "%02d:%02d:%02d", static_cast<int>(time.hours().count()),
        static_cast<int>(time.minutes().count()), static_cast<int>(time.seconds().count())));
    return text.data();
}

std::string dateText(std::chrono::system_clock::time_point at) {
    using namespace std::chrono;
    const year_month_day date{floor<days>(at)};
    std::array<char, 24> text{};
    static_cast<void>(
        std::snprintf(text.data(), text.size(), "%04d-%02u-%02u ", static_cast<int>(date.year()),
                      static_cast<unsigned>(date.month()), static_cast<unsigned>(date.day())));
    return text.data() + clockText(at);
}

std::string numberText(double value, int decimals, bool signed_value) {
    const double unit = std::pow(10.0, -decimals);
    // What rounds to nothing has no sign of its own.
    if (std::abs(value) < 0.5 * unit) value = 0.0;
    std::array<char, 64> text{};
    static_cast<void>(
        std::snprintf(text.data(), text.size(), signed_value ? "%+.*f" : "%.*f", decimals, value));
    return text.data();
}

std::string sentence(std::string text) {
    if (text.empty()) return text;
    if (text.front() >= 'a' && text.front() <= 'z')
        text.front() = static_cast<char>(text.front() - 'a' + 'A');
    if (text.back() != '.') text += '.';
    return text;
}

std::string durationText(double seconds) {
    constexpr double kMinute = 60.0;
    constexpr double kHour = 60.0 * kMinute;
    if (seconds < 10.0) return "less than 10 s";
    if (seconds < 0.95 * kMinute) return "about " + numberText(seconds / 10.0, 0) + "0 s";
    if (seconds < 1.5 * kHour) return "about " + numberText(seconds / kMinute, 0) + " min";
    return "about " + numberText(seconds / kHour, 0) + " h";
}

std::string forecastText(const std::string& peer, const Forecast& forecast) {
    if (!forecast.snr_db) return "Transfer time unknown";
    if (!forecast.time) return "Signal from " + peer + " too weak for data";
    return "Transfer time: " + durationText(forecast.time->setup_s + forecast.time->data_s);
}

std::string transferText(const engine::TransferProgress& transfer) {
    const std::string whole = transfer.total ? " of " + sizeText(*transfer.total) : "";
    if (transfer.sending)
        return transfer.done == 0 ? "Sending, not yet confirmed"
                                  : "Confirmed: " + sizeText(transfer.done) + whole;
    if (transfer.done == 0) return "Receiving";
    return "Receiving: " + sizeText(transfer.done) + whole;
}

std::optional<double> partDone(const engine::TransferProgress& transfer) {
    if (transfer.done == 0 || !transfer.total || *transfer.total == 0) return std::nullopt;
    return static_cast<double>(transfer.done) / static_cast<double>(*transfer.total);
}

std::string queuedText(std::size_t next_call, std::size_t later) {
    if (next_call == 0) return {};
    std::string text = "Queued: " + std::to_string(next_call) + " for the next call";
    if (later != 0) text += ", " + std::to_string(later) + " for later";
    return text;
}

std::string progressText(const LogEntry& entry) {
    switch (entry.progress) {
        case Progress::Queued:
            return "Queued";
        case Progress::Sending:
            return "Sending";
        case Progress::Delivered:
            return entry.direction == Direction::Sent ? "Delivered" : "Received";
        case Progress::Failed:
            return entry.why.empty() ? "Failed" : "Failed: " + entry.why;
    }
    return "?";
}

std::string summaryText(const LogEntry& entry, std::size_t limit) {
    return summaryText(entry.content, entry.bytes, limit);
}

std::string summaryText(const link::ItemMetadata& content, std::span<const std::uint8_t> bytes,
                        std::size_t limit) {
    std::string text;
    if (content.type == link::ContentType::Message) {
        const auto shown = bytes.first(std::min(bytes.size(), limit + 1));
        text.assign(shown.begin(), shown.end());
    } else {
        text = content.name.empty() ? "Data" : content.name;
    }
    std::ranges::replace_if(
        text, [](char c) { return static_cast<unsigned char>(c) < 0x20U || c == '\x7F'; }, ' ');
    return cutText(text, limit);
}

std::string cutText(const std::string& text, std::size_t limit) {
    if (text.size() <= limit) return text;
    std::size_t end = limit;
    while (end > 0 && continues(text[end]))
        --end;
    return text.substr(0, end) + "...";
}

}  // namespace ultra::app
