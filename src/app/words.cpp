#include "app/words.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

namespace ultra::app {

namespace {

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

std::string onLine(const char* doing, const std::string& peer) {
    return std::string(doing) + (peer.empty() ? "a station not known by name" : peer);
}

const char* whenCalled(session::Answering answering) {
    switch (answering) {
        case session::Answering::Off:
            return "Does not answer calls";
        case session::Answering::Ask:
            return "Asks you before it answers a call";
        case session::Answering::Automatic:
            return "Answers a station that calls";
    }
    return "";
}

// A byte inside a UTF-8 character, not its first.
bool continues(char byte) {
    return (static_cast<unsigned char>(byte) & 0xC0U) == 0x80U;
}

}  // namespace

Headline headlineOf(const StationSnapshot& snapshot, session::Answering answering) {
    const CallStatus& call = snapshot.call;
    if (snapshot.power == Power::Off) return {StationState::Off, "Off", {}};
    if (snapshot.power == Power::Connecting)
        return {StationState::Connecting, "Connecting to the radio", "This can take some seconds"};
    if (snapshot.power == Power::Testing)
        return {StationState::Testing, "Testing the radio", "It transmits for a moment"};
    std::string with;
    if (call.phase == CallPhase::Calling) with = onLine("Calling ", call.peer);
    if (call.phase == CallPhase::Connected) with = onLine("In contact with ", call.peer);
    const bool stopping = snapshot.power == Power::Stopping;
    if (snapshot.transmitting)
        return {StationState::Transmitting, "TRANSMITTING",
                stopping ? "The station stops after its last transmission" : with};
    if (stopping)
        return {StationState::Stopping, "Stopping", "Ending the call and its last transmission"};
    if (call.phase == CallPhase::Calling)
        return {StationState::Calling, with,
                snapshot.waits_for_radio ? "Waiting for the radio to finish its last command" : ""};
    if (call.phase == CallPhase::Connected) return {StationState::InContact, with, {}};
    return {StationState::Listening, "Listening", whenCalled(answering)};
}

std::string answeringText(session::Answering answering) {
    switch (answering) {
        case session::Answering::Off:
            return "Answer no calls";
        case session::Answering::Ask:
            return "Ask me first";
        case session::Answering::Automatic:
            return "Answer calls";
    }
    return "?";
}

std::string recordingText(const StationSnapshot& snapshot) {
    if (snapshot.recording_failed) return "Recording stopped: its folder takes no more";
    if (!snapshot.recording) return {};
    if (snapshot.recording_lost_s <= 0.0) return "Recording";
    return "Recording, " + numberText(snapshot.recording_lost_s, 1) +
           " s missing: the disk is slow";
}

std::string keyingText(audio::PttKind kind) {
    switch (kind) {
        case audio::PttKind::Vox:
            return "Its VOX";
        case audio::PttKind::SerialRts:
            return "Serial port, RTS";
        case audio::PttKind::SerialDtr:
            return "Serial port, DTR";
        case audio::PttKind::Cat:
            return "CAT (its own command)";
    }
    return "?";
}

std::string callerText(const Caller& caller) {
    std::string text;
    if (caller.snr_db) text = "SNR " + numberText(*caller.snr_db, 0) + " dB, ";
    text += caller.band == Band::Narrow ? "500 Hz. " : "2.8 kHz. ";
    if (caller.accepted) return text + "Accepted: answered when it calls again";
    if (caller.seconds_left < 1.0) return text + "It may call again at any moment";
    return text + "At least " + numberText(caller.seconds_left, 0) + " s left to accept";
}

std::string rungText(RungCode code) {
    const Rung* rung = rungOfCode(code);
    if (rung == nullptr) return "none";
    return (isOfdm(*rung) ? "OFDM " : "Robust ") + std::string(modulationText(rung->modulation)) +
           ", rate " + std::to_string(rung->rate.numerator) + "/" +
           std::to_string(rung->rate.denominator);
}

std::string memberText(const engine::MemberPoints& member) {
    std::string text = modulationText(member.modulation);
    if (std::isfinite(member.evm_db)) text += ", error " + numberText(member.evm_db, 0) + " dB";
    return text + (member.decoded ? ", decoded" : ", not decoded");
}

std::string soundText(const StationSnapshot& snapshot) {
    if (snapshot.capture == snapshot.playback) return snapshot.capture;
    return "In: " + snapshot.capture + "\nOut: " + snapshot.playback;
}

std::string sizeText(std::size_t bytes) {
    if (bytes == 1) return "1 byte";
    if (bytes < 1000) return std::to_string(bytes) + " bytes";
    return numberText(static_cast<double>(bytes) / 1000.0, 1) + " kB";
}

std::string timeText(std::chrono::system_clock::time_point at) {
    using namespace std::chrono;
    const auto day = floor<days>(at);
    const hh_mm_ss time{floor<minutes>(at - day)};
    std::array<char, 16> text{};
    static_cast<void>(std::snprintf(text.data(), text.size(), "%02d:%02d",
                                    static_cast<int>(time.hours().count()),
                                    static_cast<int>(time.minutes().count())));
    return text.data();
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
    if (!forecast.snr_db) return "Not known how long: " + peer + " was not heard yet";
    if (!forecast.time) return peer + " was last heard too weak for data";
    return "Should take " + durationText(forecast.time->setup_s + forecast.time->data_s);
}

std::string transferText(const engine::TransferProgress& transfer) {
    const std::string whole = transfer.total ? " of " + sizeText(*transfer.total) : "";
    if (transfer.sending)
        return transfer.done == 0 ? "Sending, waiting for the first receipt"
                                  : "Confirmed: " + sizeText(transfer.done) + whole;
    if (transfer.done == 0) return "Receiving, nothing whole yet";
    return "Receiving: " + sizeText(transfer.done) + (whole.empty() ? " so far" : whole);
}

std::optional<double> partDone(const engine::TransferProgress& transfer) {
    if (transfer.done == 0 || !transfer.total || *transfer.total == 0) return std::nullopt;
    return static_cast<double>(transfer.done) / static_cast<double>(*transfer.total);
}

std::string queuedText(std::size_t next_call, std::size_t later) {
    if (next_call == 0) return {};
    std::string text = std::to_string(next_call) + (next_call == 1 ? " item goes" : " items go") +
                       " with the next call";
    if (later != 0) text += ", " + std::to_string(later) + " with a later one";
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
    std::string text;
    if (entry.content.type == link::ContentType::Message)
        text.assign(entry.bytes.begin(), entry.bytes.begin() + static_cast<std::ptrdiff_t>(std::min(
                                                                   entry.bytes.size(), limit + 1)));
    else
        text = entry.content.name.empty() ? "Data" : entry.content.name;
    std::ranges::replace_if(
        text, [](char c) { return static_cast<unsigned char>(c) < 0x20U; }, ' ');
    if (text.size() <= limit) return text;
    std::size_t end = limit;
    while (end > 0 && continues(text[end]))
        --end;
    return text.substr(0, end) + "...";
}

}  // namespace ultra::app
