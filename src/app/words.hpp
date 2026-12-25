#pragma once

// What a station's state and its log say in an operator's words and units: every frontend shows
// them alike.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>

#include "app/contact_log.hpp"
#include "app/station_controller.hpp"
#include "base/rung.hpp"

namespace ultra::app {

enum class StationState : std::uint8_t {
    Off,
    Connecting,  // to its radio
    Testing,     // its radio
    Listening,
    Calling,
    InContact,
    Transmitting,  // whatever else it is doing
    Stopping,
};

struct Headline {
    StationState state;
    std::string text;    // the state, and the station it concerns
    std::string detail;  // what goes with it; empty: nothing
};

Headline headlineOf(const StationSnapshot& snapshot, session::Answering answering);

// "1450 Hz, 12 dB over the noise", or what fills the band: "a voice or keying".
std::string signalText(const rx::HeardSignal& signal);
// "in use, 1450 Hz, 12 dB over the noise", or that nothing is heard, which never means that the
// frequency is free; empty before there is a verdict.
std::string heardText(const rx::ChannelReading& reading);
// What the station holds back and for how long: "Waiting: the frequency is in use, 1450 Hz, 12 dB
// over the noise, for 8 s"; empty when it holds nothing back.
std::string waitingText(const StationSnapshot& snapshot);

// Which channels of the sound input are heard (OperatorSettings::input_channel): "Left (channel
// 1)".
std::string inputChannelText(int channel);
// The operator's choice: "Answer calls".
std::string answeringText(session::Answering answering);
// What of the recording the operator should know: it runs, it has gaps, it stopped; else empty.
std::string recordingText(const StationSnapshot& snapshot);
// What keys the radio: "Serial port, RTS".
std::string keyingText(audio::PttKind kind);
// How a caller is heard and how long there is to accept it.
std::string callerText(const Caller& caller);
// "16QAM"; "2/3".
const char* modulationText(Modulation modulation);
std::string rateText(const CodeRate& rate);
// "OFDM 16QAM, rate 2/3".
std::string rungText(RungCode rung);
// "16QAM 2/3".
std::string shortRungText(RungCode rung);
// An OFDM member as it was received: "16QAM, error -18 dB, decoded". The error is its symbols'
// power off their ideal points against those points' own; left out where it was not measured.
std::string memberText(const engine::MemberPoints& member);
// What stands in the constellation's place while there is no member to show; `hears`: the radio
// does now. Short lines, for a small square; empty: nothing to say.
std::string noMemberText(const CallStatus& call, bool hears);
// The sound cards in use, each on a line of its own where they are two.
std::string soundText(const StationSnapshot& snapshot);
// "820 bytes", "14.2 kB".
std::string sizeText(std::size_t bytes);
// "14:05", UTC.
std::string timeText(std::chrono::system_clock::time_point at);
// "14:05:07", and the same behind its date, the year first.
std::string clockText(std::chrono::system_clock::time_point at);
std::string dateText(std::chrono::system_clock::time_point at);
// `value` with `decimals` digits after the point, and its sign when `signed_value`.
std::string numberText(double value, int decimals, bool signed_value = false);

// `text`, one of the app layer's reasons or notices, as a sentence: "The station is off.".
std::string sentence(std::string text);

// "about 2 min", for a time ahead.
std::string durationText(double seconds);
// How long the next call to `peer` should take, or why that is not known.
std::string forecastText(const std::string& peer, const Forecast& forecast);
// "Confirmed: 1.2 kB of 5.0 kB".
std::string transferText(const engine::TransferProgress& transfer);
// The part of it that is done, for a bar; none before there is any, or without a size.
std::optional<double> partDone(const engine::TransferProgress& transfer);

// "2 items go with the next call, 1 with a later one"; empty when there are none.
std::string queuedText(std::size_t next_call, std::size_t later);

std::string progressText(const LogEntry& entry);
// A message's text or a file's name on one line, cut to `limit` bytes at a character's edge.
std::string summaryText(const LogEntry& entry, std::size_t limit);
std::string summaryText(const link::ItemMetadata& content, std::span<const std::uint8_t> bytes,
                        std::size_t limit);

}  // namespace ultra::app
