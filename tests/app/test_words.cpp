// What a frontend shows of a station: its state, its log, its readings.

#include <chrono>
#include <string>

#include "app/words.hpp"
#include "check.hpp"

namespace ultra::app {

namespace {

StationSnapshot stationThat(Power power, CallPhase phase, bool transmitting = false) {
    StationSnapshot snapshot;
    snapshot.power = power;
    snapshot.call.phase = phase;
    snapshot.call.peer = phase == CallPhase::Idle ? "" : "W1AW";
    snapshot.transmitting = transmitting;
    return snapshot;
}

LogEntry entryOf(const std::string& text) {
    LogEntry entry;
    entry.bytes.assign(text.begin(), text.end());
    return entry;
}

}  // namespace

ULTRA_TEST(aStationsHeadlineIsWhatItDoesNow) {
    constexpr auto kAnswers = session::Answering::Automatic;
    CHECK(headlineOf(stationThat(Power::Off, CallPhase::Idle), kAnswers).state ==
          StationState::Off);
    const Headline listening =
        headlineOf(stationThat(Power::On, CallPhase::Idle), session::Answering::Off);
    CHECK(listening.state == StationState::Listening &&
          listening.detail == "Does not answer calls");
    CHECK(headlineOf(stationThat(Power::On, CallPhase::Idle), session::Answering::Ask).detail ==
          "Asks you before it answers a call");
    CHECK(headlineOf(stationThat(Power::On, CallPhase::Calling), kAnswers).text == "Calling W1AW");
    const Headline contact = headlineOf(stationThat(Power::On, CallPhase::Connected), kAnswers);
    CHECK(contact.state == StationState::InContact && contact.text == "In contact with W1AW");
    // On the air comes before all else, and says with whom.
    const Headline keyed = headlineOf(stationThat(Power::On, CallPhase::Connected, true), kAnswers);
    CHECK(keyed.state == StationState::Transmitting && keyed.detail == contact.text);
    CHECK(headlineOf(stationThat(Power::Stopping, CallPhase::Connected, true), kAnswers).state ==
          StationState::Transmitting);
    CHECK(headlineOf(stationThat(Power::Stopping, CallPhase::Connected), kAnswers).state ==
          StationState::Stopping);
    StationSnapshot unnamed = stationThat(Power::On, CallPhase::Connected);
    unnamed.call.peer.clear();
    CHECK(headlineOf(unnamed, kAnswers).text == "In contact with a station not known by name");
}

ULTRA_TEST(theFrequencyIsNeverCalledFree) {
    constexpr auto kAnswers = session::Answering::Automatic;
    rx::ChannelReading clear;
    clear.use = rx::ChannelUse::Clear;
    CHECK(heardText({}).empty() && heardText(clear) == "nothing heard");
    rx::ChannelReading busy;
    busy.use = rx::ChannelUse::Busy;
    busy.signal = rx::HeardSignal{
        .kind = rx::ChannelSignal::Line, .frequency_hz = 1450.2, .over_noise_db = 12.1};
    CHECK(heardText(busy) == "in use, 1450 Hz, 12 dB over the noise");
    StationSnapshot calling = stationThat(Power::On, CallPhase::Calling);
    CHECK(waitingText(calling).empty());
    calling.frequency = {.reading = busy, .waiting_s = 8.0};
    CHECK(waitingText(calling) ==
          "Waiting: the frequency is in use, 1450 Hz, 12 dB over the noise, for 8 s");
    calling.frequency = {.reading = clear, .waiting_s = 9.0};
    CHECK(headlineOf(calling, kAnswers).detail == "Waiting: it listens a moment longer");
    // In no call it is the ID that waits, and a signal may have no frequency of its own.
    busy.signal =
        rx::HeardSignal{.kind = rx::ChannelSignal::Ofdm, .frequency_hz = {}, .over_noise_db = {}};
    StationSnapshot owing = stationThat(Power::On, CallPhase::Idle);
    owing.frequency = {.reading = busy, .waiting_s = 3.0};
    CHECK(headlineOf(owing, kAnswers).detail ==
          "The station ID waits: the frequency is in use, another modem like this one, for 3 s");
}

ULTRA_TEST(aRecordingSaysWhatItLacks) {
    StationSnapshot snapshot;
    CHECK(recordingText(snapshot).empty());
    snapshot.recording = true;
    CHECK(recordingText(snapshot) == "Recording");
    snapshot.recording_lost_s = 1.25;
    CHECK(recordingText(snapshot).starts_with("Recording, 1."));
    snapshot.recording_failed = true;
    CHECK(recordingText(snapshot).starts_with("Recording stopped"));
}

ULTRA_TEST(aRungReadsAsItsWaveformAndRate) {
    CHECK(rungText(RungCode{1}) == "Robust spread spectrum, rate 3/14");
    CHECK(rungText(RungCode{9}) == "OFDM 16QAM, rate 2/3");
    CHECK(rungText(kNoRung) == "none");
}

ULTRA_TEST(sizesTimesAndNumbersReadPlainly) {
    CHECK(sizeText(1) == "1 byte" && sizeText(999) == "999 bytes" && sizeText(14'200) == "14.2 kB");
    using namespace std::chrono;
    CHECK(timeText(system_clock::time_point(hours(24 * 365) + minutes(7 * 60 + 5) + seconds(59))) ==
          "07:05");
    CHECK(numberText(3.14159, 1, true) == "+3.1" && numberText(-2.0, 0) == "-2");
    CHECK(numberText(-0.04, 1) == "0.0" && numberText(-0.06, 1) == "-0.1");
    CHECK(sentence("the station is off") == "The station is off." && sentence("").empty());
}

ULTRA_TEST(aMemberTellsHowItWasReceived) {
    engine::MemberPoints member;
    member.modulation = Modulation::Qam16;
    CHECK(memberText(member) == "16QAM, not decoded");
    member.evm_db = -17.6;
    member.decoded = true;
    CHECK(memberText(member) == "16QAM, error -18 dB, decoded");
}

ULTRA_TEST(anEmptyConstellationSaysWhy) {
    CHECK(noMemberText({}, true) == "Not OFDM" && noMemberText({}, false).empty());
    CallStatus call;
    call.rung = RungCode{1};
    CHECK(noMemberText(call, true) == "Not OFDM" && noMemberText(call, false).empty());
    call.rung = RungCode{9};
    CHECK(noMemberText(call, true) == "Nothing\nreceived now");
    CHECK(noMemberText(call, false) == "Nothing\nreceived now");
}

ULTRA_TEST(theSoundCardsAreNamedOnceOrEachOnItsLine) {
    StationSnapshot on = stationThat(Power::On, CallPhase::Idle);
    on.capture = on.playback = "USB Audio CODEC";
    CHECK(soundText(on) == "USB Audio CODEC");
    on.playback = "Speakers (USB Audio CODEC)";
    CHECK(soundText(on) == "In: USB Audio CODEC\nOut: Speakers (USB Audio CODEC)");
}

ULTRA_TEST(aSummaryIsOneLineCutBetweenCharacters) {
    CHECK(summaryText(entryOf("two\nlines"), 40) == "two lines");
    // The cut falls inside the accented letter's two bytes: the letter goes whole.
    CHECK(summaryText(entryOf("caf\xC3\xA9 noir"), 4) == "caf...");
    CHECK(summaryText(entryOf("caf\xC3\xA9 noir"), 5) == "caf\xC3\xA9...");
    LogEntry file = entryOf("bytes");
    file.content = {.type = link::ContentType::File, .name = "log.txt"};
    CHECK(summaryText(file, 40) == "log.txt");
}

ULTRA_TEST(anEntryTellsHowItEnded) {
    LogEntry entry = entryOf("hello");
    entry.progress = Progress::Delivered;
    CHECK(progressText(entry) == "Delivered");
    entry.direction = Direction::Received;
    CHECK(progressText(entry) == "Received");
    entry.progress = Progress::Failed;
    entry.why = "too little got through";
    CHECK(progressText(entry) == "Failed: too little got through");
}

}  // namespace ultra::app
