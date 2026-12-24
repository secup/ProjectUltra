#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <latch>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#if !defined(_WIN32)
#include <csignal>
#include <sys/resource.h>
#endif

#include "audio/wav_file.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "engine/recording.hpp"
#include "engine/station_settings.hpp"
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"
#include "tx/control_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

namespace {

// Concurrent test runs on a builder must never open the same output for writing.
std::filesystem::path scratchDirectory() {
    const auto root = std::filesystem::temp_directory_path();
    for (std::size_t i = 0;; ++i) {
        const auto dir = root / ("ultra_recording_" + std::to_string(i));
        if (std::filesystem::create_directory(dir)) return dir;
    }
}

struct ScratchWav {
    const std::filesystem::path dir = scratchDirectory();
    const std::filesystem::path path = dir / "ident.wav";

    ~ScratchWav() {
        std::error_code error;
        std::filesystem::remove(path, error);
        std::filesystem::remove(dir, error);
    }
};

void checkIdent(const RecordedFrame& frame, const IdentRecording& sent, SampleTime start) {
    CHECK(frame.event.kind == rx::RxEventKind::FrameDecoded);
    CHECK(frame.event.evidence.band == sent.band);
    // With no channel, the fractional chirp fit can round down one sample.
    CHECK(std::abs(frame.event.evidence.start - start) <= 1);
    CHECK(frame.event.evidence.start >= 0);
    CHECK(frame.event.evidence.channel_snr_db > 0.0);
    CHECK(frame.control.has_value());
    if (!frame.control) return;
    const auto* ident = std::get_if<wire::Ident>(&frame.control->body);
    CHECK(ident != nullptr);
    if (!ident) return;
    CHECK(ident->station == wire::makeCallsign(sent.station));
    CHECK(frame.control->from == wire::hashCallsign(ident->station));
    CHECK(ident->peer == (sent.peer ? wire::makeCallsign(*sent.peer) : std::nullopt));
    const auto to = ident->peer ? wire::hashCallsign(*ident->peer) : wire::kEveryStation;
    CHECK(frame.control->to == to);
    CHECK(!frame.sender);
}

constexpr RecordingCall kCall{"ve2abc-10", "w1aw"};

wire::Callsign fixtureName(std::string_view text) {
    const auto station = wire::makeCallsign(text);
    CHECK(station.has_value());
    return station.value_or(wire::Callsign{});
}

// The station's transmitter supplies the actual codes, chirps and time between frames.
struct Exchange {
    wire::Callsign caller = fixtureName(kCall.caller);
    wire::Callsign callee = fixtureName(kCall.callee);
    tx::TxJob job{};

    void add(bool reply, wire::FrameBody body, std::optional<wire::ControlCode> code = {}) {
        const auto from = wire::hashCallsign(reply ? callee : caller);
        const auto to = wire::hashCallsign(reply ? caller : callee);
        const wire::ControlFrame frame{7, from, to, body};
        auto encoded =
            tx::controlTxFrame(frame, tx::kControlModulation, code, wire::callsignKey(callee));
        CHECK(encoded.has_value());
        if (encoded) job.frames.push_back(std::move(*encoded));
    }

    void write(const ScratchWav& file, Band band) {
        job.band = band;
        CHECK(
            audio::writeWav(file.path, {.sample_rate_hz = kSampleRateHz,
                                        .samples = tx::renderJob(job, StationSettings{}.peak, 0)}));
    }
};

template <typename Body>
void checkControl(const RecordedFrame& frame, const wire::Callsign& sender, Band band) {
    CHECK(frame.event.kind == rx::RxEventKind::FrameDecoded);
    CHECK(frame.event.evidence.band == band);
    CHECK(frame.control && frame.control->seq == 7);
    CHECK(frame.control && std::holds_alternative<Body>(frame.control->body));
    CHECK(frame.sender == sender);
}

void writeStereo(const ScratchWav& file, std::span<const float> samples) {
    audio::WavWriter writer(file.path, 2, kSampleRateHz);
    CHECK(writer.append(samples) && writer.sync());
}

}  // namespace

// Nothing before the first chirp or after the last tail. The file has the station's exact
// frame length, and the reader drains its filters on both bands.
ULTRA_TEST(anIdentFillsTheRecording) {
    const ScratchWav file;
    std::string error;
    for (const Band band : kBands) {
        const IdentRecording sent{.band = band, .station = "ve2abc-10"};
        CHECK(writeIdent(file.path, sent, error));
        const auto wav = audio::readWav(file.path, 0, error);
        CHECK(wav && wav->sample_rate_hz == kSampleRateHz);
        const auto code = tx::controlCode(tx::kControlModulation, wire::kLongContentBytes);
        const auto length = tx::robustFrameSamples(band, tx::kControlModulation, code.air_bits);
        CHECK(wav && static_cast<SampleTime>(wav->samples.size()) == length);
        const auto heard = readRecording(file.path, 0, error);
        CHECK(heard && heard->size() == 1);
        if (heard && !heard->empty()) {
            checkIdent(heard->front(), sent, 0);
            CHECK(heard->front().event.evidence.end <= length);
        }
    }
}

ULTRA_TEST(onlyOneIdentExportCanClaimAName) {
    const ScratchWav file;
    const IdentRecording first{.band = Band::Wide, .station = "VE2ABC"};
    const IdentRecording second{.band = Band::Narrow, .station = "K1ABC"};
    std::latch ready(2);
    const auto save = [&](const IdentRecording& ident, std::string& error) {
        ready.arrive_and_wait();
        return writeIdent(file.path, ident, error, ExistingRecording::Refuse);
    };
    std::string left_error;
    std::string right_error;
    bool left = false;
    std::thread other([&] { left = save(first, left_error); });
    const bool right = save(second, right_error);
    other.join();
    CHECK(left != right);
    CHECK(left_error.empty() == left);
    CHECK(right_error.empty() == right);
    std::string error;
    CHECK(!writeIdent(file.path, left ? second : first, error, ExistingRecording::Refuse));
    CHECK(!error.empty());
    const auto heard = readRecording(file.path, 0, error);
    CHECK(heard && heard->size() == 1);
    if (heard && heard->size() == 1) checkIdent(heard->front(), left ? first : second, 0);
}

#if !defined(_WIN32)
// A file size limit can fail either the write itself or the buffered tail at close.
ULTRA_TEST(aFailedWavExportReleasesItsName) {
    const ScratchWav file;
    const audio::WavAudio wav{.sample_rate_hz = kSampleRateHz, .samples = {0.25F}};
    rlimit before{};
    const bool read = getrlimit(RLIMIT_FSIZE, &before) == 0;
    CHECK(read);
    if (!read) return;
    auto small = before;
    small.rlim_cur = 1;
    auto* const previous = std::signal(SIGXFSZ, SIG_IGN);
    CHECK(previous != SIG_ERR);
    if (previous == SIG_ERR) return;
    std::string error;
    const bool limited = setrlimit(RLIMIT_FSIZE, &small) == 0;
    const bool saved = limited && audio::createWav(file.path, wav, error);
    const bool restored = setrlimit(RLIMIT_FSIZE, &before) == 0;
    std::signal(SIGXFSZ, previous);
    CHECK(limited && restored);
    CHECK(!saved && error == "could not write WAV file");
    CHECK(!std::filesystem::exists(file.path));
    CHECK(audio::createWav(file.path, wav, error));
}
#endif

ULTRA_TEST(aRecordingCutAfterTheChirpKeepsTheFailedRead) {
    const ScratchWav file;
    const IdentRecording sent{.band = Band::Wide, .station = "VE2ABC", .peer = "K1ABC"};
    std::string error;
    CHECK(writeIdent(file.path, sent, error));
    auto wav = audio::readWav(file.path, 0, error);
    CHECK(wav.has_value());
    if (!wav) return;
    const auto chirp = 2 * sync::sweepSpacingSamples(sync::chirpOf(sent.band));
    wav->samples.resize(static_cast<std::size_t>(chirp));
    CHECK(audio::writeWav(file.path, *wav));
    const auto heard = readRecording(file.path, 0, error);
    CHECK(heard && heard->size() == 1);
    if (!heard || heard->empty()) return;
    CHECK(!heard->front().control);
    CHECK(heard->front().event.kind == rx::RxEventKind::FrameFailed);
}

// The second band in kBands goes first. The second Ident starts as soon as the first tail ends.
ULTRA_TEST(twoConsecutiveIdentsHaveFileTimesAndNames) {
    const ScratchWav file;
    const IdentRecording first{.band = Band::Narrow, .station = "VE2ABC", .peer = "K1ABC-15"};
    const IdentRecording second{.band = Band::Wide, .station = "k1abc-15", .peer = "ve2abc"};
    std::string error;
    CHECK(writeIdent(file.path, first, error));
    auto both = audio::readWav(file.path, 0, error);
    CHECK(writeIdent(file.path, second, error));
    const auto tail = audio::readWav(file.path, 0, error);
    CHECK(both && tail);
    if (!both || !tail) return;
    const auto start = static_cast<SampleTime>(both->samples.size());
    both->samples.insert(both->samples.end(), tail->samples.begin(), tail->samples.end());
    CHECK(audio::writeWav(file.path, *both));
    const auto heard = readRecording(file.path, 0, error);
    CHECK(heard && heard->size() == 2);
    if (!heard || heard->size() != 2) return;
    checkIdent(heard->front(), first, 0);
    checkIdent(heard->back(), second, start);
}

ULTRA_TEST(recordingErrorsAreDistinctFromSilence) {
    const ScratchWav file;
    std::string error;
    CHECK(!writeIdent(file.path, {.band = Band::Wide, .station = "AB"}, error));
    CHECK(!error.empty());
    CHECK(!writeIdent(file.path, {.band = Band::Wide, .station = "K1ABC", .peer = "k1abc"}, error));
    CHECK(!writeIdent(file.path, {.band = Band::Wide, .station = "K1ABC", .peer = "AB"}, error));
    CHECK(!std::filesystem::exists(file.path));
    CHECK(!readRecording(file.path, 0, error));
    CHECK(!error.empty());
    CHECK(audio::writeWav(file.path, {.sample_rate_hz = 44100.0, .samples = {0.0F}}));
    CHECK(!readRecording(file.path, 0, error));
    CHECK(error.find("48 kHz") != std::string::npos);
    CHECK(audio::writeWav(file.path, {.sample_rate_hz = kSampleRateHz, .samples = {0.0F}}));
    CHECK(!readRecording(file.path, 1, error));
    CHECK(error == "no such channel");
    const auto quiet = readRecording(file.path, 0, error);
    CHECK(quiet && quiet->empty());
    CHECK(error.empty());
}

ULTRA_TEST(aRecordingNamesEachEndOfTheCallOnEitherBand) {
    const ScratchWav file;
    Exchange call;
    call.add(false, wire::Connect{call.caller, robustWaveformMask(), kNoRung, 0, 100});
    call.add(true, wire::ConnectAck{call.callee, RungCode{1}, 1, 0.0F,
                                    wire::ChannelVerdict::Unmeasured, 100});
    call.add(false, wire::Disconnect{});
    std::string error;
    for (const Band band : kBands) {
        call.write(file, band);
        const auto heard = readRecording(file.path, 0, error, kCall);
        CHECK(heard && heard->size() == 3 && error.empty());
        if (!heard || heard->size() != 3) continue;
        checkControl<wire::Connect>(heard->at(0), call.caller, band);
        checkControl<wire::ConnectAck>(heard->at(1), call.callee, band);
        checkControl<wire::Disconnect>(heard->at(2), call.caller, band);
    }
}

ULTRA_TEST(aRecordingUsesTheShortCallsActualCodes) {
    const ScratchWav file;
    Exchange call;
    using Code = wire::ControlCode;
    call.add(false, wire::ShortConnect{robustWaveformMask(), kNoRung, 0, 100, Code::Bits336},
             Code::Bits224);
    call.add(true, wire::ShortConnectAck{RungCode{1}, 1, 0.0F, wire::ChannelVerdict::Flat, 100},
             Code::Bits336);
    std::string error;
    for (const Band band : kBands) {
        call.write(file, band);
        const auto heard = readRecording(file.path, 0, error, kCall);
        CHECK(heard && heard->size() == 2);
        if (!heard || heard->size() != 2) continue;
        checkControl<wire::ShortConnect>(heard->front(), call.caller, band);
        checkControl<wire::ShortConnectAck>(heard->back(), call.callee, band);
    }
}

ULTRA_TEST(aRecordingNeedsTheRightPairButAlwaysReadsPublicIdents) {
    const ScratchWav file;
    Exchange call;
    call.add(false, wire::Connect{call.caller, robustWaveformMask(), kNoRung, 0, 100});
    call.add(true, wire::Ident{call.callee, call.caller});
    call.write(file, Band::Wide);
    std::string error;
    const auto check = [&](std::optional<RecordingCall> names) {
        const auto heard = readRecording(file.path, 0, error, names);
        CHECK(heard && error.empty());
        if (!heard) return;
        CHECK(std::ranges::count_if(
                  *heard, [](const RecordedFrame& f) { return f.control.has_value(); }) == 1);
        CHECK(!heard->empty() && heard->back().control &&
              std::holds_alternative<wire::Ident>(heard->back().control->body));
    };
    check(std::nullopt);
    check(RecordingCall{kCall.callee, kCall.caller});
    check(RecordingCall{"K1ABC", kCall.callee});
    check(RecordingCall{kCall.caller, "K1ABC"});
    for (const auto bad : {RecordingCall{"AB", "W1AW"}, RecordingCall{"W1AW", "w1aw"},
                           RecordingCall{"W1AW", "AB"}}) {
        CHECK(!readRecording(file.path, 0, error, bad));
        CHECK(error.find("caller and callee") != std::string::npos);
    }
}

ULTRA_TEST(aRecordingRejectsAnAnswerInTheCallersDirection) {
    const ScratchWav file;
    Exchange call;
    call.add(false,
             wire::ConnectAck{call.caller, RungCode{1}, 1, 0.0F, wire::ChannelVerdict::Flat, 100});
    call.write(file, Band::Wide);
    std::string error;
    const auto heard = readRecording(file.path, 0, error, kCall);
    CHECK(heard && heard->size() == 1 && !heard->front().control && !heard->front().sender);
}

ULTRA_TEST(aRecordingSelectsTheRightChannelAtEachReceiveGain) {
    const ScratchWav file;
    Exchange call;
    call.add(true, wire::Disconnect{});
    std::string error;
    for (const Band band : kBands) {
        call.job.band = band;
        // Leave room for the highest gain so that the PCM writer never clips the signal.
        const auto samples =
            tx::renderJob(call.job, StationSettings{}.peak / amplitudeRatioFromDb(10.0), 0);
        std::vector<float> stereo(2 * samples.size(), 0.0F);
        for (const double gain_db : {-40.0, 0.0, 10.0}) {
            const double gain = amplitudeRatioFromDb(gain_db);
            for (std::size_t i = 0; i < samples.size(); ++i)
                stereo[2 * i + 1] = static_cast<float>(samples[i] * gain);
            writeStereo(file, stereo);
            const auto left = readRecording(file.path, 0, error, kCall);
            CHECK(left && left->empty());
            const auto right = readRecording(file.path, 1, error, kCall);
            CHECK(right && right->size() == 1);
            if (right && right->size() == 1)
                checkControl<wire::Disconnect>(right->front(), call.callee, band);
        }
    }
}

}  // namespace ultra::engine
