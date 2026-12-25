// One transmission is told once: what the detector takes for a chirp in a burst's payload or its
// tone ACK is no second one, and a weak station outside of them is still told.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <utility>
#include <variant>
#include <vector>

#include "check.hpp"
#include "monitor/explained.hpp"
#include "monitor/listened_air.hpp"
#include "rx/air.hpp"
#include "rx/channel_signals.hpp"

namespace ultra::monitor {

namespace {

// The transmissions told as not readable from `from` on.
std::size_t unreadFrom(const test_air::Listened& listened, SampleTime from) {
    std::size_t count = 0;
    for (const Heard& heard : listened.heard)
        count += heard.at >= from && std::holds_alternative<Unread>(heard.what) ? 1 : 0;
    return count;
}

std::optional<SampleTime> firstBurst(const test_air::Listened& listened) {
    for (const Heard& heard : listened.heard)
        if (std::holds_alternative<BurstHeard>(heard.what)) return heard.at;
    return std::nullopt;
}

}  // namespace

ULTRA_TEST(aChirpBelongsToWhatHalfOfItLiesIn) {
    Explained air;
    air.add({.start = 1000, .end = 2000});
    CHECK(air.covers({.start = 1000, .end = 1400}) && air.covers({.start = 1999, .end = 2399}));
    CHECK(air.covers({.start = 800, .end = 1200}));
    CHECK(!air.covers({.start = 799, .end = 1199}) && !air.covers({.start = 2000, .end = 2400}));
    air.forget(2001);
    CHECK(!air.covers({.start = 1500, .end = 1900}));
}

ULTRA_TEST(anAnswerReadLeavesTheRestOfItsSlot) {
    Explained air;
    air.expectAnswer({.start = 1000, .end = 9000});
    CHECK(air.covers({.start = 7000, .end = 7400}));
    air.addAnswer({.start = 2000, .end = 3000});
    CHECK(air.covers({.start = 2500, .end = 2900}) && !air.covers({.start = 7000, .end = 7400}));
}

// Both calls gave such lines, the wideband one in an ACK that was read, the other in ACKs that were
// not. A weak chirp with nothing behind it comes ten seconds after: the scene ends within the
// call's last frame, whose own length still counts.
ULTRA_TEST(onlyAStationOutsideTheCallIsAnother) {
    constexpr SampleTime kQuiet = samplesFromMs(10000);
    for (const auto& [band, bytes] :
         {std::pair<Band, std::size_t>{Band::Wide, 40000}, {Band::Narrow, 5000}}) {
        std::vector<float> audio =
            test_air::play(
                {.band = band, .dials = {{.from = 0, .to = 1, .bytes = bytes}}, .seed = 6})
                .heard;
        const SampleTime over = static_cast<SampleTime>(audio.size());
        std::vector<float> chirp(static_cast<std::size_t>(kQuiet), 0.0F);
        const auto sent =
            rx::channel_test::signalOf(rx::channel_test::Mode::Chirp, band, 2.0, 61002);
        chirp.insert(chirp.end(), sent.begin(), sent.end());
        const auto weak =
            rx::test::overTheAir(chirp, {.snr_db = -5.0, .dial_offset_hz = -31.0, .seed = 61003});
        audio.insert(audio.end(), weak.audio.begin(), weak.audio.end());
        const test_air::Listened listened = test_air::listen(audio);
        const std::optional<SampleTime> burst = firstBurst(listened);
        CHECK(burst && listened.calls.size() == 1);
        // The last frame is cut off where the simulated call ends.
        const SampleTime cut = over - samplesFromMs(8000);
        CHECK(burst && unreadFrom(listened, *burst) == unreadFrom(listened, cut));
        CHECK(unreadFrom(listened, over + kQuiet / 2) == 1);
    }
}

// A short tail is filled with a copy of a frame of the same burst.
ULTRA_TEST(aFrameSentAgainIsCountedOnce) {
    const test_air::Listened listened = test_air::listen(
        test_air::play({.dials = {{.from = 0, .to = 1, .bytes = 1500}}, .seed = 1}).heard);
    std::set<std::uint16_t> seqs;
    std::size_t again = 0;
    for (const Heard& heard : listened.heard)
        if (const auto* data = std::get_if<DataHeard>(&heard.what)) {
            CHECK(data->again != seqs.insert(data->header.seq).second);
            again += data->again ? 1 : 0;
        }
    CHECK(again > 0 && listened.calls.size() == 1);
    CHECK(listened.calls.size() == 1 && listened.calls[0].frames_read == seqs.size());
}

}  // namespace ultra::monitor
