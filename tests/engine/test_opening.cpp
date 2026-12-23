// How long a transfer's first burst is (docs/design/link.md, The opening).
#include <cstddef>
#include <limits>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/call_fixture.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_sender.hpp"
#include "engine/opening.hpp"
#include "link/turns.hpp"
#include "session/call_types.hpp"

namespace ultra {

namespace {

constexpr link::PeerTiming kTiming{.my_deaf_after = 14'400, .peer_deaf_after = 14'400};

bool opensShort(int first, double snr_db) {
    const RungCode rung{static_cast<std::uint8_t>(first)};
    const std::size_t slots = engine::openingSlots(Band::Wide, rung, snr_db, kTiming);
    CHECK(slots == link::kOpeningSlots || slots == engine::dataWindow(Band::Wide, rung));
    return slots == link::kOpeningSlots;
}

}  // namespace

// Far under what the reading predicts, the first burst only asks; near it, it carries.
ULTRA_TEST(theFirstBurstIsShortWhereAFasterRungIsExpected) {
    CHECK(opensShort(4, 10.0) && opensShort(5, 15.0) && opensShort(7, 25.0));
    CHECK(!opensShort(5, 5.0) && !opensShort(7, 10.0) && !opensShort(11, 20.0));
    // Once a reading asks for it, so does every better one.
    for (const int first : {4, 5, 6, 7}) {
        bool before = false;
        for (int snr = -5; snr <= 30; ++snr) {
            const bool now = opensShort(first, snr);
            CHECK(now || !before);
            before = now;
        }
        CHECK(before);
    }
}

ULTRA_TEST(withoutAReadingTheFirstBurstFillsItsWindow) {
    for (const double none :
         {std::numeric_limits<double>::quiet_NaN(), -std::numeric_limits<double>::infinity()})
        CHECK(!opensShort(4, none));
}

// A callee that read the unanswered first bursts acknowledges all 13 frames: the stream that starts
// over sends as many at once, whatever its reading, and takes that answer.
ULTRA_TEST(aStreamThatStartsOverFillsItsWindow) {
    constexpr RungCode kFirst{5};
    const std::size_t window = engine::dataWindow(Band::Wide, kFirst);
    for (const bool restarts : {false, true}) {
        session::DataSetup setup{};
        setup.role = session::CallRole::Caller;
        setup.peer = wire::StationHash{2};
        setup.keys = {.own = 1, .callee = 2};
        setup.seq = 7;
        setup.first_rung = kFirst;
        setup.deaf_after = kTiming.my_deaf_after;
        setup.peer_deaf_after = kTiming.peer_deaf_after;
        setup.peer_snr_db = 25.0;
        setup.restarts = restarts;
        engine::DataSender sender(setup, wire::StationHash{1}, call_fixture::streamOf(20'000));
        const auto job = sender.nextJob(0);
        CHECK(job && job->frames.size() == (restarts ? window : link::kOpeningSlots));
    }
}

// The opening of a call by its first burst is two different frames, sent twice. The callee may have
// read the first send and lost only the second's header: it answers that from the full window's
// end, and the caller waits for it. The first send waits for no such answer: nothing answers it.
ULTRA_TEST(aLongStreamsFirstBurstWaitsForTheLateAnswerOnItsLastSend) {
    constexpr RungCode kFirst{5};
    const link::FileStream stream = call_fixture::streamOf(20'000);
    session::DataSetup setup{};
    setup.role = session::CallRole::Caller;
    setup.peer = wire::StationHash{2};
    setup.keys = {.own = 1, .callee = 2};
    setup.seq = 7;
    setup.first_rung = kFirst;
    setup.deaf_after = 8'160;
    setup.peer_deaf_after = 8'160;
    setup.peer_snr_db = 25.0;
    setup.by_burst = true;
    setup.payload_bytes = static_cast<std::uint16_t>(stream.bytes.size());
    engine::DataSender sender(setup, wire::StationHash{1}, stream);
    const auto burst = [&](std::size_t slots) {
        return engine::dataBurstSamples(Band::Wide, kFirst, slots);
    };
    for (const bool last : {false, true}) {
        const auto job = sender.nextJob(0);
        CHECK(job && job->frames.size() == link::kOpeningSlots);
        if (!job || job->frames.size() != link::kOpeningSlots) return;
        CHECK(job->frames[0].air != job->frames[1].air);
        const rx::AckWindow window = sender.sent(last ? 2'400'000 : 1'200'000, 0, 0.0);
        CHECK(window.late.has_value() == last);
        if (window.late)
            CHECK(window.late->from - window.from ==
                  burst(engine::dataWindow(Band::Wide, kFirst)) - burst(link::kOpeningSlots));
        CHECK(!sender.answered(rx::AckEvent{}, 0));
    }
}

// The narrow band's window is no longer than the opening.
ULTRA_TEST(aNarrowFirstBurstIsItsWindow) {
    for (const double snr : {0.0, 20.0})
        CHECK(engine::openingSlots(Band::Narrow, RungCode{4}, snr, kTiming) ==
              engine::dataWindow(Band::Narrow, RungCode{4}));
}

}  // namespace ultra
