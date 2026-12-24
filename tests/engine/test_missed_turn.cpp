// What a lost first burst costs the call (missedTurnSamples, session::CallSettings::
// first_burst_retry): the sender's own wait after a missed ACK, then the full burst again.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_sender.hpp"
#include "link/file_fixture.hpp"
#include "rate/chirp_choice.hpp"
#include "rx/ack_receiver.hpp"
#include "rx/data_shape.hpp"
#include "session/call_types.hpp"
#include "session/control_check.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "tx/tx_job.hpp"
#include "wire/station.hpp"

using namespace ultra;

namespace {

constexpr RungCode kRung{1};
constexpr SampleTime kSlowDeaf = 48'000;  // a 1 s recovery, within the radio's limits
constexpr SampleTime kFastDeaf = 4'800;   // 100 ms

session::DataSetup shortCallSetup(SampleTime caller_deaf, SampleTime answerer_deaf) {
    return session::DataSetup{.role = session::DataRole::Sender,
                              .peer = wire::StationHash{0x5678},
                              .seq = 77,
                              .generation = 1,
                              .band = Band::Wide,
                              .first_rung = kRung,
                              .deaf_after = caller_deaf,
                              .peer_deaf_after = answerer_deaf,
                              .peer_free_at = 0,
                              .peer_frame_start = 0,
                              .keys = session::CallKeys{0x5EA1ED01U, 0x5EA1ED01U},
                              .first_chirp = sync::ChirpLength::Short};
}

std::vector<std::uint8_t> fileOf(std::size_t bytes) {
    std::vector<std::uint8_t> file(bytes);
    for (std::size_t i = 0; i < bytes; ++i)
        file[i] = static_cast<std::uint8_t>(i * 7 + 3);
    return file;
}

double secondsOf(SampleTime samples) {
    return secondsFromSamples(samples);
}

}  // namespace

// The price is the wait the sender keeps: a first burst named Short, its ACK missed, and the next
// burst starts no earlier than the price's wait past the lost one's end, behind the Full anchor.
ULTRA_TEST(aLostFirstBurstsPriceIsTheSendersOwnWait) {
    for (const SampleTime answerer : {kSlowDeaf, kFastDeaf}) {
        engine::DataSender sender(shortCallSetup(kSlowDeaf, answerer), wire::StationHash{0x1234},
                                  link_fixture::encodedFile(fileOf(120)));
        const std::optional<tx::TxJob> first = sender.nextJob(0);
        CHECK(first && first->chirp == sync::ChirpLength::Short);
        constexpr SampleTime kEnd = 1'200'000;
        (void)sender.sent(kEnd, 0, 0.0);
        CHECK(!sender.answered(rx::AckEvent{}, 0));
        const std::optional<tx::TxJob> again = sender.nextJob(0);
        CHECK(again && again->chirp == sync::ChirpLength::Full);
        if (!again) continue;
        const SampleTime wait = engine::missedTurnSamples(Band::Wide, kRung, kSlowDeaf, answerer) -
                                engine::fullBurstSamples(Band::Wide, kRung);
        CHECK(again->not_before == kEnd + wait);
    }
}

// Rung 1 at -2.7 dB, where the table's extra loss is 5.05 %: 1 s recoveries at both ends make a
// lost first burst cost 16.85 s, more than the 0.822 s saving over that share (16.3 s), so the
// anchor is named Full; a 100 ms answerer brings it to 15.95 s, and Short pays. The prior is a
// frame just read at its own full chirp.
ULTRA_TEST(aSlowAnswerersRecoveryKeepsTheFirstAnchorFull) {
    constexpr double kReadingDb = -2.7;
    constexpr double kReadBoundHz = sync::phantomBoundHz(sync::kWideChirp);
    const SampleTime saved = static_cast<SampleTime>(
        sync::anchorSamples(sync::chirpOf(Band::Wide, sync::ChirpLength::Full)) -
        sync::anchorSamples(sync::chirpOf(Band::Wide, sync::ChirpLength::Short)));
    const auto pays = [&](SampleTime answerer) {
        const SampleTime retry = engine::missedTurnSamples(Band::Wide, kRung, kSlowDeaf, answerer);
        return rate::shortChirpPays(Band::Wide, rx::robustDataShape(*rungOfCode(kRung)), kReadingDb,
                                    kReadBoundHz,
                                    {.retry_s = secondsOf(retry), .saved_s = secondsOf(saved)});
    };
    CHECK(!pays(kSlowDeaf));
    CHECK(pays(kFastDeaf));
    // The ordinary turn, which overlaps the answerer's recovery with the ACK window, names Short
    // even for the slow one: the under-pricing this guards.
    CHECK(rate::shortChirpPays(
        Band::Wide, rx::robustDataShape(*rungOfCode(kRung)), kReadingDb, kReadBoundHz,
        {.retry_s = secondsOf(engine::turnSamples(Band::Wide, kRung, kSlowDeaf, kSlowDeaf)),
         .saved_s = secondsOf(saved)}));
}
