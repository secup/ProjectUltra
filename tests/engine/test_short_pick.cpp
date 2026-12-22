// The rung a one-burst message is priced at, over the real burst lengths (docs/design/link.md, The
// first rung).
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "link/turns.hpp"
#include "rate/connect_pick.hpp"

namespace ultra {

namespace {

constexpr std::size_t kMessageBytes = 66;  // a 40-byte message's stream
constexpr link::PeerTiming kTiming{.my_deaf_after = 14'400, .peer_deaf_after = 14'400};

double priceAt(RungCode rung, double snr_db) {
    const double odds = rate::connectOdds(snr_db, rung).value_or(0.0);
    const SampleTime turn =
        engine::turnSamples(Band::Wide, rung, kTiming.my_deaf_after, kTiming.peer_deaf_after);
    return link::deliveryCost(kMessageBytes, engine::senderRungs(Band::Wide, rung),
                              engine::dataWindow(Band::Wide, rung), kTiming,
                              {.full_turn = turn, .member_loss = 1.0 - odds})
        .samples;
}

}  // namespace

// At 0 dB rung 4 loses most first bursts whole, header included, and its resend waits for W's end:
// spread's rung 2 is cheaper. From 3 dB rung 4 is.
ULTRA_TEST(aWeakMessageGoesOnSpreadAndAStrongerOneOnOfdm) {
    CHECK(priceAt(RungCode{2}, 0.0) < priceAt(RungCode{4}, 0.0));
    CHECK(priceAt(RungCode{4}, 3.0) < priceAt(RungCode{2}, 3.0));
}

}  // namespace ultra
