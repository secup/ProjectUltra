// The bursts the receiver prices the end of a file in (engine::rungBursts) against the ones the
// sender plans, so that the two cannot drift apart.

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_sender.hpp"
#include "engine/ofdm_wishes.hpp"
#include "link/file_stream.hpp"
#include "rate/finish_time.hpp"
#include "rate/ladder_rate.hpp"
#include "session/call_types.hpp"

namespace ultra::engine {

namespace {

constexpr SampleTime kDeafAfter = 14'400;

rate::LadderRate fullRates() {
    return rate::ladderOf(
        [](RungCode rung) { return fullRate(Band::Wide, rung, kDeafAfter, kDeafAfter); });
}

session::DataSetup setupFor(RungCode rung, std::size_t stream_bytes) {
    session::DataSetup setup{};
    setup.role = session::CallRole::Caller;
    setup.peer = wire::StationHash{2};
    setup.keys = {.own = 1, .callee = 2};
    setup.seq = 7;
    setup.first_rung = rung;
    setup.deaf_after = kDeafAfter;
    setup.peer_deaf_after = kDeafAfter;
    setup.payload_bytes = static_cast<std::uint16_t>(stream_bytes);
    return setup;
}

// The members of the sender's burst with `due` whole frames owed, its loss still unmeasured.
std::size_t plannedMembers(RungCode rung, std::size_t due) {
    link::FileStream stream{};
    stream.bytes.assign(due * senderRungs(Band::Wide, rung).capacity(rung), 0x5A);
    DataSender sender(setupFor(rung, stream.bytes.size()), wire::StationHash{1}, stream);
    const auto job = sender.nextJob(0);
    CHECK(job.has_value());
    return job ? job->frames.size() : 0;
}

rate::RungBursts pricedFor(RungCode rung, std::size_t stream_bytes) {
    return rungBursts({.band = Band::Wide,
                       .first = rung,
                       .payload_bytes = stream_bytes,
                       .full_rate = fullRates()},
                      rung);
}

// The turn's fixed time and a member's give the air of every length up to `members`.
void checkAir(RungCode rung, const rate::RungBursts& priced, std::size_t members) {
    const SampleTime one = dataBurstSamples(Band::Wide, rung, 1);
    for (std::size_t n = 2; n <= members; ++n) {
        const double longer = secondsFromSamples(dataBurstSamples(Band::Wide, rung, n) - one);
        CHECK(std::abs(longer - static_cast<double>(n - 1) * priced.member_s) < 1e-9);
    }
}

}  // namespace

// Every number of frames up to the window, at every rung: with no loss measured yet the sender
// plans the fewest members the price allows, and the price allows none past the sender's window.
ULTRA_TEST(theSendersBurstIsTheFewestPriced) {
    for (const Rung& rung : kRungs) {
        const std::size_t capacity = senderRungs(Band::Wide, rung.code).capacity(rung.code);
        const std::size_t full = dataWindow(Band::Wide, rung.code);
        CHECK(pricedFor(rung.code, 0).window() == full);
        checkAir(rung.code, pricedFor(rung.code, 0), full);
        for (std::size_t due = 1; due <= full; ++due) {
            const rate::RungBursts priced = pricedFor(rung.code, due * capacity);
            CHECK(due <= priced.window());
            if (due > priced.window()) continue;
            const std::size_t fewest = std::max(due, priced.fewest[due - 1]);
            CHECK(plannedMembers(rung.code, due) == fewest && fewest <= priced.window());
        }
    }
}

}  // namespace ultra::engine
