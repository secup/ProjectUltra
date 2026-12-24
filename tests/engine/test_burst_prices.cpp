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

// Unequal, so that a swap of the two shows in a turn's fixed time.
constexpr SampleTime kSenderDeaf = 14'400;
constexpr SampleTime kAckerDeaf = 28'800;

rate::LadderRate fullRates() {
    return rate::ladderOf(
        [](RungCode rung) { return fullRate(Band::Wide, rung, kSenderDeaf, kAckerDeaf); });
}

session::DataSetup setupFor(RungCode rung, std::size_t stream_bytes) {
    session::DataSetup setup{};
    setup.role = session::DataRole::Sender;
    setup.peer = wire::StationHash{2};
    setup.keys = {.own = 1, .callee = 2};
    setup.seq = 7;
    setup.first_rung = rung;
    setup.deaf_after = kSenderDeaf;
    setup.peer_deaf_after = kAckerDeaf;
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

// The turn's fixed time and a member's give the turn of every length up to the full window.
void checkTurns(RungCode rung, const rate::RungBursts& priced) {
    const SampleTime fixed =
        turnSamples(Band::Wide, rung, kSenderDeaf, kAckerDeaf) - fullBurstSamples(Band::Wide, rung);
    for (std::size_t n = 1; n <= dataWindow(Band::Wide, rung); ++n) {
        const double turn = secondsFromSamples(fixed + dataBurstSamples(Band::Wide, rung, n));
        CHECK(std::abs(turn - priced.overhead_s - static_cast<double>(n) * priced.member_s) < 1e-9);
    }
}

// The most members priced for a stream and for one a byte shorter or longer are the sender's.
void checkWindows(RungCode rung, std::size_t stream_bytes) {
    for (const std::size_t bytes : {stream_bytes - 1, stream_bytes, stream_bytes + 1})
        CHECK(pricedFor(rung, bytes).window() == streamWindow(Band::Wide, rung, bytes));
}

}  // namespace

// Every number of frames up to the window, at every rung: with no loss measured yet the sender
// plans the fewest members the price allows, and the price's most and its times are the sender's.
ULTRA_TEST(theSendersBurstIsTheFewestPriced) {
    for (const Rung& rung : kRungs) {
        const std::size_t capacity = senderRungs(Band::Wide, rung.code).capacity(rung.code);
        const std::size_t full = dataWindow(Band::Wide, rung.code);
        CHECK(pricedFor(rung.code, 0).window() == full);
        checkTurns(rung.code, pricedFor(rung.code, 0));
        for (std::size_t due = 1; due <= full; ++due) {
            checkWindows(rung.code, due * capacity);
            const rate::RungBursts priced = pricedFor(rung.code, due * capacity);
            CHECK(due <= priced.window());
            if (due > priced.window()) continue;
            const std::size_t fewest = std::max(due, priced.fewest[due - 1]);
            CHECK(plannedMembers(rung.code, due) == fewest && fewest <= priced.window());
        }
    }
}

}  // namespace ultra::engine
