// The timer across real bursts (link.md, Progress across rung changes). Each end has its
// own last evidence, even when both paths are cut on the same card period.
#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_pair.hpp"
#include "phy/ofdm.hpp"
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"
#include "sync/lts_placement.hpp"
#include "tx/control_tx.hpp"
#include "tx/ofdm_burst.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

using Event = StationEventKind;
constexpr SampleTime kCard = static_cast<SampleTime>(kPeriod);

// With no read or ACK window straddling expiry, the first receiver step deciding air
// strictly past the deadline must end the transfer. Equality still belongs to the peer.
// The card can report this only after that step's input and the inline decode hold.
void checkExpiry(const Station& station, SampleTime last, SampleTime reported,
                 SampleTime decode_bound) {
    CHECK(station.failed_why == std::vector<TransferEnd>{TransferEnd::LinkLost});
    const SampleTime lag = sync::ChirpDetector(sync::kWideChirp, 1.0).reportLag();
    // rx's decidedThrough: the undetected air, less how far a burst's place can lie before its
    // chirp's.
    const SampleTime delay = station.keying.input_latency + lag +
                             sync::furthestClockMove(sync::kWideChirp) +
                             sync::LtsPlacement::kFurthestMove;
    const SampleTime deadline = last + kLinkLost;
    const SampleTime step = ((deadline + delay) / kReceiverStep + 1) * kReceiverStep;
    CHECK(station.timeOf(Event::TransferFailed) == step - delay);
    CHECK(reported >= step + decode_bound);
    CHECK(reported < step + decode_bound + kCard);
}

// After one good exchange pass only each burst's first `audible` samples, the first burst's own
// `first` where given: its two sweeps, or its descriptor too. A's key-down report separates bursts
// even when it changes rung. Leave room for a complete read before the timer expires.
struct HeadsOnly {
    SampleTime deadline;
    SampleTime audible = 2 * sync::sweepSpacingSamples(sync::kWideChirp);
    SampleTime first = audible;
    int sent = 0;
    SampleTime start = -1;

    void advance(Station& a, Station& b, Air& air) {
        if (sent != a.sent) {
            if (start >= 0) first = audible;
            sent = a.sent;
            start = -1;
        }
        a.capture(b, air.at, air.noise_a, air.level);
        b.capture(a, air.at, air.noise_b, air.level);
        for (std::size_t i = 0; i < kPeriod; ++i) {
            const SampleTime t = air.at + static_cast<SampleTime>(i) - b.keying.input_latency;
            const float sample = a.airAt(t);
            if (start < 0 && sample != 0.0F) start = t;
            if (start >= 0 && start + kMaxBurstSamples < deadline && t < start + first)
                b.heard[i] += static_cast<float>(kPathGain * sample);
        }
        playCaptured(a, b, air);
    }
};

// Use the mid-file cut fixture's seeds (test_station_transfer), without noise so a
// false detection cannot hold a decision open. A full rung-one burst cannot finish
// this file. Stop at the first answered ACK, while it is still in the poll buffer.
struct Transfer {
    explicit Transfer(StationSettings from = settingsFor("VE2ABC", 13),
                      StationSettings to = settingsFor("W1AW", 14))
        : caller(std::move(from)), answerer(std::move(to)) {}

    StationSettings caller;
    StationSettings answerer;
    Station a{caller};
    Station b{answerer};
    Air air{0, 51, 52, 0.0};
    SampleTime ack = -1;
    SampleTime data = -1;

    bool exchange() {
        const auto rung = caller.data_rung;
        CHECK(a.core.sendFile(
            fileOf(2 * dataWindow(Band::Wide, rung) * dataBlockBytes(Band::Wide, rung), 4)));
        CHECK(a.core.call(callsignOf("W1AW")));
        while (a.answered == 0 && air.at < kLinkLost)
            step(a, b, air, air.level);
        const auto heard = std::ranges::find_if(a.buffer, [](const StationEvent& e) {
            return e.kind == Event::AckHeard && e.ack_answered;
        });
        if (a.answered != 1 || heard == a.buffer.end() || b.frames_heard.empty()) return false;
        const auto& frame = b.frames_heard.back();
        CHECK(frame.frame_kind == rx::RxEventKind::FrameDecoded);
        ack = heard->evidence.start - a.keying.input_latency;
        data = frame.evidence.start - b.keying.input_latency;
        CHECK(data > b.timeOf(Event::Connected) && ack > data);
        CHECK(!b.saw(Event::FileReceived));
        b.deaf_to_peer = true;
        return true;
    }
};

}  // namespace

ULTRA_TEST(aSilentTransferExpiresFromEachPeersLastSignalStart) {
    Transfer call;
    const bool ready = call.exchange();
    CHECK(ready);
    if (!ready) return;
    auto& a = call.a;
    auto& b = call.b;
    a.deaf_to_peer = true;
    const int sent = a.sent;
    SampleTime a_failed = -1;
    SampleTime b_failed = -1;
    const SampleTime limit = call.ack + kLinkLost + kMaxBurstSamples;
    while (call.air.at < limit && (a_failed < 0 || b_failed < 0)) {
        step(a, b, call.air, call.air.level);
        if (a_failed < 0 && a.saw(Event::TransferFailed)) a_failed = call.air.at;
        if (b_failed < 0 && b.saw(Event::TransferFailed)) b_failed = call.air.at;
    }
    CHECK(a.sent > sent && a.answered == 1);
    checkExpiry(a, call.ack, a_failed, call.caller.decode_bound);
    checkExpiry(b, call.data, b_failed, call.answerer.decode_bound);
}

ULTRA_TEST(chirpsAloneDoNotRenewTheDataTimer) {
    Transfer call;
    const bool ready = call.exchange();
    CHECK(ready);
    if (!ready) return;
    auto& a = call.a;
    auto& b = call.b;
    const int sent = b.sent;
    const int decoded = b.decoded;
    HeadsOnly path{call.data + kLinkLost};
    const SampleTime limit = path.deadline + kMaxBurstSamples;
    while (call.air.at < limit && !b.saw(Event::TransferFailed))
        path.advance(a, b, call.air);
    // B hears chirps and nothing proves their rung, so it answers none (link.md, The reply must
    // fit) and A hears no answer. A chirp proves no new DATA decode: B's timer runs out from the
    // last one.
    CHECK(b.sent == sent && a.answered == 1);
    CHECK(b.decoded == decoded);
    // A late failed read proves chirps still got through. Its verdict must precede expiry,
    // so no read can mask the first receiver step past the original deadline.
    const auto& last = b.frames_heard.back();
    CHECK(last.frame_kind == rx::RxEventKind::FrameFailed);
    CHECK(last.evidence.start - b.keying.input_latency > call.data + kLinkLost / 2);
    CHECK(last.at < path.deadline);
    checkExpiry(b, call.data, call.air.at, call.answerer.decode_bound);
}

namespace {

// Where a burst's first member starts, from its first sample.
SampleTime descriptorEnd(sync::ChirpLength anchor) {
    const auto head = tx::ofdmDescriptorShape(phy::kWideOfdm).shape;
    const auto places = tx::ofdmBurstLayout(head, 2, true, true, anchor).places;
    return static_cast<SampleTime>(places.memberStart(0));
}

// The starts of the descriptors B decoded after `after`, on the air.
std::vector<SampleTime> descriptorsAfter(const Station& b, SampleTime after) {
    std::vector<SampleTime> starts;
    for (const StationEvent& event : b.frames_heard) {
        const SampleTime start = event.evidence.start - b.keying.input_latency;
        if (event.frame_kind == rx::RxEventKind::DescriptorDecoded && start > after)
            starts.push_back(start);
    }
    return starts;
}

}  // namespace

// Every member lost and every descriptor read: the peer is there, and may still walk down to a rung
// that carries. Each descriptor renews B's timer, which runs out from the last.
ULTRA_TEST(everyDecodedDescriptorRenewsTheDataTimer) {
    constexpr RungCode kOfdm{5};
    auto from = ofdmSettingsFor("VE2ABC", 13, kOfdm);
    from.trace_capacity = 256;
    Transfer call(from, ofdmSettingsFor("W1AW", 14, kOfdm));
    const bool ready = call.exchange();
    CHECK(ready);
    if (!ready) return;
    auto& a = call.a;
    auto& b = call.b;
    const int decoded = b.decoded;
    static_cast<void>(takeDataChirps(a));
    // The good burst's ACK names Short for the next one; an ACK of no member names none.
    HeadsOnly path{call.data + 3 * kLinkLost, descriptorEnd(sync::ChirpLength::Full),
                   descriptorEnd(sync::ChirpLength::Short)};
    // Past the expiry of the first renewal alone.
    const auto renewed = [&] {
        const auto heads = descriptorsAfter(b, call.data);
        return heads.size() > 1 && call.air.at > heads.front() + kLinkLost + samplesFromMs(5000);
    };
    while (call.air.at < path.deadline && !renewed() && !b.saw(Event::TransferFailed))
        path.advance(a, b, call.air);
    CHECK(renewed() && b.decoded == decoded && !b.saw(Event::TransferFailed));
    const auto chirps = takeDataChirps(a);
    CHECK(chirps.size() > 1 && chirps[0] == sync::ChirpLength::Short &&
          chirps[1] == sync::ChirpLength::Full);
    b.deaf_to_peer = true;
    while (call.air.at < path.deadline && !b.saw(Event::TransferFailed))
        step(a, b, call.air, call.air.level);
    const auto heads = descriptorsAfter(b, call.data);
    CHECK(!heads.empty());
    if (!heads.empty()) checkExpiry(b, heads.back(), call.air.at, call.answerer.decode_bound);
}

}  // namespace ultra::engine
