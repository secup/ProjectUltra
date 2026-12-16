// The timer across real bursts (link.md, Progress across rung changes). Each end has its
// own last evidence, even when both paths are cut on the same card period.
#include <algorithm>
#include <cstddef>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_impl.hpp"
#include "engine/station_pair.hpp"
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"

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
    const SampleTime delay = station.keying.input_latency + lag;
    const SampleTime deadline = last + kLinkLost;
    const SampleTime step = ((deadline + delay) / kReceiverStep + 1) * kReceiverStep;
    CHECK(station.timeOf(Event::TransferFailed) == step - delay);
    CHECK(reported >= step + decode_bound);
    CHECK(reported < step + decode_bound + kCard);
}

// After one good exchange pass only the two sweeps of each further robust burst.
// A's key-down report separates bursts even when it changes rung and duration.
struct ChirpsOnly {
    int sent = 0;
    SampleTime start = -1;

    void advance(Station& a, Station& b, Air& air) {
        if (sent != a.sent) {
            sent = a.sent;
            start = -1;
        }
        a.capture(b, air.at, air.noise_a, air.level);
        b.capture(a, air.at, air.noise_b, air.level);
        const SampleTime chirp = 2 * sync::sweepSpacingSamples(sync::kWideChirp);
        for (std::size_t i = 0; i < kPeriod; ++i) {
            const SampleTime t = air.at + static_cast<SampleTime>(i) - b.keying.input_latency;
            const float sample = a.airAt(t);
            if (start < 0 && sample != 0.0F) start = t;
            if (start >= 0 && t < start + chirp)
                b.heard[i] += static_cast<float>(kPathGain * sample);
        }
        playCaptured(a, b, air);
    }
};

// Use the mid-file cut fixture's seeds (test_station_transfer), without noise so a
// false detection cannot hold a decision open. A full rung-one burst cannot finish
// this file. Stop at the first answered ACK, while it is still in the poll buffer.
struct Transfer {
    StationSettings caller = settingsFor("VE2ABC", 13);
    StationSettings answerer = settingsFor("W1AW", 14);
    Station a{caller};
    Station b{answerer};
    Air air{0, 51, 52, 0.0};
    SampleTime ack = -1;
    SampleTime data = -1;

    bool exchange() {
        const auto rung = caller.data_rung;
        CHECK(a.core.sendFile(fileOf(2 * dataWindow(rung) * dataBlockBytes(rung), 4)));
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

ULTRA_TEST(chirpsAndTheAcksTheyPromptDoNotRenewTheDataTimer) {
    Transfer call;
    const bool ready = call.exchange();
    CHECK(ready);
    if (!ready) return;
    auto& a = call.a;
    auto& b = call.b;
    const int sent = b.sent;
    const int decoded = b.decoded;
    ChirpsOnly path;
    const SampleTime limit = call.data + kLinkLost + kMaxBurstSamples;
    while (call.air.at < limit && !b.saw(Event::TransferFailed))
        path.advance(a, b, call.air);
    // A hears answers but retires no new frame. Its sends run out first. B hears
    // chirps and sends ACKs, neither of which proves even one new DATA decode.
    CHECK(b.sent > sent + 1 && a.answered > 2);
    CHECK(b.decoded == decoded);
    CHECK(a.failed_why == std::vector<TransferEnd>{TransferEnd::SendsSpent});
    checkExpiry(b, call.data, call.air.at, call.answerer.decode_bound);
}

}  // namespace ultra::engine
