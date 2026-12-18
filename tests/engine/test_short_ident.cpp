// The short caller's first ACK must prove the peer has its Ident. Lose just that
// frame, or replace it by a valid Ident from a different call between the same pair.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::engine {
namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)
using Kind = StationEventKind;

StationSettings shortStation(const char* name, std::uint64_t seed) {
    auto settings = settingsFor(name, seed);
    settings.short_attempts = 1;
    // Rung 2 gives the one-frame file repeat slots for checkEvents to count.
    settings.data_rung = RungCode{2};
    return settings;
}

// Replace only the peer's contribution over [start, end), leaving the monitor
// and the receiver noise alone. The times refer to the air, before input latency.
struct Cut {
    SampleTime start = 0;
    SampleTime end = 0;
    std::vector<float> instead{};

    void apply(Station& listener, const Station& peer, SampleTime at) const {
        const SampleTime first = at - listener.keying.input_latency;
        const SampleTime last = first + static_cast<SampleTime>(kPeriod);
        for (SampleTime t = std::max(first, start); t < std::min(last, end); ++t) {
            const auto i = static_cast<std::size_t>(t - start);
            const float replacement = i < instead.size() ? instead[i] : 0.0F;
            listener.heard[static_cast<std::size_t>(t - first)] +=
                static_cast<float>(kPathGain * (replacement - peer.airAt(t)));
        }
    }
};

// A first call necessarily has a nonzero seq. Keep the true callsign, station
// pair, waveform and CRC, so this frame reaches the session's sequence check.
std::vector<float> staleIdent() {
    const auto caller = callsignOf("VE2ABC");
    const wire::ControlFrame ident{.seq = 0,
                                   .from = wire::hashCallsign(caller),
                                   .to = wire::hashCallsign(callsignOf("W1AW")),
                                   .body = wire::Ident{caller, std::nullopt}};
    const auto frame = tx::controlTxFrame(ident, tx::kControlModulation, std::nullopt,
                                          wire::callsignKey(callsignOf("W1AW")));
    CHECK(frame.has_value());
    if (!frame) return {};
    tx::TxJob job{};
    job.frames.push_back(*frame);
    return tx::renderJob(job, StationSettings{}.peak, 0);
}

bool heardAt(const Station& receiver, SampleTime start) {
    const SampleTime expected = start + receiver.keying.input_latency;
    return std::ranges::any_of(receiver.frames_heard, [expected](const StationEvent& event) {
        constexpr auto kTolerance = static_cast<SampleTime>(kPeriod);
        return event.frame_kind == rx::RxEventKind::FrameDecoded &&
               event.evidence.start >= expected - kTolerance &&
               event.evidence.start <= expected + kTolerance;
    });
}

struct Transfer {
    Station a{shortStation("VE2ABC", 1)};
    Station b{shortStation("W1AW", 2)};
    Air air{0, 11, 22};

    void play(const Cut& ident, const Cut& ack) {
        a.capture(b, air.at, air.noise_a, kQuiet);
        b.capture(a, air.at, air.noise_b, kQuiet);
        ident.apply(b, a, air.at);
        ack.apply(a, b, air.at);
        playCaptured(a, b, air);
    }

    bool finished() const {
        return a.saw(Kind::Disconnected) && b.saw(Kind::Disconnected) && a.core.settled() &&
               b.core.settled();
    }

    void runFile(const Cut& ident, const Cut& ack) {
        const auto file = fileOf(16, 5);  // Fits a single DATA member.
        CHECK(a.core.sendFile(file));
        CHECK(a.core.call(callsignOf("W1AW")));
        while (air.at < 2 * kLinkLost && !finished()) {
            play(ident, ack);
            if (a.saw(Kind::CallFailed) || a.saw(Kind::TransferFailed)) break;
        }
        CHECK(finished());
        CHECK(a.count(Kind::Connected) == 1 && b.count(Kind::Connected) == 1);
        CHECK(a.failed_why.empty() && b.failed_why.empty());
        CHECK(b.count(Kind::FileReceived) == 1 && a.count(Kind::FileSent) == 1);
        CHECK(b.timeOf(Kind::FileReceived) < a.timeOf(Kind::FileSent));
        std::vector<std::uint8_t> received;
        CHECK(b.core.takeFile(received) && received == file);
        CHECK(!b.core.takeFile(received));
    }
};

// A keys Call, ShortConnect, one Ident and DATA per unanswered turn, then
// Disconnect. B keys Answer, ShortConnectAck, the ACKs after identification and a final Ident.
void checkTurns(const Transfer& pair, int turns, int replies) {
    CHECK(pair.a.count(Kind::AckHeard) == turns);
    CHECK(pair.a.answered == 1);
    CHECK(pair.a.sent == 2 + 2 * turns + 1);
    CHECK(pair.b.sent == 2 + replies + 1);
    CHECK(pair.b.controls_sent.size() == 3 &&
          pair.b.controls_sent.back().control == session::ControlJob::Ident);
}

// The events a sweep reads: what each control frame was and its code, the code each short frame
// named, the callee's PeerIdentified before its first DATA ACK, and one setup at both ends.
void checkEvents(const Transfer& pair) {
    using session::ControlJob;
    std::vector<ControlJob> a_sent;
    a_sent.reserve(pair.a.controls_sent.size());
    for (const StationEvent& event : pair.a.controls_sent)
        a_sent.push_back(event.control);
    CHECK((a_sent == std::vector{ControlJob::CallSignature, ControlJob::ShortConnect,
                                 ControlJob::Ident, ControlJob::Disconnect}));
    // The caller heard the answer signature name frame 3's code, and sent frame 3 at it.
    const auto answer = std::ranges::find_if(pair.a.frames_heard, [](const StationEvent& event) {
        return event.code == tx::signatureCode(wire::SignatureKind::Answer) &&
               event.frame_kind == rx::RxEventKind::FrameDecoded;
    });
    CHECK(answer != pair.a.frames_heard.end() && answer->named.has_value());
    if (answer != pair.a.frames_heard.end() && answer->named && pair.a.controls_sent.size() > 1)
        CHECK(pair.a.controls_sent[1].short_code == answer->named);
    // B: Answer and ShortConnectAck are control; its next key-down is the DATA ACK.
    CHECK(pair.b.controls_sent.size() == 3 && pair.b.sent_at.size() == 4);
    CHECK(pair.b.identified.size() == 1);
    if (pair.b.identified.size() == 1 && pair.b.sent_at.size() >= 3)
        CHECK(pair.b.identified[0].at < pair.b.sent_at[2]);
    // Each key-down's DATA frames: A's one DATA burst fills the first rung's window, the 16-byte
    // file's one frame and its repeats in the leftover slots (link::ArqSender::nextBurst).
    CHECK(pair.a.connected.size() == 1);
    if (pair.a.connected.size() == 1) {
        const auto window =
            static_cast<std::uint32_t>(dataWindow(Band::Wide, pair.a.connected[0].data_rung));
        CHECK(window > 1);  // a rung with repeats: the count is the key-down's, not the file's
        CHECK((pair.a.data_frames_sent == std::vector<std::uint32_t>{0, 0, 0, window, 0}));
    }
    CHECK(std::ranges::all_of(pair.b.data_frames_sent, [](std::uint32_t n) { return n == 0; }));
    CHECK(pair.a.connected.size() == 1 && pair.b.connected.size() == 1);
    if (pair.a.connected.size() != 1 || pair.b.connected.size() != 1) return;
    const StationEvent& at_a = pair.a.connected[0];
    const StationEvent& at_b = pair.b.connected[0];
    CHECK(at_a.short_call && at_b.short_call && at_a.short_code == at_b.short_code);
    CHECK(at_a.seq == at_b.seq && at_a.data_rung == at_b.data_rung);
    if (pair.b.identified.size() == 1) CHECK(pair.b.identified[0].seq == at_b.seq);
}

Cut firstIdent() {
    Transfer clean;
    clean.runFile({}, {});
    checkTurns(clean, 1, 1);
    checkEvents(clean);
    if (clean.a.sent_at.size() < 3) return {};
    const auto end = clean.a.sent_at[2];
    const auto length = static_cast<SampleTime>(staleIdent().size());
    CHECK(end - length >= clean.a.timeOf(Kind::Connected));
    CHECK(heardAt(clean.b, end - length));
    return {.start = end - length, .end = end};
}

// The first DATA burst still arrives. Until the repeated Ident is heard it may
// neither be acknowledged nor delivered. The same file then completes exactly once.
Cut retry(const Cut& ident, const Cut& ack) {
    Transfer pair;
    pair.runFile(ident, ack);
    const int replies = ack.end == 0 ? 1 : 2;
    checkTurns(pair, replies + 1, replies);
    const auto& sent = pair.a.sent_at;
    if (sent.size() < 6 || pair.b.sent_at.size() < 3) return {};
    CHECK(sent[2] == ident.end);
    CHECK(heardAt(pair.b, ident.start) == !ident.instead.empty());
    CHECK(heardAt(pair.b, sent[4] - (ident.end - ident.start)));
    // Delivery at the repeated Ident, before even the end of the next DATA,
    // proves the original burst reached the receiver intact and was held.
    const auto delivered = pair.b.timeOf(Kind::FileReceived);
    CHECK(delivered >= sent[4] && delivered < sent[5]);
    const auto end = pair.b.sent_at[2];
    CHECK(end > sent[5]);
    if (ack.end != 0) CHECK(end == ack.end);
    // The only transmission back between the burst end and this time is
    // the ACK, whichever rung the two stations negotiated.
    return {.start = sent[5], .end = end};
}

// Drop just the first Ident, after the four-frame handshake and before DATA.
void loseFirstIdent(Transfer& pair) {
    Station& a = pair.a;
    Station& b = pair.b;
    Air& air = pair.air;
    CHECK(a.core.sendFile(fileOf(16, 5)));
    CHECK(a.core.call(callsignOf("W1AW")));
    while (a.sent < 3 && air.at < kLinkLost) {
        b.deaf_to_peer = a.saw(Kind::Connected);
        step(a, b, air, kQuiet);
    }
    b.deaf_to_peer = false;
    CHECK(a.sent == 3 && a.saw(Kind::Connected) && b.saw(Kind::Connected));
}

}  // namespace

ULTRA_TEST(aShortCallerRepeatsItsIdentBeforeItCanClaimDelivery) {
    Cut ident = firstIdent();
    CHECK(ident.end > ident.start);
    if (ident.end <= ident.start) return;
    const Cut ack = retry(ident, {});
    CHECK(ack.end > ack.start);
    if (ack.end > ack.start) (void)retry(ident, ack);
    ident.instead = staleIdent();
    CHECK(static_cast<SampleTime>(ident.instead.size()) == ident.end - ident.start);
    (void)retry(ident, {});
}

// Close ends the transfer. It cannot confirm identification or claim the file.
ULTRA_TEST(aReceiverCanCloseBeforeTheCallersIdentArrives) {
    Transfer pair;
    loseFirstIdent(pair);
    CHECK(pair.b.core.hangUp());
    CHECK(runUntil(pair.a, pair.b, pair.air, 60, [&] { return pair.finished(); }) >= 0);
    CHECK(pair.a.failed_why == std::vector{TransferEnd::PeerClosed});
    CHECK(pair.a.count(Kind::AckHeard) == 1 && pair.a.answered == 0);
    CHECK(pair.b.sent == 4);  // Answer, ShortConnectAck, Close, Ident
    CHECK(pair.b.controls_sent.size() == 3 &&
          pair.b.controls_sent.back().control == session::ControlJob::Ident);
    CHECK(!pair.a.saw(Kind::FileSent) && !pair.b.saw(Kind::FileReceived));
    std::vector<std::uint8_t> bytes;
    CHECK(!pair.b.core.takeFile(bytes));
}

// End the first call while B holds an entire file for identification. On the next
// call from the same peer, lose the call signature so the fallback Connect carries
// the callsign. Only that new call's file can be released.
ULTRA_TEST(aLaterFullCallDoesNotReleaseAnEarlierUnidentifiedFile) {
    Transfer pair;
    Station& a = pair.a;
    Station& b = pair.b;
    Air& air = pair.air;
    loseFirstIdent(pair);
    while (a.sent < 4 && air.at < kLinkLost)
        step(a, b, air, kQuiet);
    CHECK(a.sent == 4);
    CHECK(a.core.hangUp());
    CHECK(runUntil(a, b, air, 60, [&] { return pair.finished(); }) >= 0);
    CHECK(b.failed_why == std::vector{TransferEnd::PeerUnidentified});
    CHECK(!a.saw(Kind::FileSent) && !b.saw(Kind::FileReceived));
    std::vector<std::uint8_t> bytes;
    CHECK(!b.core.takeFile(bytes));

    const int sent = a.sent;
    const auto fresh = fileOf(16, 6);
    CHECK(a.core.sendFile(fresh));
    CHECK(a.core.call(callsignOf("W1AW")));
    b.deaf_to_peer = true;
    const SampleTime limit = air.at + kLinkLost;
    while (a.sent == sent && air.at < limit)
        step(a, b, air, kQuiet);
    b.deaf_to_peer = false;
    CHECK(runUntil(a, b, air, 180, [&] { return b.count(Kind::Disconnected) == 2; }) >= 0);
    CHECK(a.sent == sent + 4);  // signature, full Connect, DATA, Disconnect
    CHECK(a.count(Kind::Connected) == 2 && b.count(Kind::Connected) == 2);
    CHECK(a.count(Kind::FileSent) == 1 && b.count(Kind::FileReceived) == 1);
    CHECK(b.core.takeFile(bytes) && bytes == fresh);
    CHECK(!b.core.takeFile(bytes));
}

}  // namespace ultra::engine
