// A 500 Hz call and the rung its band has no modem for, DQPSK's (docs/design/session.md, The
// connect pick): never offered, never named by an answerer, and no answer naming it is taken.

#include <array>
#include <cstdint>
#include <optional>
#include <variant>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "session/call_control.hpp"

namespace ultra::session {

using namespace harness;

namespace {

constexpr RungCode kDqpsk{3};

CallSettings narrow(const char* callsign, std::uint64_t seed, int short_attempts) {
    CallSettings settings = settingsFor(callsign, seed);
    settings.band = Band::Narrow;
    settings.data_rung = kNoRung;
    settings.short_attempts = short_attempts;
    return settings;
}

struct Pair {
    Station a;
    Station b;
    explicit Pair(int short_attempts = 0)
        : a{CallControl(narrow("VE2ABC", 1, short_attempts)),
            wire::hashCallsign(callsignOf("VE2ABC"))},
          b{CallControl(narrow("W1AW", 2, short_attempts)),
            wire::hashCallsign(callsignOf("W1AW"))} {
        b.control.takeCalls(Answering::Automatic);
        CHECK(a.control.call(callsignOf("W1AW"), 0));
    }
    // The caller's request on the air: the long call's Connect, or the short one's frame 3.
    OnAir request(int short_attempts) {
        if (short_attempts > 0) return sendShortRequest(a, b).request;
        return a.transmit(0, b.hash).value_or(OnAir{});
    }
};

// The offer and the forced rung of a request, long or short.
void offerIn(Heard& heard, std::uint8_t mask, RungCode forced) {
    std::visit(
        [&](auto& body) {
            if constexpr (requires { body.waveform_mask; }) {
                body.waveform_mask = mask;
                body.forced_rung = forced;
            }
        },
        heard.frame.body);
}

std::uint8_t offerOf(const OnAir& request) {
    if (const auto* brief = std::get_if<wire::ShortConnect>(&request.frame.body))
        return brief->waveform_mask;
    const auto* full = std::get_if<wire::Connect>(&request.frame.body);
    return full != nullptr ? full->waveform_mask : std::uint8_t{0};
}

RungCode namedRung(const OnAir& ack) {
    if (const auto* brief = std::get_if<wire::ShortConnectAck>(&ack.frame.body)) return brief->rung;
    const auto* full = std::get_if<wire::ConnectAck>(&ack.frame.body);
    return full != nullptr ? full->rung : kNoRung;
}

void nameRung(Heard& heard, RungCode rung) {
    if (auto* brief = std::get_if<wire::ShortConnectAck>(&heard.frame.body)) brief->rung = rung;
    if (auto* full = std::get_if<wire::ConnectAck>(&heard.frame.body)) full->rung = rung;
}

}  // namespace

ULTRA_TEST(aNarrowCallOffersTheWaveformsItsBandCarries) {
    for (const int short_attempts : {0, 1}) {
        Pair pair(short_attempts);
        const std::uint8_t offer = offerOf(pair.request(short_attempts));
        CHECK(!maskHolds(offer, kDqpsk));
        CHECK(maskHolds(offer, RungCode{1}) && maskHolds(offer, kOfdmRungCodes.front()));
    }
}

// An answerer names no rung its band lacks even to a caller that offers and forces it.
ULTRA_TEST(aNarrowAnswererNamesNoRungItsBandLacks) {
    for (const int short_attempts : {0, 1}) {
        Pair pair(short_attempts);
        const OnAir request = pair.request(short_attempts);
        Heard heard = heardOf(request);
        offerIn(heard, catalogWaveformMask(Band::Wide), kDqpsk);
        pair.b.control.heard(heard);
        const std::optional<OnAir> ack = pair.b.transmit(request.end, pair.a.hash);
        CHECK(ack && ack->decoded && namedRung(*ack) == RungCode{1});
    }
}

// An offer of DQPSK alone is no offer at 500 Hz: no answer.
ULTRA_TEST(aNarrowAnswererIgnoresAnOfferOfDqpskAlone) {
    constexpr std::array kAlone{kDqpsk};
    for (const int short_attempts : {0, 1}) {
        Pair pair(short_attempts);
        Heard heard = heardOf(pair.request(short_attempts));
        offerIn(heard, waveformMaskOf(kAlone), kNoRung);
        pair.b.control.heard(heard);
        CHECK(!pair.b.control.nextJob() && !pair.b.control.takeSetup());
    }
}

// A caller takes no answer naming it either: nothing starts, and the same exchange still ends on
// the answer that names a rung of the band.
ULTRA_TEST(aNarrowCallerRefusesAnAnswerItsBandLacks) {
    for (const int short_attempts : {0, 1}) {
        Pair pair(short_attempts);
        const OnAir request = pair.request(short_attempts);
        pair.b.control.heard(heardOf(request));
        const OnAir ack = pair.b.transmit(request.end, pair.a.hash).value_or(OnAir{});
        const RungCode named = namedRung(ack);
        CHECK(ack.decoded && carries(Band::Narrow, named));
        Heard foreign = heardOf(ack);
        nameRung(foreign, kDqpsk);
        pair.a.control.heard(foreign);
        CHECK(pair.a.control.state() != CallState::Connected && !pair.a.control.takeSetup());
        pair.a.control.heard(heardOf(ack));
        const std::optional<DataSetup> setup = pair.a.control.takeSetup();
        CHECK(pair.a.control.state() == CallState::Connected);
        CHECK(setup && setup->first_rung == named);
    }
}

}  // namespace ultra::session
