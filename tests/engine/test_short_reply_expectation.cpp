// What the caller knows as the short exchange advances, before any samples arrive.
#include <initializer_list>

#include "check.hpp"
#include "engine/station_impl.hpp"
#include "rx/robust_receiver.hpp"
#include "session/control_check.hpp"
#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

namespace {

constexpr wire::StationHash kCaller{0x123456};
constexpr wire::StationHash kAnswerer{0x654321};

AcceptanceRequest awaitingAnswer(wire::ControlCode code) {
    return {.kind = session::Acceptance::FromPeer,
            .peer = kAnswerer,
            .call_seq = 0,
            .short_code = code};
}

rx::Expectation expecting(const AcceptanceRequest& request) {
    return callExpectation(request, {.me = kCaller});
}

}  // namespace

ULTRA_TEST(onlyTheCallerKnowsTheShortAnswerAtItsSelectedCode) {
    for (const auto& choice : tx::kShortCallCodes) {
        auto request = awaitingAnswer(choice.choice);
        const auto reply = expecting(request);
        CHECK(reply.known.size() == 1);
        if (reply.known.size() == 1) {
            CHECK(reply.known.front().code == choice.spec);
            CHECK(reply.known.front().scope == rx::KnownBlock::Scope::Required);
        }

        request.kind = session::Acceptance::FirstContact;
        CHECK(expecting(request).known.empty());
        request.kind = session::Acceptance::None;
        CHECK(expecting(request).known.empty());

        request = awaitingAnswer(choice.choice);
        for (const auto& peer : {wire::kNoStation, wire::kEveryStation, kCaller}) {
            request.peer = peer;
            CHECK(expecting(request).known.empty());
        }
    }
    CHECK(expecting(awaitingAnswer(static_cast<wire::ControlCode>(0))).known.empty());
}

ULTRA_TEST(aRedialReplacesTheShortReplyAndFallbackDropsIt) {
    const auto start = awaitingAnswer(wire::ControlCode::Bits224);
    const auto initial = expecting(start);
    CHECK(initial.known.size() == 1);
    if (initial.known.size() != 1) return;

    auto next = start;
    ++next.call_seq;
    CHECK(!sameAcceptance(start, next));
    const auto redial = expecting(next);
    CHECK(redial.known.size() == 1);
    if (redial.known.size() != 1) return;
    CHECK(redial.known.front().mask == initial.known.front().mask);
    CHECK(redial.known.front().values != initial.known.front().values);

    auto changed = next;
    changed.short_code = wire::ControlCode::Bits336;
    CHECK(!sameAcceptance(next, changed));
    auto full = changed;
    full.short_code.reset();
    CHECK(!sameAcceptance(changed, full));
    CHECK(expecting(full).known.empty());
}

}  // namespace ultra::engine
