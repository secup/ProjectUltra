// The status a frontend shows (engine.md, Status): the call, its rung and reading, and how far the
// transfer is, at both ends of a call; and the level heard.

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <thread>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "engine/station_status.hpp"
#include "rx/rx_event.hpp"
#include "session/call_control.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

namespace {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

// One end's transfer as its status told it, period by period.
struct Told {
    bool sending = false;
    bool rose_only = true;
    std::uint32_t done = 0;
    std::uint32_t total = 0;
    std::vector<std::uint32_t> steps;
    StationStatus last_connected;

    void look(const StationStatus& status) {
        if (status.call == session::CallState::Connected) last_connected = status;
        if (!status.transfer) return;
        sending = status.transfer->sending;
        rose_only = rose_only && status.transfer->done >= done;
        if (status.transfer->done != done) steps.push_back(status.transfer->done);
        done = status.transfer->done;
        total = status.transfer->total.value_or(0);
    }
};

}  // namespace

ULTRA_TEST(bothEndsTellTheCallAndTheTransferToItsEnd) {
    constexpr RungCode kRung{5};
    Station a(ofdmSettingsFor("VE2ABC", 7, kRung));
    Station b(ofdmSettingsFor("K1ABC", 9, kRung));
    CHECK(a.core.status().call == session::CallState::Idle && !a.core.status().band);
    CHECK(a.core.sendFile(fileOf(20000, 5)) && a.core.call(callsignOf("K1ABC")));
    Told caller;
    Told answerer;
    bool heard_the_call = false;  // while still idle
    Air air{0, 11, 22, kQuiet};
    const double took = runUntil(a, b, air, 400.0, [&] {
        caller.look(a.core.status());
        answerer.look(b.core.status());
        const StationStatus now = b.core.status();
        heard_the_call |= now.receiving && now.call == session::CallState::Idle;
        return a.saw(StationEventKind::FileSent) && b.saw(StationEventKind::Disconnected);
    });
    CHECK(took > 0.0);
    CHECK(caller.sending && !answerer.sending);
    CHECK(heard_the_call);
    for (const Told* told : {&caller, &answerer}) {
        CHECK(told->rose_only && !told->steps.empty() && told->total > 20000);
        CHECK(told->last_connected.band == Band::Wide);
        CHECK(told->last_connected.rung != kNoRung);
        CHECK(told->last_connected.heard_snr_db.value_or(-99.0) > 0.0);
    }
    CHECK(caller.total == answerer.total);
    CHECK(answerer.done == answerer.total && answerer.steps.size() > 1);
    CHECK(caller.done < caller.total);  // the last receipt ended the call
    CHECK(caller.last_connected.seq == answerer.last_connected.seq);
    CHECK(caller.last_connected.callsign == callsignOf("K1ABC"));
    CHECK(answerer.last_connected.callsign == callsignOf("VE2ABC"));
    CHECK(answerer.last_connected.peer == wire::hashCallsign(callsignOf("VE2ABC")));
    // The call over, nothing of it is left to show.
    const StationStatus after = b.core.status();
    CHECK(after.call == session::CallState::Idle && !after.callsign && !after.transfer);
    CHECK(!after.receiving);
    CHECK(after.rung == kNoRung && !after.heard_snr_db);
}

ULTRA_TEST(theLevelHeardIsThePeaksSinceTheLastTake) {
    StationCore core(settingsFor("VE2ABC", 7));
    std::vector<float> heard(kPeriod, 0.0F);
    std::vector<float> played(kPeriod);
    heard[17] = -0.25F;
    heard[300] = 0.125F;
    core.period(heard, played);
    std::fill(heard.begin(), heard.end(), 0.0625F);
    core.period(heard, played);
    CHECK(core.takeHeardPeak() == 0.25F);
    CHECK(core.takeHeardPeak() == 0.0F);
    core.period(heard, played);
    CHECK(core.takeHeardPeak() == 0.0625F);
}

// What hears() says before a period is what the station takes of it: loud wherever the radio could
// not hear, quiet wherever it could, only the quiet ones are ever its level. A VOX radio, whose
// hang outlasts the audio, and a card that captures late.
ULTRA_TEST(whatTheRadioCouldNotHearIsNoneOfTheStations) {
    StationSettings settings = settingsFor("VE2ABC", 7);
    settings.keying.method = audio::KeyingMethod::Vox;
    settings.keying.vox_hang = 24'000;
    settings.keying.input_latency = 700;
    StationCore core(settings);
    CHECK(core.call(callsignOf("W1AW")));
    std::vector<float> heard(kPeriod);
    std::vector<float> played(kPeriod);
    std::size_t deaf = 0;
    std::size_t split = 0;  // periods only partly heard
    for (int period = 0; period < 1000; ++period) {
        std::size_t open = 0;
        for (std::size_t i = 0; i < heard.size(); ++i) {
            const bool hears = core.hears(core.now() + static_cast<SampleTime>(i));
            heard[i] = hears ? 0.0625F : 0.5F;
            open += hears ? 1 : 0;
        }
        core.period(heard, played);
        CHECK(core.takeHeardPeak() == (open != 0 ? 0.0625F : 0.0F));
        deaf += heard.size() - open;
        split += open != 0 && open != heard.size() ? 1 : 0;
    }
    CHECK(deaf > 24'000 && split == 2);
    CHECK(core.hears(core.now()));
}

ULTRA_TEST(theRungAndTheReadingFollowTheFramesHeard) {
    StatusKeeper keeper;
    StationEvent heard{};
    heard.kind = StationEventKind::FrameHeard;
    heard.frame_kind = rx::RxEventKind::DescriptorDecoded;
    heard.data_rung = RungCode{6};
    heard.evidence.channel_snr_db = 12.5;
    keeper.note(heard);
    CHECK(keeper.rung() == RungCode{6} && keeper.heardSnrDb() == 12.5);
    // A burst without its anchor has no chirp to read: the last reading stands.
    heard.data_rung = RungCode{7};
    heard.evidence.channel_snr_db = std::numeric_limits<double>::quiet_NaN();
    keeper.note(heard);
    CHECK(keeper.rung() == RungCode{7} && keeper.heardSnrDb() == 12.5);
    // A frame that failed proves neither.
    heard.frame_kind = rx::RxEventKind::FrameFailed;
    heard.data_rung = RungCode{4};
    heard.evidence.channel_snr_db = -3.0;
    keeper.note(heard);
    CHECK(keeper.rung() == RungCode{7} && keeper.heardSnrDb() == 12.5);
    StationEvent dialled{};
    dialled.kind = StationEventKind::Calling;
    keeper.note(dialled);
    CHECK(keeper.rung() == kNoRung && !keeper.heardSnrDb());
}

// A reader on another thread never sees one publication's fields beside another's.
ULTRA_TEST(aStatusIsReadWhole) {
    StatusKeeper keeper;
    constexpr std::uint16_t kLast = 20'000;
    std::atomic<bool> done{false};
    std::thread control([&] {
        for (std::uint16_t i = 1; i <= kLast; ++i) {
            StationStatus next{};
            next.seq = i;
            next.transfer = TransferProgress{true, i, i};
            keeper.publish(next);
        }
        done = true;
    });
    bool whole = true;
    while (!done) {
        const StationStatus read = keeper.read();
        whole = whole && read.transfer.value_or(TransferProgress{}).done == read.seq;
    }
    control.join();
    CHECK(whole);
}

}  // namespace ultra::engine
