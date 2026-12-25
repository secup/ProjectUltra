// How far a transfer is, and how long the next one should take.

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "app/gui/desk.hpp"
#include "app/station_controller.hpp"
#include "app/words.hpp"
#include "check.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

ULTRA_TEST(aTransferHasNoBarBeforeItsFirstReceipt) {
    CHECK(transferText({.sending = true}) == "Sending, waiting for the first receipt");
    CHECK(!partDone({.sending = true, .total = 5000}));
    CHECK(transferText({.sending = true, .done = 1200, .total = 5000}) ==
          "Confirmed: 1.2 kB of 5.0 kB");
    CHECK_NEAR(partDone({.sending = true, .done = 1200, .total = 5000}).value_or(0.0), 0.24, 1e-9);
    CHECK(transferText({}) == "Receiving, nothing whole yet");
    CHECK(transferText({.done = 900}) == "Receiving: 900 bytes so far");
    CHECK(!partDone({.done = 900}));
    CHECK(transferText({.done = 900, .total = 1800}) == "Receiving: 900 bytes of 1.8 kB");
}

ULTRA_TEST(aSpeedIsWhatWasReceivedOverTheTimeItTook) {
    TransferSpeed speed;
    const auto look = [&speed](bool sending, std::uint32_t done, double seconds) {
        speed.look(1, engine::TransferProgress{.sending = sending, .done = done},
                   samplesFromSeconds(seconds));
        return speed.bitsPerSecond();
    };
    CHECK(!look(true, 0, 10.0) && !look(true, 0, 14.0));
    CHECK_NEAR(look(true, 1000, 18.0).value_or(0.0), 1000.0, 1e-9);
    // Between two receipts it stands, and between two transfers.
    CHECK_NEAR(look(true, 1000, 30.0).value_or(0.0), 1000.0, 1e-9);
    speed.look(1, std::nullopt, samplesFromSeconds(31.0));
    CHECK_NEAR(look(false, 0, 40.0).value_or(0.0), 1000.0, 1e-9);
    CHECK_NEAR(look(false, 500, 50.0).value_or(0.0), 400.0, 1e-9);
    // Another call's bytes are not counted on from this one's.
    speed.look(2, engine::TransferProgress{.sending = false, .done = 900},
               samplesFromSeconds(60.0));
    CHECK(!speed.bitsPerSecond());
}

ULTRA_TEST(aTimeAheadReadsInRoundWords) {
    const auto text = [](double seconds) { return durationText(seconds); };
    CHECK(text(3.0) == "less than 10 s" && text(37.0) == "about 40 s");
    CHECK(text(100.0) == "about 2 min" && text(29.0 * 60.0) == "about 29 min");
    CHECK(text(3.0 * 3600.0) == "about 3 h");
}

// One call ends and the next comes up between two looks: its speed starts from nothing.
ULTRA_TEST(aCallsSpeedIsNeverTheOneBefores) {
    SimulatedStations on;
    std::string error;
    const auto sendFile = [&on, &error] {
        CHECK(on.a.sendFile("W1AW", "log.bin", incompressible(24'000), error));
        CHECK(on.a.call("W1AW", error));
    };
    sendFile();
    CHECK(on.runUntil(300.0, [&on] { return on.b.snapshot().speed.measured_bps.has_value(); }));
    // B's frontend looks no more until the second call is up.
    const auto runBlind = [&on](CallPhase until) {
        for (int k = 0; k < 6000 && on.a.snapshot().call.phase != until; ++k) {
            on.air.run(samplesFromMs(50));
            on.a.update();
        }
        CHECK(on.a.snapshot().call.phase == until);
    };
    runBlind(CallPhase::Idle);
    sendFile();
    runBlind(CallPhase::Connected);
    on.b.update();
    CHECK(on.b.snapshot().call.phase == CallPhase::Connected);
    CHECK(!on.b.snapshot().speed.measured_bps);
}

ULTRA_TEST(bothStationsSeeAFileAdvance) {
    SimulatedStations on;
    std::string error;
    CHECK(on.a.sendFile("W1AW", "log.bin", incompressible(24'000), error));
    CHECK(on.a.call("W1AW", error));
    bool awaited = false;
    std::uint32_t sent = 0;
    std::uint32_t held = 0;
    bool forward = true;
    Speed sender;
    Speed receiver;
    CHECK(on.runUntil(300.0, [&] {
        const auto& sending = on.a.snapshot().call.transfer;
        const auto& receiving = on.b.snapshot().call.transfer;
        if (sending) {
            awaited = awaited || sending->done == 0;
            forward = forward && sending->sending && sending->done >= sent;
            sent = sending->done;
        }
        if (receiving) {
            forward = forward && !receiving->sending && receiving->done >= held;
            held = receiving->done;
        }
        if (sending && on.a.snapshot().speed.measured_bps) sender = on.a.snapshot().speed;
        if (receiving && on.b.snapshot().speed.measured_bps) receiver = on.b.snapshot().speed;
        return on.a.log().entries().front().progress == Progress::Delivered;
    }));
    // A clean channel moves about what the rung carries, having climbed to it.
    for (const Speed& seen : {sender, receiver}) {
        const double rung = seen.rung_bps.value_or(0.0);
        const double measured = seen.measured_bps.value_or(0.0);
        CHECK(rung > 1000.0 && measured > 0.3 * rung && measured < 1.5 * rung);
    }
    CHECK(awaited && forward && sent > 0 && held > 20'000);
    CHECK(on.runUntilIdle(300.0));
    CHECK(!on.a.snapshot().call.transfer && !on.b.snapshot().call.transfer);
    CHECK(!on.a.snapshot().speed.rung_bps && !on.a.snapshot().speed.measured_bps);
}

// Told from what an earlier call heard, and near what the call then takes.
ULTRA_TEST(aSendsTimeIsToldOnceItsStationWasHeard) {
    SimulatedStations on;
    std::string error;
    CHECK(on.a.sendText("W1AW", "hello", error));
    CHECK(!on.a.forecast("W1AW").snr_db && !on.a.forecast("W1AW").time);
    CHECK(on.a.call("W1AW", error) && on.runUntilIdle(300.0));
    CHECK(!on.a.forecast("W1AW").time);  // nothing waits
    CHECK(on.a.sendFile("W1AW", "log.bin", incompressible(12'000), error));
    const Forecast ahead = on.a.forecast("W1AW");
    CHECK(ahead.snr_db && ahead.time);
    if (!ahead.time) return;
    const double expected = ahead.time->setup_s + ahead.time->data_s;
    const SampleTime from = on.air.now();
    CHECK(on.a.call("W1AW", error));
    CHECK(on.runUntil(
        300.0, [&on] { return on.a.log().entries().back().progress == Progress::Delivered; }));
    const double took = secondsFromSamples(on.air.now() - from);
    CHECK(expected > 0.5 * took && expected < 2.0 * took);
    CHECK(!on.a.forecast("K1ABC").snr_db);
}

ULTRA_TEST(theDeskSaysHowLongTheNextCallTakes) {
    SimulatedStations on;
    gui::Desk desk(on.a, {});
    std::string error;
    desk.form.to = "W1AW";
    desk.form.text = "hello";
    desk.queueText();
    CHECK(desk.timeForCall() == "Not known how long: W1AW was not heard yet");
    desk.call();
    CHECK(on.runUntilIdle(300.0) && desk.timeForCall().empty());
    CHECK(on.a.sendFile("W1AW", "log.bin", incompressible(12'000), error));
    CHECK(desk.timeForCall().starts_with("Should take about "));
    desk.form.to.clear();
    CHECK(desk.timeForCall().empty());
}

}  // namespace ultra::app
