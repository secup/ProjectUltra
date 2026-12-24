// The station's duty meter and its opt-in warning (engine.md, Duty): a file transfer keys at about
// 90 % of a window it fills; with no limit set the station only reads it, with a 50 % limit set it
// warns once and clears once the transfer has left the window, and a key-down past the limit's
// longest is reported. The sender is never held: the transfer runs the same either way.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "audio/playout.hpp"
#include "base/rung.hpp"
#include "check.hpp"
#include "engine/data_geometry.hpp"
#include "engine/station_core.hpp"
#include "engine/station_pair.hpp"
#include "session/call_control.hpp"
#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"

namespace ultra::engine {

using namespace station_pair;  // NOLINT(google-build-using-namespace)

namespace {

constexpr RungCode kRung{5};
constexpr std::size_t kFileBytes = 15'000;  // several full bursts at kRung
// A window the transfer fills several times over.
constexpr SampleTime kWindow = SampleTime{40} * 48'000;
constexpr double kSeconds = 400.0;

struct Run {
    bool delivered = false;
    double max_duty = 0.0;
    double last_duty = 1.0;
    int key_downs = 0;
    std::ptrdiff_t data_bursts = 0;  // key-downs that carried DATA
    std::ptrdiff_t exceeded = 0;
    std::ptrdiff_t cleared = 0;
    std::ptrdiff_t too_long = 0;
    SampleTime exceeded_at = -1;
    SampleTime cleared_at = -1;
    SampleTime file_sent_at = -1;
};

// A sends the file to B and the call ends; then both idle until A's meter has read a whole window
// of silence.
Run transfer(std::optional<DutyLimit> limit) {
    StationSettings sender = ofdmSettingsFor("VE2ABC", 41, kRung);
    sender.duty_window = kWindow;
    sender.duty_limit = limit;
    Station a(sender);
    a.noise_floor = kNoClimbNoise;
    Station b(ofdmSettingsFor("W1AW", 43, kRung));
    const std::vector<std::uint8_t> file = fileOf(kFileBytes, 42);
    CHECK(a.core.sendFile(file));
    CHECK(a.core.call(callsignOf("W1AW")));
    Air air{0, 11, 22, kQuiet};
    Run out;
    CHECK(runUntil(a, b, air, kSeconds, [&] {
              out.max_duty = std::max(out.max_duty, a.core.duty());
              out.last_duty = a.core.duty();
              const SampleTime sent = a.timeOf(StationEventKind::FileSent);
              return sent >= 0 && b.saw(StationEventKind::Disconnected) &&
                     air.at > sent + 2 * kWindow;
          }) > 0.0);
    std::vector<std::uint8_t> received;
    out.delivered = b.core.takeFile(received) && received == file;
    out.key_downs = a.sent;
    out.data_bursts = std::count_if(a.data_frames_sent.begin(), a.data_frames_sent.end(),
                                    [](std::uint32_t frames) { return frames > 0; });
    out.exceeded = a.count(StationEventKind::DutyExceeded);
    out.cleared = a.count(StationEventKind::DutyCleared);
    out.too_long = a.count(StationEventKind::KeyDownTooLong);
    out.exceeded_at = a.timeOf(StationEventKind::DutyExceeded);
    out.cleared_at = a.timeOf(StationEventKind::DutyCleared);
    out.file_sent_at = a.timeOf(StationEventKind::FileSent);
    return out;
}

}  // namespace

// No limit: the meter reads the transfer's duty (a full burst of about 18 s against about 2 s of
// rest), falls to zero after it, and no warning is ever raised.
ULTRA_TEST(withNoLimitTheMeterReadsTheTransferAndNothingWarns) {
    const Run run = transfer(std::nullopt);
    CHECK(run.delivered);
    CHECK(run.max_duty > 0.8 && run.max_duty <= 1.0);
    CHECK(run.last_duty == 0.0);
    CHECK(run.exceeded == 0 && run.cleared == 0 && run.too_long == 0);
}

// A 50 % limit: one warning while the file goes, one clear after the transfer has left the window,
// and the sender keyed exactly as with no limit.
ULTRA_TEST(aFiftyPercentLimitWarnsOnceAndClears) {
    const Run free = transfer(std::nullopt);
    const Run limited = transfer(DutyLimit{.fraction = 0.5, .longest = kMaxBurstSamples});
    CHECK(limited.delivered && limited.key_downs == free.key_downs);
    CHECK(limited.exceeded == 1 && limited.cleared == 1 && limited.too_long == 0);
    CHECK(limited.exceeded_at < limited.file_sent_at);
    CHECK(limited.cleared_at > limited.file_sent_at);
}

// A limit whose longest key-down is shorter than a full burst: each DATA burst (about 18 s) is
// reported, and so is the closing Disconnect with its Ident behind it (two spread control frames,
// longer than 10 s together); no shorter key-down is, and the transfer still goes as it would.
ULTRA_TEST(aKeyDownPastTheLimitsLongestIsReported) {
    const Run free = transfer(std::nullopt);
    const Run limited = transfer(DutyLimit{.fraction = 1.0, .longest = SampleTime{10} * 48'000});
    CHECK(limited.delivered && limited.key_downs == free.key_downs);
    const SampleTime closing =
        tx::robustFrameSamples(
            Band::Wide, tx::kControlModulation,
            tx::controlCode(tx::kControlModulation, wire::kShortContentBytes).air_bits) +
        session::CallControl::longFrameSamples(Band::Wide);
    CHECK(closing > SampleTime{10} * 48'000);
    CHECK(limited.data_bursts > 1 && limited.too_long == limited.data_bursts + 1);
    CHECK(limited.exceeded == 0);
}

// A VOX radio stays keyed through its hang: a redial during a closing Ident, which nothing answers,
// keys inside the Ident's hang, and the radio radiates it from its first sample (the meter took a
// second attack off it). The span reported is the air's: silent just before it (the hang), its lead
// audible from its first samples, and its end the key-down's.
ULTRA_TEST(aRedialInsideTheVoxHangIsMeteredWhole) {
    StationSettings settings = settingsFor("VE2ABC", 41);
    settings.short_attempts = 1;
    settings.keying.method = audio::KeyingMethod::Vox;
    settings.keying.vox_attack = 4800;
    settings.keying.vox_hang = 24000;
    settings.duty_window = SampleTime{120} * 48'000;
    settings.duty_limit = DutyLimit{.fraction = 1.0, .longest = 1};  // every key-down reported
    Station a(settings);
    Station b(settingsFor("K9XYZ", 43));  // not the station called: nothing answers
    CHECK(a.core.call(callsignOf("W1AW")));
    Air air{0, 11, 22, kQuiet};
    const auto key_downs_reach = [&](int count) {
        while (a.sent < count && air.at < SampleTime{60} * 48'000)
            step(a, b, air, air.level);
        return a.sent == count;
    };
    for (int p = 0; p < 99; ++p)
        step(a, b, air, air.level);
    CHECK(a.core.hangUp() && key_downs_reach(1));
    const std::size_t signature = a.air.size();
    while ((a.air.size() < signature + 48'000 || a.air.back() == 0.0F) &&
           air.at < SampleTime{60} * 48'000)
        step(a, b, air, air.level);
    CHECK(a.core.call(callsignOf("K1ABC")) && key_downs_reach(3));
    CHECK(a.too_long.size() == 3);
    if (a.too_long.size() != 3) return;
    const StationEvent& second = a.too_long.back();
    const SampleTime start = second.at - second.key_down;
    CHECK(start > a.too_long[1].at && start < a.too_long[1].at + settings.keying.vox_hang);
    CHECK(a.airAt(start - 1) == 0.0F);  // the hang: keyed, nothing to radiate
    CHECK(a.airAt(start) != 0.0F || a.airAt(start + 1) != 0.0F);
    // The key-down's last sample closes its ramp at zero; the one before it is the last audible.
    CHECK(a.airAt(second.at - 2) != 0.0F && a.airAt(second.at - 1) == 0.0F &&
          a.airAt(second.at) == 0.0F);
}

}  // namespace ultra::engine
