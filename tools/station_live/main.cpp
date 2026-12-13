// station_live: one StationCore, Threads, on a real sound card and a VOX-keyed radio - a v2 CONNECT
// on the air (docs/design/tools.md). It prints the station's events as they come.
//
//   station_live --list
//   station_live --me VE2ABC [--call W1AW] [--capture NAME] [--playback NAME] [--seconds 120]
//                [--take-calls 0|1] [--peak 0.5] [--vox-attack-ms 30] [--vox-hang-ms 500]
//                [--rx-recovery-ms 20] [--input-latency-ms M] [--output-latency-ms M]
//                [--send-file PATH (with --call)] [--save-file PATH (with --take-calls 1)]
//   station_live --self-test
//
// The command line is checked before any device opens (plan.hpp); the station answers calls only
// with --take-calls 1. Unset, each latency is the card's buffering, an estimate: the radio's own
// (its IF filter, its USB codec) is unknown to the station, as on any rig, and the protocol's
// guard absorbs it. At the end it stops answering, hangs up, and waits for the Disconnect.
// A caller with --send-file sends it once connected and ends at its transfer's end: FileSent
// (printed with the goodput over Connected -> FileSent on the card's clock, transfer_sweep's
// span; the run's success), TransferFailed or CallFailed. An answerer with --save-file writes each
// file it receives, never over another. A connected file run outlives --seconds (keepRunning).

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <iostream>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "audio/card_watchdog.hpp"
#include "audio/sound_card.hpp"
#include "base/sample_time.hpp"
#include "engine/station_core.hpp"
#include "station_live/plan.hpp"

namespace ultra::live {

namespace {

using Clock = std::chrono::steady_clock;

int list() {
    std::string error;
    const std::optional<audio::CardDevices> devices = audio::listCardDevices(error);
    if (!devices) {
        std::cerr << "station_live: " << error << "\n";
        return 1;
    }
    const auto heading = [](const char* direction, bool known) {
        std::cout << direction
                  << (known ? " (the default first):\n"
                            : " (the system default unknown here: name one; unnamed, the "
                              "backend picks at open where it then holds still, and refuses "
                              "where it would follow the system's):\n");
    };
    heading("capture", devices->capture_default);
    for (const std::string& name : devices->capture)
        std::cout << "  " << name << "\n";
    heading("playback", devices->playback_default);
    for (const std::string& name : devices->playback)
        std::cout << "  " << name << "\n";
    return 0;
}

const char* endName(engine::TransferEnd end) {
    switch (end) {
        case engine::TransferEnd::None:
            return "none";
        case engine::TransferEnd::SendsSpent:
            return "sends spent";
        case engine::TransferEnd::NoProgress:
            return "no progress";
        case engine::TransferEnd::LinkLost:
            return "link lost";
        case engine::TransferEnd::FileCorrupt:
            return "file corrupt";
        case engine::TransferEnd::PeerClosed:
            return "peer closed";
    }
    return "?";
}

const char* kindName(engine::StationEventKind kind) {
    switch (kind) {
        case engine::StationEventKind::Calling:
            return "Calling";
        case engine::StationEventKind::Connected:
            return "Connected";
        case engine::StationEventKind::CallFailed:
            return "CallFailed";
        case engine::StationEventKind::Disconnected:
            return "Disconnected";
        case engine::StationEventKind::FrameHeard:
            return "FrameHeard";
        case engine::StationEventKind::FrameSent:
            return "FrameSent";
        case engine::StationEventKind::FileSent:
            return "FileSent";
        case engine::StationEventKind::FileReceived:
            return "FileReceived";
        case engine::StationEventKind::TransferFailed:
            return "TransferFailed";
        case engine::StationEventKind::AckHeard:
            return "AckHeard";
    }
    return "?";
}

// The events so far, printed; what they say of the call and of its file.
struct Watch {
    Progress progress;
    std::optional<SampleTime> connected_at;  // the first Connected, the goodput's start
    std::size_t file_bytes = 0;              // the file this station sends (0: none)
    const std::string* save_path = nullptr;  // where a received file goes (null: nowhere)
    int saved = 0;                           // files received so far
    bool save_failed = false;

    void poll(engine::StationCore& core) {
        std::vector<engine::StationEvent> events(64);
        while (const std::size_t n = core.poll(events))
            for (const engine::StationEvent& event : std::span(events).first(n)) {
                take(event);
                file(core, event);
            }
    }

    // The transfer's ends: the sender's goodput, the receiver's file saved.
    void file(engine::StationCore& core, const engine::StationEvent& event) {
        using Kind = engine::StationEventKind;
        if (event.kind == Kind::Connected && !connected_at) connected_at = event.at;
        progress.sent = progress.sent || event.kind == Kind::FileSent;
        progress.failed =
            progress.failed || event.kind == Kind::TransferFailed || event.kind == Kind::CallFailed;
        if (event.kind == Kind::FileSent && connected_at && event.at > *connected_at) {
            const double span = static_cast<double>(event.at - *connected_at) / 48000.0;
            std::cout << "  sent " << file_bytes << " bytes in " << span
                      << " s from Connected: " << 8.0 * static_cast<double>(file_bytes) / span
                      << " bps\n"
                      << std::flush;
        }
        if (event.kind != Kind::FileReceived) return;
        std::vector<std::uint8_t> bytes;
        if (!core.takeFile(bytes)) return;
        std::cout << "  received " << bytes.size() << " bytes";
        if (save_path != nullptr) {
            const std::string path = savedPathOf(*save_path, ++saved);
            const SaveResult result = saveReceived(path, bytes);
            save_failed = save_failed || result != SaveResult::Saved;
            if (result == SaveResult::Saved) std::cout << ", saved to " << path;
            if (result == SaveResult::KeptStaged)
                std::cout << ", NOT saved to " << path << " (a file is there): kept at " << path
                          << ".part";
            if (result == SaveResult::NotWritten) std::cout << ", NOT saved to " << path;
        }
        std::cout << "\n" << std::flush;
    }

    void take(const engine::StationEvent& event) {
        using Kind = engine::StationEventKind;
        std::cout << static_cast<double>(event.at) / 48000.0 << " s  " << kindName(event.kind);
        if (event.kind == Kind::FrameHeard) {
            const bool decoded = event.frame_kind == rx::RxEventKind::FrameDecoded;
            std::cout << (decoded ? " decoded" : " failed") << ", SNR "
                      << event.evidence.channel_snr_db << " dB, CFO " << event.evidence.cfo_hz
                      << " Hz";
        }
        if (event.kind == Kind::TransferFailed)
            std::cout << " (" << endName(event.transfer_end) << ")";
        std::cout << "\n" << std::flush;
        progress.connected = event.kind == Kind::Connected ||
                             (progress.connected && event.kind != Kind::Disconnected);
    }
};

// The card's callback is the station's.
class Station : public audio::CardCallback {
   public:
    explicit Station(const engine::StationSettings& settings) : core(settings) {}
    bool period(std::span<const float> heard, std::span<float> played) override {
        return core.period(heard, played);
    }
    engine::StationCore core;
};

constexpr auto kPoll = std::chrono::milliseconds(50);
constexpr SampleTime kPollSamples = 2400;  // kPoll at 48 kHz
// A card's first period after start: backends start in tens of milliseconds; a card silent a whole
// second after its start is not working.
constexpr SampleTime kCardStartAllowance = 48000;

// The station's ears: the card and the station's own receive path, watched from the control
// thread. Every fault is terminal: the receiver never hears again.
class Ears {
   public:
    Ears(const audio::SoundCard& card, const engine::StationCore& core, std::size_t period_samples)
        : card_(card),
          core_(core),
          watchdog_(kCardStartAllowance,
                    audio::cardStallBound(period_samples, card.bufferedSamples(), kPollSamples)),
          started_(Clock::now()) {}

    // Empty while the card runs the station's periods; else why it does not (lost, stalled, a bad
    // period). Independent of the receiver: a dropped sample leaves the card running.
    std::string cardFault() {
        const auto elapsed = std::chrono::duration<double>(Clock::now() - started_).count();
        const bool stalled =
            watchdog_.stalled(card_.periodsDelivered(), static_cast<SampleTime>(elapsed * 48000.0));
        if (card_.loss() == audio::CardLoss::Stopped)
            return "the sound card is gone (its backend stopped it: unplugged or invalidated)";
        if (card_.loss() == audio::CardLoss::Rerouted)
            return "the sound card was moved to another device";
        if (stalled) return "the sound card stopped delivering periods";
        if (card_.badPeriods() != 0)
            return "bad card periods " + std::to_string(card_.badPeriods());
        return {};
    }

    // After the card stopped (Codex on fe666cc9): what its latched counters say, with no stall test
    // against a card we stopped. A fault between the last poll and the stop is seen here.
    std::string finalFault() const {
        if (card_.loss() != audio::CardLoss::None) return "the sound card was lost at the end";
        if (card_.badPeriods() != 0)
            return "bad card periods " + std::to_string(card_.badPeriods());
        if (core_.droppedSamples() != 0)
            return "dropped samples " + std::to_string(core_.droppedSamples());
        return {};
    }

    // Empty while the station can hear; else why it cannot: a card fault, or a dropped sample.
    std::string deafness() {
        std::string why = cardFault();
        if (why.empty() && core_.droppedSamples() != 0)
            why = "dropped samples " + std::to_string(core_.droppedSamples());
        return why;
    }

   private:
    const audio::SoundCard& card_;
    const engine::StationCore& core_;
    audio::CardWatchdog watchdog_;
    Clock::time_point started_;
};

// Runs while keepRunning says so (--seconds, or a file run's connected call past it), or until
// the station goes deaf, said the moment it does. True unless it went deaf.
bool runFor(Ears& ears, engine::StationCore& core, Watch& watch, double seconds) {
    const auto until = Clock::now() + std::chrono::duration<double>(seconds);
    while (keepRunning(watch.progress, Clock::now() >= until)) {
        std::this_thread::sleep_for(kPoll);
        watch.poll(core);
        const std::string why = ears.deafness();
        if (why.empty()) continue;
        std::cerr << "station_live: the receiver stopped (" << why
                  << "): no call can be heard; ending\n";
        return false;
    }
    return true;
}

// Stops answering and hangs up; a call that was up gets its Disconnect on the air. True when the
// station settled - the hang-up carried out, its Disconnect played out, the radio released -
// within 20 s; false at once when the card stops running the station's periods.
bool drain(engine::StationCore& core, Watch& watch, Ears& ears) {
    (void)core.takeCalls(false);
    (void)core.hangUp();
    const auto until = Clock::now() + std::chrono::seconds(20);
    while (Clock::now() < until) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        watch.poll(core);
        if (!ears.cardFault().empty()) return false;
        if (core.settled()) return true;
    }
    return false;
}

int live(const Plan& plan) {
    Station station(plan.settings);
    std::string error;
    const std::unique_ptr<audio::SoundCard> card =
        audio::SoundCard::open(plan.card, station, error);
    if (!card) {
        std::cerr << "station_live: " << error << "\n";
        return 1;
    }
    std::cout << "capture: " << card->captureName() << "\nplayback: " << card->playbackName()
              << "\nlatency in/out (estimates): "
              << static_cast<double>(plan.settings.keying.input_latency) / 48.0 << " / "
              << static_cast<double>(plan.settings.keying.output_latency) / 48.0
              << " ms\nanswering calls: " << (plan.settings.take_calls ? "yes" : "no") << "\n";
    station.core.start();
    if (!card->start(error)) {
        std::cerr << "station_live: " << error << "\n";
        return 1;
    }
    Ears ears(*card, station.core, plan.card.period_samples);  // its clock from the card's start
    Watch watch;
    watch.progress.sends = plan.file.has_value();
    watch.progress.saves = plan.save_path.has_value();
    bool commanded = true;
    if (plan.file) {
        watch.file_bytes = plan.file->size();
        commanded = station.core.sendFile(*plan.file);  // before the call: sent once it connects
    }
    if (plan.save_path) watch.save_path = &*plan.save_path;
    if (plan.call) commanded = station.core.call(*plan.call) && commanded;
    // A command the station refused (its queue full) is a run that cannot do what it was asked.
    watch.progress.failed = watch.progress.failed || (plan.file && !commanded);
    if (!commanded) std::cerr << "station_live: the station refused a command\n";
    const bool ran = runFor(ears, station.core, watch, plan.seconds);
    // A dropped sample leaves the card running: the drain still sends our Disconnect. A card that
    // stopped running the station's periods can put nothing more on the air.
    const bool quiet = ears.cardFault().empty() && drain(station.core, watch, ears);
    std::string why = ears.deafness();  // the watchdog's verdict, while the card still runs
    card->stop();
    station.core.stop();
    if (why.empty()) why = ears.finalFault();
    std::cout << (quiet ? "ended cleanly" : "ended with a transmission cut off or unconfirmed")
              << "; " << (why.empty() ? "the receiver heard throughout" : why) << "; bad periods "
              << card->badPeriods() << ", dropped samples " << station.core.droppedSamples()
              << "\n";
    const bool delivered = fileDelivered(watch.progress);
    if (!delivered) std::cout << "the file was not delivered (no FileSent)\n";
    return ran && quiet && why.empty() && !watch.save_failed && delivered && commanded ? 0 : 1;
}

}  // namespace

}  // namespace ultra::live

int main(int argc, char** argv) {
    try {
        const std::vector<std::string> args(argv + 1, argv + argc);
        std::string error;
        const std::optional<ultra::live::Plan> plan = ultra::live::planOf(args, error);
        if (!plan) {
            std::cerr << "station_live: " << error << "\n";
            return 2;
        }
        if (plan->self_test) return ultra::live::selfTest() == 0 ? 0 : 1;
        if (plan->list) return ultra::live::list();
        return ultra::live::live(*plan);
    } catch (const std::exception& error) {  // a failed allocation
        std::fprintf(stderr, "station_live: %s\n", error.what());
        return 2;
    } catch (...) {  // the handlers print with fprintf, which throws nothing
        std::fputs("station_live: an unknown exception\n", stderr);
        return 2;
    }
}
