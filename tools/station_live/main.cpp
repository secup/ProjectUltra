// station_live: one StationCore, Threads, on a real sound card and a VOX-keyed radio - a v2 CONNECT
// on the air (docs/design/tools.md). It prints the station's events as they come.
//
//   station_live --list
//   station_live --me VE2ABC [--call W1AW] [--capture NAME] [--playback NAME] [--seconds 120]
//                [--take-calls 0|1] [--peak 0.5] [--vox-attack-ms 30] [--vox-hang-ms 500]
//                [--rx-recovery-ms 20] [--input-latency-ms M] [--output-latency-ms M]
//   station_live --self-test
//
// The command line is checked before any device opens (plan.hpp); the station answers calls only
// with --take-calls 1. Unset, each latency is the card's buffering, an estimate: the radio's own
// (its IF filter, its USB codec) is unknown to the station, as on any rig, and the protocol's
// guard absorbs it. At the end it stops answering, hangs up, and waits for the Disconnect.

#include <chrono>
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

#include "audio/sound_card.hpp"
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
    std::cout << "capture (the default first):\n";
    for (const std::string& name : devices->capture)
        std::cout << "  " << name << "\n";
    std::cout << "playback (the default first):\n";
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

// The events so far, printed; what they say of the call.
struct Watch {
    bool connected = false;

    void poll(engine::StationCore& core) {
        std::vector<engine::StationEvent> events(64);
        while (const std::size_t n = core.poll(events))
            for (const engine::StationEvent& event : std::span(events).first(n))
                take(event);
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
        connected =
            event.kind == Kind::Connected || (connected && event.kind != Kind::Disconnected);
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

// Whether the station can still hear: no card period lost, no sample dropped. Either is terminal
// (CardPeriods, StationCore::droppedSamples): the receiver never hears again.
bool hearing(const audio::SoundCard& card, const engine::StationCore& core) {
    return card.badPeriods() == 0 && core.droppedSamples() == 0;
}

// Runs for `seconds`, or until the station goes deaf, said the moment it does. True if it ran.
bool runFor(const audio::SoundCard& card, engine::StationCore& core, Watch& watch, double seconds) {
    const auto until = Clock::now() + std::chrono::duration<double>(seconds);
    while (Clock::now() < until) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        watch.poll(core);
        if (hearing(card, core)) continue;
        std::cerr << "station_live: the receiver stopped (bad card periods " << card.badPeriods()
                  << ", dropped samples " << core.droppedSamples()
                  << "): no call can be heard; ending\n";
        return false;
    }
    return true;
}

// Stops answering and hangs up; a call that was up gets its Disconnect on the air. True when the
// station settled - the hang-up carried out, its Disconnect played out, the radio released -
// within 20 s.
bool drain(engine::StationCore& core, Watch& watch) {
    (void)core.takeCalls(false);
    (void)core.hangUp();
    const auto until = Clock::now() + std::chrono::seconds(20);
    while (Clock::now() < until) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        watch.poll(core);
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
    if (plan.call) (void)station.core.call(*plan.call);
    Watch watch;
    const bool ran = runFor(*card, station.core, watch, plan.seconds);
    // A dropped sample leaves the card running: the drain still sends our Disconnect. A lost card
    // period stops the station's periods, so nothing more can go on the air.
    const bool quiet = card->badPeriods() == 0 && drain(station.core, watch);
    card->stop();
    station.core.stop();
    std::cout << (quiet ? "ended cleanly" : "ended with a transmission cut off or unconfirmed")
              << "; bad periods " << card->badPeriods() << ", dropped samples "
              << station.core.droppedSamples() << "\n";
    return ran && quiet && hearing(*card, station.core) ? 0 : 1;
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
