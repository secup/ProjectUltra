// station_live: one StationCore, Threads, on a real sound card and radio - a v2 CONNECT on the
// air (docs/design/tools.md). It prints the station's events as they come.
//
//   station_live --version
//   station_live --list        the sound cards and serial ports, none opened
//   station_live --radios      the radios Hamlib knows, by number and name
//   station_live --me VE2ABC [--call W1AW] [--capture NAME] [--playback NAME] [--seconds 120]
//                [--take-calls 0|1] [--peak 0.5] [--vox-attack-ms 30] [--vox-hang-ms 500]
//                [--keying vox|rts|dtr|cat] [--radio NAME] [--keying-port PORT|HOST:PORT]
//                [--keying-baud B] [--keying-audio data|mic] [--cat-lines low|high]
//                [--cat-port NAME]
//                [--command-latency-ms M] [--tx-delay-ms 30] [--ptt-tail-ms 20]
//                [--recording-folder FOLDER] [--keep-open 0|1]
//                [--listen-first 1|0]
//                [--rx-recovery-ms 20] [--input-latency-ms M] [--output-latency-ms M]
//   station_live --self-test
//
// The command line is checked before any device opens (plan.hpp); the station answers calls only
// with --take-calls 1. Unset, the latencies are the app's estimates (app/operator_settings.hpp):
// the radio's own (its IF filter, its USB codec) is unknown to the station, as on any rig, and the
// protocol's guard absorbs it. At the end it stops answering, hangs up, and waits for the
// Disconnect.

#include <chrono>
#include <cmath>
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

#include "app/card.hpp"
#include "app/radio.hpp"
#include "app/version.hpp"
#include "audio/ptt.hpp"
#include "audio/sound_card.hpp"
#include "base/sample_time.hpp"
#include "engine/station_core.hpp"
#include "rig/radio_models.hpp"
#include "rig/radio_settings.hpp"
#include "rig/radio_use.hpp"
#include "station_live/plan.hpp"
#include "sweep_common/end_name.hpp"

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
    std::cout << "serial ports:\n";
    for (const std::string& name : audio::listSerialPorts())
        std::cout << "  " << name << "\n";
    return 0;
}

int radios() {
    for (const rig::RadioModel& model : rig::radioModels())
        std::cout << model.number << "  " << rig::radioTitle(model) << "  (" << model.status
                  << ")\n";
    return 0;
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
        case engine::StationEventKind::Yielded:
            return "Yielded";
        case engine::StationEventKind::IncomingCall:
            return "IncomingCall";
        case engine::StationEventKind::IncomingGone:
            return "IncomingGone";
        case engine::StationEventKind::FrameHeard:
            return "FrameHeard";
        case engine::StationEventKind::FrameSent:
            return "FrameSent";
        case engine::StationEventKind::ItemsTaken:
            return "ItemsTaken";
        case engine::StationEventKind::ItemsDropped:
            return "ItemsDropped";
        case engine::StationEventKind::FileSent:
            return "FileSent";
        case engine::StationEventKind::FileReceived:
            return "FileReceived";
        case engine::StationEventKind::TransferFailed:
            return "TransferFailed";
        case engine::StationEventKind::AckHeard:
            return "AckHeard";
        case engine::StationEventKind::ControlSent:
            return "ControlSent";
        case engine::StationEventKind::PeerIdentified:
            return "PeerIdentified";
        case engine::StationEventKind::DecodeWork:
            return "DecodeWork";
        case engine::StationEventKind::RenderLate:
            return "RenderLate";
        case engine::StationEventKind::DutyExceeded:
            return "DutyExceeded";
        case engine::StationEventKind::DutyCleared:
            return "DutyCleared";
        case engine::StationEventKind::KeyDownTooLong:
            return "KeyDownTooLong";
        case engine::StationEventKind::IdentSettled:
            return "IdentSettled";
    }
    return "?";
}

// The events so far, printed; what they say of the call.
struct Watch {
    bool connected = false;
    long duty_shown = -1;  // the duty meter's last printed reading, in whole percent

    void poll(engine::StationCore& core) {
        std::vector<engine::StationEvent> events(64);
        while (const std::size_t n = core.poll(events))
            for (const engine::StationEvent& event : std::span(events).first(n))
                take(event);
        meter(core);
    }

    // The duty meter, always shown: a line each time its whole-percent reading moves.
    void meter(const engine::StationCore& core) {
        const long duty = std::lround(core.duty() * 100.0);
        if (duty == duty_shown) return;
        duty_shown = duty;
        std::cout << static_cast<double>(core.now()) / 48000.0 << " s  duty " << duty << " %\n"
                  << std::flush;
    }

    void take(const engine::StationEvent& event) {
        using Kind = engine::StationEventKind;
        std::cout << secondsFromSamples(event.at) << " s  " << kindName(event.kind);
        if (event.kind == Kind::FrameHeard) {
            const bool decoded = event.frame_kind == rx::RxEventKind::FrameDecoded;
            std::cout << (decoded ? " decoded" : " failed") << ", SNR "
                      << event.evidence.channel_snr_db << " dB, CFO " << event.evidence.cfo_hz
                      << " Hz";
        }
        if (event.call_failure == session::CallFailure::FrequencyBusy)
            std::cout << ": the frequency stayed in use";
        if (event.call_failure == session::CallFailure::NoAudio)
            std::cout << ": no audio comes in, so the frequency cannot be judged";
        if (event.kind == Kind::TransferFailed)
            std::cout << " (" << sweep::endName(event.transfer_end) << ")";
        if (event.kind == Kind::DecodeWork)
            std::cout << ": " << event.work.reads << " reads, " << event.work.rereads << " rereads";
        if (event.kind == Kind::DutyExceeded || event.kind == Kind::DutyCleared)
            std::cout << ": duty " << std::lround(event.duty * 100.0) << " % over the window";
        if (event.kind == Kind::IdentSettled)
            std::cout << (event.ident_owed ? ": the callsign is still owed" : ": none is owed");
        if (event.kind == Kind::KeyDownTooLong)
            std::cout << ": " << static_cast<double>(event.key_down) / 48000.0 << " s on the air";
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

constexpr auto kPoll = std::chrono::milliseconds(50);

// Empty while the station can hear; else why it cannot: the radio's fault, or a dropped sample
// (which leaves the card running). Terminal: the receiver never hears again.
std::string deafness(app::Radio& radio, const engine::StationCore& core) {
    std::string why = radio.fault();
    if (why.empty() && core.droppedSamples() != 0)
        why = "dropped samples " + std::to_string(core.droppedSamples());
    return why;
}

// Runs for `seconds`, or until the station goes deaf, said the moment it does. True if it ran.
bool runFor(app::Radio& radio, engine::StationCore& core, Watch& watch, double seconds) {
    const auto until = Clock::now() + std::chrono::duration<double>(seconds);
    while (Clock::now() < until) {
        std::this_thread::sleep_for(kPoll);
        watch.poll(core);
        (void)radio.followDial(core);  // not taken: at the next look
        const std::string why = deafness(radio, core);
        if (why.empty()) continue;
        std::cerr << "station_live: the receiver stopped (" << why
                  << "): no call can be heard; ending\n";
        return false;
    }
    return true;
}

// Stops answering and hangs up; a call that was up gets its Disconnect on the air. True when the
// station settled - the hang-up carried out, its Disconnect played out, the radio released -
// within two minutes; false at once when the card stops running the station's periods.
bool drain(engine::StationCore& core, Watch& watch, app::Radio& radio) {
    (void)core.takeCalls(session::Answering::Off);
    (void)core.hangUp();
    const auto until = Clock::now() + std::chrono::seconds(120);
    while (Clock::now() < until) {
        std::this_thread::sleep_for(kPoll);
        watch.poll(core);
        if (!radio.fault().empty()) return false;
        if (core.settled()) return true;
    }
    return false;
}

// A card typed in part becomes the one name that holds it: the station opens whole names.
bool nameCards(audio::SoundCardConfig& card, std::string& error) {
    if (card.capture.empty() && card.playback.empty()) return true;
    const std::optional<audio::CardDevices> devices = audio::listCardDevices(error);
    if (!devices) return false;
    const auto whole = [&error](std::string& name, const std::vector<std::string>& names) {
        if (name.empty()) return true;
        const std::optional<std::size_t> at = audio::pickCardDevice(names, name, error);
        if (at) name = names[*at];
        return at.has_value();
    };
    return whole(card.capture, devices->capture) && whole(card.playback, devices->playback);
}

int live(const Plan& plan) {
    const app::Machine machine = app::thisMachine();
    app::StationPlan opened = plan.station;
    opened.station.seed = machine.seed();
    Station station(opened.station);
    std::string error;
    const auto use = [&station] { return rig::radioUse(station.core); };
    std::unique_ptr<app::Radio> radio;
    if (nameCards(opened.card, error)) radio = app::Radio::open(machine, opened, station, error);
    if (!radio || !radio->connect(machine, opened, use, {}, error)) {
        std::cerr << "station_live: " << error << "\n";
        return 1;
    }
    std::cout << "capture: " << radio->captureName() << "\nplayback: " << radio->playbackName()
              << "\nlatency in/out (estimates): "
              << static_cast<double>(opened.station.keying.input_latency) / 48.0 << " / "
              << static_cast<double>(opened.station.keying.output_latency) / 48.0
              << " ms\nanswering calls: "
              << (opened.station.answering == session::Answering::Automatic ? "yes" : "no") << "\n";
    station.core.start();
    if (!radio->start(error)) {
        std::cerr << "station_live: " << error << "\n";
        return 1;
    }
    if (!plan.station.station.listen_first) std::cout << "Listening before a call is off.\n";
    if (plan.call) (void)station.core.call(*plan.call, 1, plan.keep_open);
    Watch watch;
    const bool ran = runFor(*radio, station.core, watch, plan.seconds);
    // A dropped sample leaves the card running: the drain still sends our Disconnect. A card that
    // stopped running the station's periods can put nothing more on the air.
    const bool quiet = radio->fault().empty() && drain(station.core, watch, *radio);
    radio->stop();
    station.core.stop();
    const std::string why = deafness(*radio, station.core);  // up to the stop
    if (radio->mayTransmit())
        std::cerr << "station_live: UNKEY THE RADIO BY HAND: it does not answer the command that "
                     "releases it\n";
    if (const std::optional<double> slowest = radio->slowestCommandMs())
        std::cout << "slowest keying command: " << *slowest << " ms\n";
    if (station.core.recordingFailed() || station.core.recordingLost() != 0)
        std::cout << "the recording is not whole: " << station.core.recordingLost()
                  << " samples missing"
                  << (station.core.recordingFailed() ? ", and it stopped early" : "") << "\n";
    std::cout << (quiet ? "ended cleanly" : "ended with a transmission cut off or unconfirmed")
              << "; " << (why.empty() ? "the receiver heard throughout" : why) << "\n";
    return ran && quiet && why.empty() && !radio->mayTransmit() ? 0 : 1;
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
        if (plan->version) {
            std::cout << "station_live " << ultra::app::version() << "\n";
            return 0;
        }
        if (plan->radios) return ultra::live::radios();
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
