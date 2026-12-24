#pragma once

// A station's settings (StationSettings) and what they must hold before it is built
// (validStationSettings, station_settings.cpp): how it runs, what its machine costs, its radio's
// keying, its operator's band, rung and duty, and a harness's seams (docs/design/engine.md).

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <vector>

#include "audio/playout.hpp"
#include "base/band.hpp"
#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/ofdm_wishes.hpp"
#include "link/turns.hpp"
#include "rate/ofdm_controller.hpp"
#include "rx/read_budget.hpp"
#include "session/call_control.hpp"
#include "sync/chirp.hpp"
#include "wire/station.hpp"

namespace ultra::engine {

enum class Threading : std::uint8_t {
    // period() runs the receiver and the control step itself, on the period's audio: a run is a
    // pure function of the audio in and the settings, so the simulator is exact and runs faster
    // than real time.
    Inline,
    // period() only moves samples; start() runs the receiver and control threads (SPEC, Threads
    // and clock). For a real sound card.
    Threads,
};

// The most a station takes, in samples of real time, at worst: rx's own costs, an OFDM member's
// read and re-read, and each robust modem's read and further pass (its row of the robust-modem
// table).
struct DecodeCosts {
    rx::OfdmReadCosts ofdm{};
    rx::RobustCostTable robust{};
};

// The slowest supported station's (a Pi 5), measured loaded and scaled to its throttled clock
// (engine.md, Decode costs). Robust rows follow phy::kRobustModulations, DQPSK then spread.
inline constexpr DecodeCosts kSlowestStationDecodeCosts{
    .ofdm = {.read = 18'144, .reread = 19'152},
    .robust = {{{.read = 2'816, .pass = 963}, {.read = 13'838, .pass = 785}}}};

// A harness's one stalled render (a preemption; never the app's): frame `frame` (0 the head) of
// the station's streamed burst `burst` (0 its first) takes `cost` instead. Inline models it;
// Threads holds the render until the card has moved `cost` samples.
struct RenderStall {
    std::size_t burst = 0;
    std::size_t frame = 0;
    SampleTime cost = 0;
};

// What rendering one OFDM frame alone (a member, or a burst's head) takes this machine, in samples
// of real time: Inline's model of the renderer, as DecodeCosts is of the receiver; the declared
// worst case is StationSettings::frame_render_bound. Threads measures real time and ignores
// `frame`; a stall it honours on the card's clock.
struct RenderCosts {
    SampleTime frame = 0;
    std::optional<RenderStall> stall;
};

// The slowest supported station's (a Pi 5): its declared bound until its measured render cost
// lands (engine.md, Streaming a burst).
inline constexpr RenderCosts kSlowestStationRenderCosts{.frame = 12'000, .stall = std::nullopt};

// A rig's duty rating as its operator enters it (engine.md, Duty): the largest fraction of the
// duty window its transmitter may be keyed, and the longest single key-down. The station warns past
// it and never holds the sender.
struct DutyLimit {
    double fraction = 1.0;  // in (0, 1]
    SampleTime longest = 0;
};

// The duty meter's window: five minutes, a heatsink's time scale and how rigs are rated ("X % over
// N minutes"); a rating over another window sets its own.
inline constexpr SampleTime kDefaultDutyWindow = SampleTime{300} * 48'000;

inline constexpr SampleTime kDefaultIdentifyEvery = SampleTime{600} * 48'000;
// The shortest interval: an Ident goes some turns ahead of its due time, and the callee answers
// one only session::kNamingAfter into the call.
inline constexpr SampleTime kMinIdentifyEvery = SampleTime{300} * 48'000;

struct StationSettings {
    wire::Callsign callsign;
    double peak = 0.5;  // the transmit analytic envelope's largest value, in full scale
    audio::KeyingTiming keying;
    // The duty meter's window, and the rig's limit if its operator entered one. None by default:
    // the operator's power setting is the real control (data runs at about half power, where a PA
    // rated 50 % at full power runs near continuously), and a default limit would fire on every
    // file transfer.
    SampleTime duty_window = kDefaultDutyWindow;
    std::optional<DutyLimit> duty_limit;
    Threading threading = Threading::Inline;
    // The longest the receiver may take to emit a frame's event after the frame's last sample
    // arrived (C_max). Inline holds what the receiver reports this long before control sees it, a
    // robust frame's event until its reads end at decode_costs instead, so a reply timed too
    // tightly for a real station's threads fails in the simulator too.
    SampleTime decode_bound = 0;
    // The longest this station takes to render one OFDM frame alone (a member, or a burst's head),
    // in samples of real time, at worst: what rendering ahead may spend is budgeted from it
    // (data_geometry.hpp, framesRenderedAhead). The default is the slowest supported station's
    // (a Pi 5, ~3-4x the Windows desktop's 30-90 ms per frame), with margin.
    SampleTime frame_render_bound = 12'000;
    // R: the longest this station takes from a key-down's decision to the first prefix of its
    // frames that can play, in samples of real time, at worst (engine.md, Turn timing). Inline
    // holds every key-down's frames that long after its decision, rounded up to a callback start,
    // as it holds the receiver's events decode_bound; a VOX lead-in grows to fill the wait.
    // answerLateness charges the longer of R and the key-up. 0, the default, renders at once.
    SampleTime render_bound = 0;
    // Records everything heard and played into files in this folder (audio::Recorder), as evidence
    // of a test on the air. Unset, the default: nothing is written.
    std::optional<std::filesystem::path> record_to = std::nullopt;
    // The call trace's room (call_trace.hpp): 0, off, records nothing. A tool sizes it for what it
    // drains between takeTraces calls; a record finding it full is lost, latching traceOverflowed.
    std::size_t trace_capacity = 0;
    // This platform's decode costs (docs/design/engine.md, Decode costs): rx runs a member's
    // alternate CFO read and its re-read only while they fit its budget. The default costs
    // nothing (the simulator's station, which reads everything); a real station sets its own.
    DecodeCosts decode_costs{};
    // This machine's render cost (RenderCosts): Inline renders a streamed burst's frames at it,
    // against the deadlines frame_render_bound sets. The default costs nothing; a station that
    // renders slower than it declares stops its burst early (engine.md, Streaming a burst).
    // validStationSettings checks only that it is not negative, never that frame_render_bound
    // covers it: a machine slower than its declaration is the fault this models, unlike
    // decode_costs, where a bound below the costs is the configuration's own error.
    RenderCosts render_costs{};
    // The longest this station keys inside a call without its callsign on the air: ten minutes, the
    // common rule; the operator sets the one that holds where they are. 0: only at a call's ends.
    SampleTime identify_every = kDefaultIdentifyEvery;
    // What a call to this station gets.
    session::Answering answering = session::Answering::Automatic;
    // The session's back-off and seq draws: a simulated run replays exactly. A real station seeds
    // it from its clock: a restart on the same seed repeats its calls' seqs, and so their ACK keys.
    std::uint64_t seed = 0;
    // The operator's band (session::CallSettings::band): this station calls on it (engine.md, The
    // call's band).
    Band band = Band::Wide;
    // Whether an idle station also takes calls on the other band, answering on its caller's. It
    // costs a second chirp search while no call is up. Off: it listens on its own band alone.
    bool answers_both_bands = false;
    // The operator's data rung (session::CallSettings::data_rung), kNoRung or a catalog rung: a
    // call's Connect forces it on the answerer; with kNoRung, the default, it picks on its reading.
    RungCode data_rung = kNoRung;
    // A measurement override (session::CallSettings::named_chirp): the chirp this station names
    // for frames 3 and 4 of a short call, whatever rate would pick. Unset, the default: rate's.
    std::optional<sync::ChirpLength> named_chirp = std::nullopt;
    // The lowest rung operating SNR at which a burst may drop its anchor (link.md, The anchor).
    double chirpless_floor_db = link::kChirplessFloorDb;
    // Short calls before the full Connect series (session::CallSettings::short_attempts); 0 keys
    // the full series only (a detector too slow to answer one, or a test of the full exchange).
    int short_attempts = 1;
    // The OFDM rung command at the receiver (docs/design/engine.md, The OFDM rung command): the
    // controller's measured H, C_sr and bound. Absent (the default), the OFDM controller wishes
    // nothing; the sender still steps down on its own and the robust controller still commands
    // (receiver_commands turns both off). No value exists in src: the app's is set from the
    // campaigns (rate.md).
    std::optional<rate::OfdmRatePolicy> ofdm_rate;
    // Whether this station, receiving, commands the sender's rung (both sides' controllers). Off,
    // a study's hold arm: the ACKs carry no wish but a script's, and the sender moves only on its
    // own recovery (steps down on lost answers).
    bool receiver_commands = true;
    // A harness's scripted wishes (campaign C_sr, never the app's): see ScriptedWish.
    std::vector<ScriptedWish> scripted_ofdm_wishes;
};

// How late after its not_before this station's answer can start its chirp on the air, at worst,
// for a card period of `period` samples: the chirp reaches the card input_latency late, the
// receiver decides it at most its decision lag and its read's tail after its end
// (rx::frameDecisionLag, the longest of the frames it answers), control sees it decode_bound and
// up to a period later; Playout keys in the next period, the frames wait for the longer of the
// radio's key-up (its PTT lead or the VOX lead-in) and their render (render_bound), and the audio
// its output latency. A station must keep it within session::kMaxAnswerLateness, the protocol's
// envelope: check it when settings are chosen (validStationSettings with the period). The plain
// sum, for settings whose terms are each within the envelope.
SampleTime answerLateness(const StationSettings& settings, SampleTime period);

// The longest its frames' render may take, from the control step that keys them, for an answer
// still to start within the protocol's envelope: the envelope less the path's other terms (the
// radio's key-up runs alongside the render). A streamed burst's schedule (engine.md, Streaming a
// burst) is held within it.
SampleTime renderAllowance(const StationSettings& settings, SampleTime period);

// Whether a station with these settings and card period answers within the protocol's envelope:
// no term negative and the sum within it, each term compared with what is left before it is
// added, so settings far beyond it cannot wrap. A frontend checks it before it builds the station.
bool withinAnswerEnvelope(const StationSettings& settings, SampleTime period);

// The bands an idle station hears calls on.
constexpr bool listensOn(const StationSettings& settings, Band band) {
    return band == settings.band || settings.answers_both_bands;
}

// Whether `settings` can build a station: decode costs not negative, a decode bound that covers
// one read of either kind (rx always runs an OFDM member's primary read and a robust frame's first
// decode, so a shorter bound answers late), scripted wishes as validScriptedWishes accepts, and a
// policy the controller accepts, a render bound not negative and a frame render bound positive, a
// duty window positive and a duty limit, if any, with its fraction in (0, 1] and its longest
// positive. A tool checks before constructing. StationCore asserts it.
bool validStationSettings(const StationSettings& settings);
// Those, an answer within the protocol's envelope for card periods of `period` samples
// (withinAnswerEnvelope), no keying span negative, and a deaf-after (audio::deafAfterBound) a
// frame can announce (session::kMaxDeafAfter): what a station must hold before it starts.
bool validStationSettings(const StationSettings& settings, SampleTime period);

// The read budget every data frame this station expects carries (rx.md, Read budget): its decode
// bound and both modems' decode costs. The default station's costs nothing, so it reads
// everything.
rx::ReadBudget readBudget(const StationSettings& settings);

}  // namespace ultra::engine
