#include "connect_sweep/run.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "connect_sweep/row.hpp"
#include "engine/station_core.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"
#include "sweep_common/stations.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_level.hpp"

namespace ultra::sweep {

namespace {

Radios radiosOf(const Cell& cell) {
    return {.dial_hz = cell.dial_hz, .clock_ppm = cell.clock_ppm, .vox = cell.vox};
}

constexpr SampleTime kChunk = 4800;  // the air runs this long between looks at the events

// One end's view of the call, from its events.
struct End {
    bool connected = false;
    SampleTime connected_at = 0;
    int connects = 0;
    int sent = 0;
    int sent_before_connect = 0;
    int found = 0;
    int decoded = 0;
    bool failed = false;
    struct Heard {
        rx::FrameEvidence evidence;
        bool decoded;
        Modulation modulation;
    };
    std::vector<Heard> heard;           // every frame found, decoded or not
    std::vector<SampleTime> sent_ends;  // each own key-down's end on the air
    SampleTime input_latency = 0;       // air sample j reaches this end's input stream at j + it

    void take(engine::StationCore& core) {
        std::array<engine::StationEvent, 16> events{};
        while (const std::size_t n = core.poll(events)) {
            for (const engine::StationEvent& event : std::span(events).first(n))
                file(event);
        }
    }

    void file(const engine::StationEvent& event) {
        using Kind = engine::StationEventKind;
        found += event.kind == Kind::FrameHeard ? 1 : 0;
        if (event.kind == Kind::FrameHeard)
            heard.push_back({.evidence = event.evidence,
                             .decoded = event.frame_kind == rx::RxEventKind::FrameDecoded,
                             .modulation = event.modulation});
        decoded +=
            event.kind == Kind::FrameHeard && event.frame_kind == rx::RxEventKind::FrameDecoded ? 1
                                                                                                : 0;
        sent += event.kind == Kind::FrameSent ? 1 : 0;
        if (event.kind == Kind::FrameSent) sent_ends.push_back(event.at);
        if (event.kind == Kind::Connected) {
            connected = true;
            connected_at = event.at;
            sent_before_connect = sent;
            ++connects;
        }
        if (event.kind == Kind::Disconnected) connected = false;
        if (event.kind == Kind::CallFailed) failed = true;
    }
};

// Each end's events are on its own card's clock: `a_ppm` and `b_ppm`.
RunResult resultOf(const End& a, const End& b, double a_ppm, double b_ppm) {
    RunResult result;
    result.connected = a.connected && b.connected;
    result.connect_s =
        std::max(airSeconds(a.connected_at, a_ppm), airSeconds(b.connected_at, b_ppm));
    result.attempts = a.connects > 0 ? a.sent_before_connect : a.sent;
    result.a_connects = a.connects;
    result.b_connects = b.connects;
    result.a_found = a.found;
    result.a_decoded = a.decoded;
    result.b_found = b.found;
    result.b_decoded = b.decoded;
    result.call_failed = a.failed;
    return result;
}

// The path's carrier offset: the dials' difference. The cards' clocks scale every frequency the
// receiver hears by 1 / clock_ratio too (0.15 Hz at 1500 Hz for 100 ppm), but that part grows with
// frequency: it is the clock offset, the truth's clock_ratio, which the timing tracks. The dual
// chirp reads only the offset common to all frequencies: its up and down sweeps' stretch cancels
// (measured: 0.15 Hz worst error at 100 ppm against the centre's shift, 0.01 Hz at 0 ppm).
double cfoTruthHz(const sim::LinkTruth& truth) {
    return truth.dial_offset_hz;
}

// Who heard, on which seed, through which path: for the readings and the bug report.
struct Hearing {
    const char* name;
    std::uint64_t seed;
    sim::LinkTruth truth;
    TruthBounds bounds;
};

// Every frame `end` heard, against its path's truth. A reading outside its bound goes to stderr
// with its frame and how long before its chirp this end's own key-down ended, both in its input
// stream (a key-down's end on the air reaches it the card's input latency later): a chirp that
// starts inside its own radio's VOX hang is partly unheard.
void addReadings(const End& end, const Hearing& hearing, std::vector<TruthReading>& out) {
    const double sigma =
        sync::chirpSnrReadingSigma(sync::kWideChirp, powerRatioFromDb(hearing.truth.snr_db));
    for (const End::Heard& heard : end.heard) {
        const TruthReading reading{
            .snr_error_db = heard.evidence.channel_snr_db - hearing.truth.snr_db,
            .snr_sigma = sigma,
            .cfo_error_hz = heard.evidence.cfo_hz - cfoTruthHz(hearing.truth)};
        out.push_back(reading);
        if (validReading(reading) && std::abs(reading.cfo_error_hz) <= hearing.bounds.cfo_hz &&
            (hearing.bounds.fading || snrWithin(reading)))
            continue;
        SampleTime own_end = -1;
        for (const SampleTime sent_end : end.sent_ends) {
            const SampleTime heard_end = sent_end + end.input_latency;
            if (heard_end <= heard.evidence.start) own_end = heard_end;
        }
        std::cerr << "  truth, seed " << hearing.seed << ": " << hearing.name << " heard a "
                  << (heard.decoded ? "decoded" : "failed") << " frame at " << heard.evidence.start
                  << " (modulation " << static_cast<int>(heard.modulation) << ", strength "
                  << heard.evidence.chirp_strength << "; own key-down ended "
                  << (own_end < 0 ? -1.0 : secondsFromSamples(heard.evidence.start - own_end))
                  << " s before): SNR error " << reading.snr_error_db << " dB, CFO error "
                  << reading.cfo_error_hz << " Hz\n";
    }
}

}  // namespace

RunResult runConnect(const Cell& cell, std::uint64_t seed) {
    const std::array<sim::StationConfig, 2> configs{stationConfig(radiosOf(cell), -1.0),
                                                    stationConfig(radiosOf(cell), 1.0)};
    // M2 counts one caller transmission per Connect attempt. Signatures and fallback belong
    // to transfer_sweep's short-call trials, where the two legs are scored separately.
    auto caller = stationSettings("VE2ABC", configs[0], seed);
    auto answerer = stationSettings("W1AW", configs[1], seed + 0x5EED);
    caller.short_attempts = 0;
    answerer.short_attempts = 0;
    Station a(caller);
    Station b(answerer);
    const std::array<sim::PairConfig, 2> pairs{
        {{.from = 0, .to = 1, .snr_db = cell.snr_db, .fading = cell.fading},
         {.from = 1, .to = 0, .snr_db = cell.snr_db, .fading = cell.fading}}};
    const std::array<sim::CardClient*, 2> clients{&a, &b};
    sim::Air air(configs, pairs, clients, seed);
    (void)a.core.call(wire::makeCallsign("W1AW").value_or(wire::Callsign{}));
    End end_a;
    End end_b;
    end_a.input_latency = stationKeying(configs[0].keying, configs[0].card).input_latency;
    end_b.input_latency = stationKeying(configs[1].keying, configs[1].card).input_latency;
    const SampleTime limit = samplesOf(cell.timeout_s);
    while (air.now() < limit && !(end_a.connected && end_b.connected) && !end_a.failed) {
        air.run(std::min(kChunk, limit - air.now()));  // never past the timeout
        end_a.take(a.core);
        end_b.take(b.core);
    }
    RunResult result = resultOf(end_a, end_b, configs[0].card.clock_ppm, configs[1].card.clock_ppm);
    const TruthBounds bounds = truthBounds(cell.fading);
    addReadings(end_a, {.name = "A", .seed = seed, .truth = air.truth(1, 0), .bounds = bounds},
                result.readings[0]);
    addReadings(end_b, {.name = "B", .seed = seed, .truth = air.truth(0, 1), .bounds = bounds},
                result.readings[1]);
    return result;
}

}  // namespace ultra::sweep
