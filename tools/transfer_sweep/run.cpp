#include "transfer_sweep/run.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "engine/station_core.hpp"
#include "rx/rx_event.hpp"
#include "sim/air.hpp"
#include "sim/card.hpp"
#include "wire/station.hpp"

namespace ultra::sweep {

namespace {

constexpr SampleTime kChunk = 4800;  // the air runs this long between looks at the events

std::vector<std::uint8_t> fileOf(std::size_t bytes, std::uint64_t seed) {
    std::vector<std::uint8_t> file(bytes);
    std::uint64_t state = 0xF11E ^ seed;
    for (std::uint8_t& byte : file)
        byte = static_cast<std::uint8_t>(splitmix64Next(state) >> 56);
    return file;
}

// One end's view of the transfer, from its events, on its own card's clock.
struct End {
    SampleTime connected_at = -1;
    SampleTime received_at = -1;
    SampleTime sent_at = -1;
    SampleTime failed_at = -1;
    SampleTime last_decoded_at = -1;
    bool failed = false;
    bool call_failed = false;
    engine::TransferEnd why = engine::TransferEnd::None;  // the first TransferFailed's
    int keydowns = 0;
    std::array<int, 3> found{};  // 16-FSK, DQPSK, DBPSK
    std::array<int, 3> decoded{};
    // The sender's ACK windows (AckHeard): every one, those with a word decoded, those answered.
    int ack_windows = 0;
    int ack_decoded = 0;
    int ack_answered = 0;
    int ack_late = 0;  // nothing decoded in a window set too late to search (start 0): a fault
    SampleTime last_answered_at = -1;
    int keydowns_since_answered = 0;
    std::vector<SampleTime> unanswered;  // decoded words that answered nothing: their starts

    void take(engine::StationCore& core) {
        std::array<engine::StationEvent, 16> events{};
        while (const std::size_t n = core.poll(events)) {
            for (const engine::StationEvent& event : std::span(events).first(n))
                file(event);
        }
    }

    void file(const engine::StationEvent& event) {
        using Kind = engine::StationEventKind;
        switch (event.kind) {
            case Kind::Connected:
                if (connected_at < 0) connected_at = event.at;
                break;
            case Kind::FileReceived:
                received_at = event.at;
                break;
            case Kind::FileSent:
                sent_at = event.at;
                break;
            case Kind::CallFailed:
                call_failed = true;
                [[fallthrough]];
            case Kind::TransferFailed:
                if (!failed) why = event.transfer_end;
                failed = true;
                failed_at = event.at;
                break;
            case Kind::FrameSent:
                ++keydowns;
                ++keydowns_since_answered;
                break;
            case Kind::AckHeard:
                ack(event);
                break;
            case Kind::FrameHeard:
                count(event);
                break;
            default:
                break;
        }
    }

    void count(const engine::StationEvent& event) {
        std::size_t index = 2;
        if (event.modulation == Modulation::Fsk16) index = 0;
        if (event.modulation == Modulation::Dqpsk) index = 1;
        ++found.at(index);
        if (event.frame_kind != rx::RxEventKind::FrameDecoded) return;
        ++decoded.at(index);
        last_decoded_at = event.at;
    }

    void ack(const engine::StationEvent& event) {
        ++ack_windows;
        const bool decoded_word = event.frame_kind == rx::RxEventKind::FrameDecoded;
        ack_decoded += decoded_word ? 1 : 0;
        if (event.ack_answered) {
            ++ack_answered;
            last_answered_at = event.at;
            keydowns_since_answered = 0;
        } else if (decoded_word) {
            unanswered.push_back(event.evidence.start);
        } else if (event.evidence.start == 0) {
            ++ack_late;
        }
    }

    bool done() const { return failed || received_at >= 0 || sent_at >= 0; }
};

// The run's result from each end's events, each on its own card's clock (`ppm`: A's, B's).
TransferResult resultOf(const End& end_a, const End& end_b, const std::array<double, 2>& ppm,
                        bool file_matches) {
    TransferResult result;
    result.file_matches = file_matches;
    result.a_sent = end_a.sent_at >= 0;
    result.b_received = end_b.received_at >= 0;
    result.a_failed = end_a.failed;
    result.a_call_failed = end_a.call_failed;
    result.b_failed = end_b.failed;
    result.a_end = end_a.why;
    result.b_end = end_b.why;
    result.delivered = result.a_sent && result.b_received && result.file_matches &&
                       !result.a_failed && !result.b_failed;
    const double a_ppm = ppm[0];
    const double b_ppm = ppm[1];
    result.connected_s = end_a.connected_at < 0 ? 0.0 : airSeconds(end_a.connected_at, a_ppm);
    result.received_s = end_b.received_at < 0 ? 0.0 : airSeconds(end_b.received_at, b_ppm);
    result.sent_s = end_a.sent_at < 0 ? 0.0 : airSeconds(end_a.sent_at, a_ppm);
    const auto seconds = [](SampleTime at, double card_ppm) {
        return at < 0 ? -1.0 : airSeconds(at, card_ppm);
    };
    result.a_failed_s = seconds(end_a.failed_at, a_ppm);
    result.b_failed_s = seconds(end_b.failed_at, b_ppm);
    result.a_last_decoded_s = seconds(end_a.last_decoded_at, a_ppm);
    result.b_last_decoded_s = seconds(end_b.last_decoded_at, b_ppm);
    result.a_last_answered_s = seconds(end_a.last_answered_at, a_ppm);
    result.a_ack_windows = end_a.ack_windows;
    result.a_ack_decoded = end_a.ack_decoded;
    result.a_ack_answered = end_a.ack_answered;
    result.a_ack_late = end_a.ack_late;
    result.a_keydowns_since_answered = end_a.keydowns_since_answered;
    for (const SampleTime start : end_a.unanswered)
        result.a_unanswered_s.push_back(airSeconds(start, a_ppm));
    result.a_keydowns = end_a.keydowns;
    result.b_keydowns = end_b.keydowns;
    result.b_fsk_found = end_b.found[0];
    result.b_fsk_decoded = end_b.decoded[0];
    result.b_dqpsk_found = end_b.found[1];
    result.b_dqpsk_decoded = end_b.decoded[1];
    result.b_dbpsk_found = end_b.found[2];
    result.b_dbpsk_decoded = end_b.decoded[2];
    return result;
}

}  // namespace

double goodputBps(const TransferResult& result, std::size_t file_bytes) {
    const double span = result.sent_s - result.connected_s;
    if (!result.delivered || !(span > 0.0)) return 0.0;
    return 8.0 * static_cast<double>(file_bytes) / span;
}

TransferResult runTransfer(const TransferCell& cell, std::uint64_t seed) {
    const std::array<sim::StationConfig, 2> configs{stationConfig(cell.radios, -1.0),
                                                    stationConfig(cell.radios, 1.0)};
    Station a(stationSettings("VE2ABC", configs[0], seed));
    Station b(stationSettings("W1AW", configs[1], seed + 0x5EED));
    const std::array<sim::PairConfig, 2> pairs{
        {{.from = 0, .to = 1, .snr_db = cell.snr_db, .fading = cell.fading},
         {.from = 1, .to = 0, .snr_db = cell.snr_db, .fading = cell.fading}}};
    const std::array<sim::CardClient*, 2> clients{&a, &b};
    sim::Air air(configs, pairs, clients, seed);
    const std::vector<std::uint8_t> file = fileOf(cell.file_bytes, seed);
    (void)a.core.sendFile(file);
    (void)a.core.call(wire::makeCallsign("W1AW").value_or(wire::Callsign{}));
    End end_a;
    End end_b;
    const SampleTime limit = samplesOf(cell.timeout_s);
    // Until both ends have their verdict. A's call failing is B's too (nothing reached it); a
    // transfer A gave up on still runs until B gives its own (its link-lost timer), so B's
    // TransferFailed is counted.
    while (air.now() < limit && !(end_a.done() && (end_b.done() || end_a.call_failed))) {
        air.run(std::min(kChunk, limit - air.now()));  // never past the timeout
        end_a.take(a.core);
        end_b.take(b.core);
    }
    std::vector<std::uint8_t> taken;
    const bool matches = b.core.takeFile(taken) && taken == file;
    return resultOf(end_a, end_b, {configs[0].card.clock_ppm, configs[1].card.clock_ppm}, matches);
}

}  // namespace ultra::sweep
