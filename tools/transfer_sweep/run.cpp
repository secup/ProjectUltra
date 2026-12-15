#include "transfer_sweep/run.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <stdexcept>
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
    SampleTime disconnected_at = -1;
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

    void take(engine::StationCore& core, char station, std::vector<Record>* log) {
        std::array<engine::StationEvent, 16> events{};
        while (const std::size_t n = core.poll(events)) {
            for (const engine::StationEvent& event : std::span(events).first(n)) {
                if (log != nullptr) log->push_back(observe(event, station));
                file(event);
            }
        }
    }

    void file(const engine::StationEvent& event) {
        using Kind = engine::StationEventKind;
        switch (event.kind) {
            case Kind::Connected:
                disconnected_at = -1;  // a renewed Connect can end an earlier exchange
                if (connected_at < 0) connected_at = event.at;
                break;
            case Kind::Disconnected:
                disconnected_at = event.at;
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
        const bool decoded_frame = event.frame_kind == rx::RxEventKind::FrameDecoded;
        if (decoded_frame) last_decoded_at = event.at;
        std::size_t index = 2;
        if (event.modulation == Modulation::Fsk16) index = 0;
        if (event.modulation == Modulation::Dqpsk) index = 1;
        if (index == 2 && event.modulation != Modulation::Dbpsk) return;
        ++found.at(index);
        if (decoded_frame) ++decoded.at(index);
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

// An answerer that never accepted DATA can disconnect without TransferFailed.
// It cannot tell a lost file transfer from a call with no file (engine's linkLost).
bool finished(const End& sender, const End& peer) {
    return sender.done() && (sender.call_failed || peer.done() || peer.disconnected_at >= 0);
}

// The run's result from each end's events, each on its own card's clock (`ppm`: the sender's, the
// receiver's).
TransferResult resultOf(const End& sender, const End& receiver, const std::array<double, 2>& ppm,
                        bool file_matches) {
    TransferResult result;
    result.file_matches = file_matches;
    result.sender_sent = sender.sent_at >= 0;
    result.receiver_received = receiver.received_at >= 0;
    result.sender_failed = sender.failed;
    result.sender_call_failed = sender.call_failed;
    result.receiver_failed = receiver.failed;
    result.sender_end = sender.why;
    result.receiver_end = receiver.why;
    result.delivered = result.sender_sent && result.receiver_received && result.file_matches &&
                       !result.sender_failed && !result.receiver_failed;
    const double sender_ppm = ppm[0];
    const double receiver_ppm = ppm[1];
    result.connected_s =
        sender.connected_at < 0 ? 0.0 : airSeconds(sender.connected_at, sender_ppm);
    result.received_s =
        receiver.received_at < 0 ? 0.0 : airSeconds(receiver.received_at, receiver_ppm);
    result.sent_s = sender.sent_at < 0 ? 0.0 : airSeconds(sender.sent_at, sender_ppm);
    const auto seconds = [](SampleTime at, double card_ppm) {
        return at < 0 ? -1.0 : airSeconds(at, card_ppm);
    };
    result.sender_failed_s = seconds(sender.failed_at, sender_ppm);
    result.receiver_failed_s = seconds(receiver.failed_at, receiver_ppm);
    result.sender_last_decoded_s = seconds(sender.last_decoded_at, sender_ppm);
    result.receiver_last_decoded_s = seconds(receiver.last_decoded_at, receiver_ppm);
    result.sender_last_answered_s = seconds(sender.last_answered_at, sender_ppm);
    result.sender_ack_windows = sender.ack_windows;
    result.sender_ack_decoded = sender.ack_decoded;
    result.sender_ack_answered = sender.ack_answered;
    result.sender_ack_late = sender.ack_late;
    result.sender_keydowns_since_answered = sender.keydowns_since_answered;
    for (const SampleTime start : sender.unanswered)
        result.sender_unanswered_s.push_back(airSeconds(start, sender_ppm));
    result.sender_keydowns = sender.keydowns;
    result.receiver_keydowns = receiver.keydowns;
    result.receiver_fsk_found = receiver.found[0];
    result.receiver_fsk_decoded = receiver.decoded[0];
    result.receiver_dqpsk_found = receiver.found[1];
    result.receiver_dqpsk_decoded = receiver.decoded[1];
    result.receiver_dbpsk_found = receiver.found[2];
    result.receiver_dbpsk_decoded = receiver.decoded[2];
    return result;
}

}  // namespace

double goodputBps(const TransferResult& result, std::size_t file_bytes) {
    const double span = result.sent_s - result.connected_s;
    if (!result.delivered || !(span > 0.0)) return 0.0;
    return 8.0 * static_cast<double>(file_bytes) / span;
}

TransferResult runTransfer(const TransferCell& cell, std::uint64_t seed, std::vector<Record>* log) {
    const std::array<sim::StationConfig, 2> configs{stationConfig(cell.radios, -1.0),
                                                    stationConfig(cell.radios, 1.0)};
    auto caller = stationSettings("VE2ABC", configs[0], seed);
    auto peer = stationSettings("W1AW", configs[1], seed + 0x5EED);
    caller.data_rung = cell.first_rung;
    peer.data_rung = cell.first_rung;
    Station a(caller);
    Station b(peer);
    const std::array<sim::PairConfig, 2> pairs{
        {{.from = 0, .to = 1, .snr_db = cell.snr_db, .fading = cell.fading},
         {.from = 1, .to = 0, .snr_db = cell.snr_db, .fading = cell.fading}}};
    const std::array<sim::CardClient*, 2> clients{&a, &b};
    sim::Air air(configs, pairs, clients, seed);
    const std::vector<std::uint8_t> file = fileOf(cell.file_bytes, seed);
    if (!a.core.sendFile(file) || !a.core.call(peer.callsign))
        throw std::runtime_error("station refused file or call");
    End sender;
    End receiver;
    const SampleTime limit = samplesOf(cell.timeout_s);
    while (air.now() < limit && !finished(sender, receiver)) {
        air.run(std::min(kChunk, limit - air.now()));  // never past the timeout
        sender.take(a.core, 'A', log);
        receiver.take(b.core, 'B', log);
    }
    std::vector<std::uint8_t> taken;
    const bool matches = b.core.takeFile(taken) && taken == file;
    auto result =
        resultOf(sender, receiver, {configs[0].card.clock_ppm, configs[1].card.clock_ppm}, matches);
    // Charge the full timeout for an absent verdict. Otherwise use the events
    // on the air clock, excluding padding to the next polling boundary.
    if (finished(sender, receiver)) {
        const double disconnected =
            !sender.call_failed && !receiver.done()
                ? airSeconds(receiver.disconnected_at, configs[1].card.clock_ppm)
                : 0.0;
        result.elapsed_s = std::max({result.sent_s, result.received_s, result.sender_failed_s,
                                     result.receiver_failed_s, disconnected});
    } else {
        result.elapsed_s = airSeconds(limit, 0.0);
    }
    return result;
}

}  // namespace ultra::sweep
