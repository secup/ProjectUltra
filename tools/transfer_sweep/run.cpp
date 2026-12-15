#include "transfer_sweep/run.hpp"

#include <algorithm>
#include <array>
#include <cassert>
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

// The call's span on the air: the later verdict, or the full timeout for an absent one (never the
// padding to the next look at the events). A receiver that never accepted DATA ends at its
// disconnect, on its own card's clock (`receiver_ppm`).
double elapsedS(const TransferResult& result, const End& sender, const End& receiver,
                double receiver_ppm, SampleTime limit) {
    if (!finished(sender, receiver)) return airSeconds(limit, 0.0);
    const double disconnected = !sender.call_failed && !receiver.done()
                                    ? airSeconds(receiver.disconnected_at, receiver_ppm)
                                    : 0.0;
    return std::max({result.sent_s, result.received_s, result.sender_failed_s,
                     result.receiver_failed_s, disconnected});
}

}  // namespace

double goodputBps(const TransferResult& result, std::size_t file_bytes) {
    const double span = result.sent_s - result.connected_s;
    if (!result.delivered || !(span > 0.0)) return 0.0;
    return 8.0 * static_cast<double>(file_bytes) / span;
}

std::array<sim::StationConfig, 2> configsOf(const TransferCell& cell) {
    return {stationConfig(cell.radios, -1.0), stationConfig(cell.radios, 1.0)};
}

sim::Air airOf(const TransferCell& cell, std::span<sim::CardClient* const> clients,
               std::uint64_t seed) {
    std::array<sim::PairConfig, 2> pairs;
    for (std::size_t from = 0; from < pairs.size(); ++from)
        pairs.at(from) = sim::PairConfig{.from = from,
                                         .to = 1 - from,
                                         .snr_db = cell.paths.at(from).snr_db,
                                         .fading = cell.fading,
                                         .level = cell.paths.at(from).level};
    return {configsOf(cell), pairs, clients, seed};
}

TransferResult runTransfer(const TransferCell& cell, std::uint64_t seed, std::vector<Record>* log) {
    assert(cell.sender < kStationNames.size());
    const std::array<sim::StationConfig, 2> configs = configsOf(cell);
    std::array<engine::StationSettings, 2> settings{
        stationSettings("VE2ABC", configs[0], seed),
        stationSettings("W1AW", configs[1], seed + 0x5EED)};
    for (engine::StationSettings& station : settings)
        station.data_rung = cell.first_rung;
    Station a(settings[0]);
    Station b(settings[1]);
    const std::array<Station*, 2> stations{&a, &b};
    const std::array<sim::CardClient*, 2> clients{&a, &b};
    sim::Air air = airOf(cell, clients, seed);
    const std::size_t sender = cell.sender;
    const std::size_t receiver = 1 - sender;
    const std::vector<std::uint8_t> file = fileOf(cell.file_bytes, seed);
    if (!stations[sender]->core.sendFile(file) ||
        !stations[sender]->core.call(settings[receiver].callsign))
        throw std::runtime_error("station refused file or call");
    std::array<End, 2> ends;
    const SampleTime limit = samplesOf(cell.timeout_s);
    while (air.now() < limit && !finished(ends[sender], ends[receiver])) {
        air.run(std::min(kChunk, limit - air.now()));  // never past the timeout
        for (std::size_t i = 0; i < ends.size(); ++i)
            ends[i].take(stations[i]->core, kStationNames[i], log);
    }
    std::vector<std::uint8_t> taken;
    const bool matches = stations[receiver]->core.takeFile(taken) && taken == file;
    const std::array<double, 2> ppm{configs[sender].card.clock_ppm,
                                    configs[receiver].card.clock_ppm};
    auto result = resultOf(ends[sender], ends[receiver], ppm, matches);
    result.elapsed_s = elapsedS(result, ends[sender], ends[receiver], ppm[1], limit);
    return result;
}

}  // namespace ultra::sweep
