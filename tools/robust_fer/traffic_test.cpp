#include "robust_fer/traffic.hpp"

#include <algorithm>
#include <array>
#include <bitset>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <variant>

#include "robust_fer/frame.hpp"
#include "sim/random.hpp"
#include "wire/data_frame.hpp"
#include "wire/station.hpp"

namespace ultra::robustfer {
namespace {

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

std::size_t checkFrame(const Traffic& traffic, const TrialStations& stations, std::uint64_t seed) {
    const auto from = wire::hashCallsign(stations.caller);
    const auto to = wire::hashCallsign(stations.callee);
    const auto key = wire::callsignKey(stations.callee);
    const auto seq =
        static_cast<std::uint16_t>(sim::Random(seed).child("call sequence").next() >> 48U);
    if (const auto* data = std::get_if<DataMember>(&traffic)) {
        const auto pair = wire::callPairKey(from, to, key);
        require(data->key == wire::dataKey(pair, seq), "foreign DATA lost the callee binding");
        require(data->rung.value >= 1 && data->rung.value <= 3, "unexpected DATA rung");
        return data->rung.value - 1U;
    }
    if (const auto* full = std::get_if<FullControl>(&traffic)) {
        const auto& frame = full->frame;
        require(full->callee_key == key && frame.seq == seq, "wrong call for control");
        if (const auto* ack = std::get_if<wire::ConnectAck>(&frame.body)) {
            require(frame.from == to && frame.to == from && ack->answerer == stations.callee,
                    "answer must come from the callee");
            return 4;
        }
        require(frame.from == from && frame.to == to, "reversed control");
        if (std::holds_alternative<wire::Connect>(frame.body)) return 3;
        if (std::holds_alternative<wire::Disconnect>(frame.body)) return 5;
        require(std::holds_alternative<wire::Ident>(frame.body), "unexpected control");
        return 6;
    }
    const auto& word = std::get<wire::Signature>(traffic);
    require(word.station == to && wire::validSignature(word), "wrong foreign signature");
    return word.kind == wire::SignatureKind::Call ? 7 : 8;
}

}  // namespace

void checkTraffic() {
    const auto listener = wire::hashCallsign(stationCall(kReceiver));
    const auto peer = wire::hashCallsign(stationCall(kSender));
    std::array<std::size_t, 9> counts{};
    std::bitset<16> levels;
    std::bitset<32> answers;
    std::bitset<2> modes;
    for (std::uint64_t seed = 1; seed <= 8192; ++seed) {
        const auto stations = drawStations(seed);
        const auto from = wire::hashCallsign(stations.caller);
        const auto to = wire::hashCallsign(stations.callee);
        require(from != listener && from != peer && to != listener && to != peer && from != to,
                "a mixture call cannot involve either listening station");
        const auto point = drawMixture(seed);
        modes.set(point.listener.peer.has_value() ? 1 : 0);
        const double level = (point.snr_db + 10.0) / 2.0;
        require(level >= 0 && level <= 15 && level == std::floor(level), "SNR outside grid");
        levels.set(static_cast<std::size_t>(level));
        const auto kind = checkFrame(point.traffic, stations, seed);
        if (counts.at(kind)++ == 0) {
            const auto audio = trafficAudio(point.traffic);
            require(!audio.empty() && audio == trafficAudio(drawMixture(seed).traffic),
                    "traffic must render reproducibly");
        }
        if (kind == 8) {
            const auto& word = std::get<wire::Signature>(point.traffic);
            const std::size_t bank = word.reply_code == wire::ControlCode::Bits224 ? 0 : 16;
            answers.set(bank + word.deaf_after_class);
        }
    }
    require(levels.all() && modes.all() && answers.all(), "incomplete mixture support");
    require(std::ranges::all_of(counts, [](auto count) { return count > 0; }),
            "missing traffic kind");
}

}  // namespace ultra::robustfer
