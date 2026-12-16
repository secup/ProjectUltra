#include "robust_fer/traffic.hpp"

#include <algorithm>
#include <array>
#include <bit>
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

using Kind = ForeignKind;
using Role = wire::SignatureKind;

void checkCoverage() {
    std::array<unsigned, 48> shares{};
    std::bitset<48> bits;
    std::bitset<2> modes;
    for (std::uint64_t seed = 1; seed <= 5000; ++seed) {
        const auto point = drawForeign(Kind::Classes, seed);
        const auto& sig = std::get<wire::Signature>(point.traffic);
        require(wire::validSignature(sig) &&
                    point.listener.peer.has_value() == (sig.kind == Role::Answer),
                "class in wrong mode");
        std::size_t bank = 0;
        if (sig.reply_code) bank = *sig.reply_code == wire::ControlCode::Bits224 ? 1 : 2;
        ++shares.at(16 * bank + sig.deaf_after_class);

        const auto neighbor = drawForeign(Kind::OneBit, seed);
        const auto& one = std::get<wire::Signature>(neighbor.traffic);
        const auto& peer = neighbor.listener.peer;
        const auto target = wire::hashCallsign(peer.value_or(stationCall(kReceiver)));
        const auto difference = one.station.value ^ target.value;
        require(one.kind == (peer ? Role::Answer : Role::Call) && wire::validSignature(one) &&
                    std::has_single_bit(difference),
                "wrong one-bit neighbor");
        bits.set((peer ? 24U : 0U) + static_cast<unsigned>(std::countr_zero(difference)));
        modes.set(drawForeign(Kind::Legacy, seed).listener.peer ? 1 : 0);
    }
    require(bits.all() && modes.all(), "incomplete modes");
    for (const auto n : shares)
        require(n == 104 || n == 105, "uneven class coverage");
}

void checkStrata() {
    std::bitset<11> levels;
    std::bitset<2> opposite_modes;
    for (std::uint64_t seed = 1; seed <= 512; ++seed) {
        const auto opposite = drawForeign(Kind::Opposite, seed);
        const auto& other = std::get<wire::Signature>(opposite.traffic);
        const bool window = opposite.listener.peer.has_value();
        const auto expected =
            opposite.listener.peer.value_or(stationCall(opposite.listener.callsign));
        require(wire::hashCallsign(expected) == other.station && other.station.value == 0xABCDEF &&
                    other.deaf_after_class == 3 &&
                    other.kind == (window ? Role::Call : Role::Answer),
                "wire opposite-role fixture");
        opposite_modes.set(window ? 1 : 0);

        const auto near = drawForeign(Kind::NearFar, seed);
        const auto target = wire::hashCallsign(near.listener.peer.value_or(stationCall(kReceiver)));
        const auto role = near.listener.peer ? Role::Answer : Role::Call;
        if (!near.other) throw std::runtime_error("missing wanted signal");
        require(near.snr_db == 20 && near.other->wanted &&
                    near.other->signature.station == target && near.other->signature.kind == role,
                "near and far must mix a foreign and a wanted frame");
        const double index = (near.other->snr_db + 10.0) / 2.0;
        require(index >= 0 && index <= 10 && std::floor(index) == index, "wrong wanted SNR");
        levels.set(static_cast<std::size_t>(index));

        const auto both = drawForeign(Kind::TwoCallers, seed);
        const auto& first = std::get<wire::Signature>(both.traffic);
        require(!both.listener.peer && both.other && !both.other->wanted &&
                    first.station != wire::hashCallsign(stationCall(both.listener.callsign)) &&
                    both.other->signature.station == first.station && first.kind == Role::Call &&
                    both.other->signature.kind == Role::Call,
                "callers must share a foreign callee");

        const auto legacy = drawForeign(Kind::Legacy, seed);
        const auto& control = std::get<FullControl>(legacy.traffic);
        require(std::holds_alternative<wire::Connect>(control.frame.body) && !legacy.other &&
                    control.frame.to != wire::hashCallsign(stationCall(legacy.listener.callsign)),
                "legacy Connect is foreign");
    }
    require(levels.all() && opposite_modes.all(), "missing hard-stratum cases");
}

}  // namespace

void checkTraffic() {
    checkStrata();
    checkCoverage();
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
