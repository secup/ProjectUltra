#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <string>
#include <variant>

#include "fec/rs16.hpp"
#include "robust_fer/foreign_sweep.hpp"
#include "sim/path.hpp"
#include "sweep_common/statistics.hpp"
#include "wire/control_frame.hpp"
#include "wire/signature.hpp"

namespace ultra::robustfer {
namespace {

const char* channelName(const Listening& listener) {
    if (!listener.fading) return "awgn";
    if (listener.fading->spread_hz == sim::kItuGood.spread_hz) return "good";
    if (listener.fading->spread_hz == sim::kItuModerate.spread_hz) return "moderate";
    if (listener.fading->spread_hz == sim::kItuPoor.spread_hz) return "poor";
    throw std::runtime_error("unexpected study channel");
}

std::string typeName(const Traffic& traffic) {
    if (const auto* data = std::get_if<DataMember>(&traffic))
        return "data" + std::to_string(data->rung.value);
    if (const auto* sig = std::get_if<wire::Signature>(&traffic))
        return sig->kind == wire::SignatureKind::Call ? "call" : "answer";
    const auto& body = std::get<FullControl>(traffic).frame.body;
    if (std::holds_alternative<wire::Connect>(body)) return "connect";
    if (std::holds_alternative<wire::ConnectAck>(body)) return "connect_ack";
    if (std::holds_alternative<wire::Disconnect>(body)) return "disconnect";
    if (std::holds_alternative<wire::Ident>(body)) return "ident";
    throw std::runtime_error("unexpected foreign control");
}

// Truth is compared only after the station has made all of its own decisions.
bool wantedHit(const StationReply& reply, const wire::Signature& wanted) {
    if (!reply.first) return false;
    const auto& got = *reply.first;
    return got.kind == wanted.kind && got.station == wanted.station &&
           got.deaf_after_class == wanted.deaf_after_class && got.reply_code == wanted.reply_code;
}

void writeSignal(std::ostream& out, const Opportunity& point) {
    out << typeName(point.traffic) << ',' << channelName(point.listener) << ',' << point.snr_db
        << ',' << (point.listener.peer ? "window" : "idle") << ',';
    if (const auto* sig = std::get_if<wire::Signature>(&point.traffic)) {
        std::array<char, 7> hex{};
        std::snprintf(hex.data(), hex.size(), "%06X", static_cast<unsigned>(sig->station.value));
        out << hex.data() << ',' << static_cast<unsigned>(sig->deaf_after_class) << ',';
        if (sig->reply_code) out << (*sig->reply_code == wire::ControlCode::Bits224 ? 224 : 336);
    } else {
        out << ",,";
    }
    out << ',';
    if (point.other && point.other->wanted) out << point.other->snr_db;
    out << ',' << (point.other && !point.other->wanted ? 2 : 1);
}

const char* roleName(const fec::CodeSpec& code) {
    if (code == fec::kCallSignatureCode) return "call";
    if (code == fec::kAnswerSignatureCode) return "answer";
    throw std::runtime_error("unexpected signature reading");
}

std::optional<double> writeMargins(const rx::DecodeWork& work, const std::string& id,
                                   std::ostream* side) {
    std::optional<double> minimum;
    std::size_t index = 0;
    for (const auto& reading : work.signatures) {
        if (reading.margin) {
            const double value = *reading.margin;
            if (!std::isfinite(value)) throw std::runtime_error("non-finite signature margin");
            minimum = std::min(value, minimum.value_or(value));
        }
        if (side) {
            *side << id << index++ << ',' << roleName(reading.code) << ',';
            if (reading.margin) *side << sweep::exact(*reading.margin);
            *side << '\n';
        }
    }
    return minimum;
}

}  // namespace

void ForeignTables::write(const ForeignPlan& plan, std::uint64_t seed,
                          const ForeignResult& result) const {
    const auto& point = result.sent;
    const auto& reply = result.reply;
    const auto& work = reply.work;
    const auto id = run + ',' + plan.cell + ',' + std::to_string(seed) + ',';
    if (point.has_value() != plan.kind.has_value()) throw std::runtime_error("wrong trial kind");
    out << id << plan.name << ',';
    if (point) {
        writeSignal(out, *point);
    } else {
        if (reply.noise_s != 3600) throw std::runtime_error("incomplete noise stream");
        // No signal traverses a fading path. The label assigns the exposure only.
        out << "noise," << noiseChannel(seed) << ",,idle,,,,,0";
    }
    const wire::Signature* wanted = nullptr;
    if (point && point->other && point->other->wanted) wanted = &point->other->signature;
    const bool hit = wanted && wantedHit(reply, *wanted);
    if (hit && !reply.decoded) throw std::runtime_error("missing decoded frame");
    const bool invited = hit && reply.replied;
    if (invited && !reply.keyed) throw std::runtime_error("missing invited key-down");
    out << ',' << work.chirps << ',' << work.candidates << ',' << work.reads << ',' << work.rereads
        << ',' << reply.decoded - static_cast<std::size_t>(hit) << ','
        << reply.keyed - static_cast<std::size_t>(invited) << ',';
    if (wanted) out << reply.keyed;
    out << ',';
    if (wanted) out << static_cast<int>(!hit);
    out << ',';
    if (!point) out << reply.noise_s;
    out << ',';
    const auto minimum = writeMargins(work, id, point ? nullptr : &margins);
    if (minimum) out << sweep::exact(*minimum);
    out << ',' << work.signatures.size() << '\n';
}

}  // namespace ultra::robustfer
