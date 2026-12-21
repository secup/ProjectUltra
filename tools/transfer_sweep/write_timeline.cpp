#include "transfer_sweep/write_timeline.hpp"

#include <algorithm>
#include <ostream>
#include <stdexcept>
#include <string_view>

namespace ultra::sweep {

namespace {

using engine::TraceKey;
using engine::TraceKind;

std::string_view stations(AirSide side, std::size_t sender) {
    switch (side) {
        case AirSide::Sender:
            return sender == 0 ? "A" : "B";
        case AirSide::Receiver:
            return sender == 0 ? "B" : "A";
        case AirSide::Both:
            return "AB";
        case AirSide::Neither:
            return "";
    }
    throw std::invalid_argument("unknown timeline side");
}

void flag(std::ostream& out, std::string_view name, bool tx, bool rx, std::size_t sender) {
    if (!tx && !rx) return;
    const auto side = tx && rx ? AirSide::Both : tx ? AirSide::Sender : AirSide::Receiver;
    out << ' ' << name << '=' << stations(side, sender);
}

void memberDetail(std::ostream& out, const AuditCall& call, const AuditEvidence& evidence,
                  std::size_t index) {
    const auto& slot = evidence.data.members.at(index);
    const auto& frame = call.sender.records[slot.record];
    const auto& outcome = evidence.outcomes.members.at(index);
    out << " slot=" << frame.slot << " seq=" << frame.seq << " bytes=" << frame.offset << ".."
        << frame.offset + frame.length << " accepted=" << (outcome.accepted ? 1 : 0);
    if (frame.offset < call.stream.callsignBytes())
        out << " callsign=" << frame.offset << ".."
            << std::min<std::size_t>(frame.offset + frame.length, call.stream.callsignBytes());
}

void data(std::ostream& out, const AuditCall& call, const AuditEvidence& evidence,
          const AirCharge& charge, std::size_t key) {
    const auto records = call.sender.records;
    const auto i = key + 1;
    if (i >= records.size() || records[i].kind != TraceKind::DataKeyDown) {
        out << "DATA,,unreported";
        return;
    }
    const auto& burst = records[i];
    out << "DATA," << static_cast<unsigned>(burst.rung.value) << ",turn=" << burst.turn
        << " epoch=" << static_cast<unsigned>(burst.epoch)
        << " chirp=" << (burst.chirp == sync::ChirpLength::Short ? "short" : "full");
    if (charge.member) memberDetail(out, call, evidence, *charge.member);
}

void reply(std::ostream& out, const AuditCall& call, const AckChecks& checks, std::size_t key) {
    const auto it = std::ranges::lower_bound(checks.claims, key + 1, {}, &AckClaim::record);
    out << "ACK,,";
    if (it == checks.claims.end() || it->record != key + 1) {
        out << "claim=unverified";
        return;
    }
    const auto& ack = call.receiver.records[it->record];
    if (!ack.word_set) {
        out << "claim=missing valid=0";
        return;
    }
    if (ack.word.type == wire::AckType::Close) {
        out << "close";
        return;
    }
    const auto& word = ack.word;
    out << "epoch=" << static_cast<unsigned>(word.move_epoch)
        << " group=" << static_cast<unsigned>(word.group) << " mask=" << word.frame_mask
        << " command=" << static_cast<unsigned>(word.rung.value)
        << " valid=" << (it->valid ? 1 : 0);
}

// One kind, rung and detail field per row. None of the detail tokens contain commas.
void describe(std::ostream& out, const AuditCall& call, const AuditEvidence& evidence,
              const AirCharge& charge) {
    if (!charge.key) {
        out << ",,-";
        return;
    }
    const auto& station = charge.side == AirSide::Sender ? call.sender : call.receiver;
    const auto& record = station.records[*charge.key];
    switch (record.key) {
        case TraceKey::Control:
            out << "control,,call=" << record.call;
            break;
        case TraceKey::Data:
            data(out, call, evidence, charge, *charge.key);
            break;
        case TraceKey::Ack:
            reply(out, call, evidence.acks, *charge.key);
            break;
        case TraceKey::None:
            throw std::invalid_argument("missing timeline key");
    }
    if (charge.use == AirUse::Late) out << " delay_samples=" << keyDelay(record).samples;
}

}  // namespace

bool writeTimeline(std::ostream& out, const AuditCall& call, const AuditEvidence& evidence,
                   std::size_t sender) {
    if (sender > 1) throw std::invalid_argument("unknown file direction");
    out << "start,end,station,category,kind,rung,detail\n";
    for (const auto& row : evidence.air.rows) {
        const auto& charge = row.charge;
        out << row.span.begin << ',' << row.span.end << ',' << stations(charge.side, sender) << ','
            << airUseName(charge.use) << ',';
        describe(out, call, evidence, charge);
        flag(out, "deaf", row.sender.gate.receiver_deaf, row.receiver.gate.receiver_deaf, sender);
        flag(out, "clipped", row.sender.clipped, row.receiver.clipped, sender);
        out << '\n';
        if (!out) return false;
    }
    return static_cast<bool>(out);
}

}  // namespace ultra::sweep
