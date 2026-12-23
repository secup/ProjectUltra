#include "transfer_sweep/sent_data.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <vector>

#include "base/rung.hpp"
#include "engine/data_geometry.hpp"
#include "link/arq.hpp"
#include "phy/ofdm.hpp"
#include "phy/robust.hpp"
#include "phy/spread.hpp"
#include "rx/data_shape.hpp"
#include "sweep_common/stations.hpp"
#include "sync/burst_places.hpp"
#include "sync/chirp.hpp"
#include "transfer_sweep/calls.hpp"
#include "tx/ofdm_burst.hpp"
#include "tx/peak_control.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::sweep {

namespace {

using engine::TraceKind;

struct MemberLayout {
    SampleTime first;  // from chirp_at, the descriptor start when the anchor was omitted
    SampleTime stride;
};

// A crossing can change both the layout and capacity. Read the rung of this transmission, and
// its chirp's length from the record (never from where its audio ended: a Full burst cut short
// looks like a whole Short one).
MemberLayout layoutOf(Band band, const engine::CallTrace& burst) {
    const auto* rung = rungOfCode(burst.rung);
    if (!rung || !carries(band, *rung)) throw std::invalid_argument("unknown DATA rung");
    const bool anchored = burst.anchor != engine::TraceAnchor::Omitted;
    if (!anchored && (!isOfdm(*rung) || !burst.flag))
        throw std::invalid_argument("missing chirpless DATA descriptor");
    if (isOfdm(*rung)) {
        const auto data = rx::ofdmDataShape(phy::ofdmOf(band), burst.rung);
        if (!data) throw std::invalid_argument("invalid OFDM shape");
        const auto layout =
            tx::ofdmBurstLayout(data->shape, burst.count, burst.flag, anchored, burst.chirp);
        return {static_cast<SampleTime>(layout.places.memberStart(0)),
                static_cast<SampleTime>(layout.places.member_samples)};
    }
    // Robust members follow their chirp directly. One peak-control tail closes the burst.
    const auto first =
        static_cast<SampleTime>(sync::anchorSamples(sync::chirpOf(band, burst.chirp)));
    return {first, engine::dataBurstSamples(band, burst.rung, 1, true, burst.chirp) - first -
                       static_cast<SampleTime>(tx::kPeakControlTailSamples)};
}

// The coded bits a robust member's first `samples` can carry: spread sends one per data slot, DQPSK
// a symbol's after its reference symbol.
std::size_t robustBitsSent(Band band, const Rung& rung, std::size_t samples) {
    const auto [modulation, code] = rx::robustDataShape(rung);
    std::size_t bits = 0;
    if (modulation == Modulation::Spread) {
        const std::size_t length = phy::spreadOf(band).slotSamples();
        for (std::size_t slot = 0; slot * length < samples; ++slot)
            if (!phy::spreadPilotSlot(slot)) ++bits;
    } else {
        bits =
            (samples - 1) / phy::kRobustSymbolSamples * phy::robustBitsPerSymbol(band, modulation);
    }
    return std::min(bits, code.air_bits);
}

// The most coded bits a member's first `sent` samples can carry: those of its data cells, none of
// its training or pilots, a symbol or slot begun counted whole.
std::size_t codedBitsSent(Band band, const Rung& rung, SampleTime sent) {
    const auto samples = static_cast<std::size_t>(sent);
    if (!isOfdm(rung)) return robustBitsSent(band, rung, samples);
    const phy::OfdmGeometry& geometry = phy::ofdmOf(band);
    const auto data = rx::ofdmDataShape(geometry, rung.code);
    if (!data) throw std::invalid_argument("invalid OFDM shape");
    const std::size_t length = phy::symbolSamples(geometry);
    const std::size_t symbols = (samples + length - 1) / length;
    if (symbols <= phy::kLtsSymbols) return 0;
    const std::vector<std::int32_t> roles = phy::cellRoles(data->shape);
    const std::size_t cells =
        std::min(roles.size(), (symbols - phy::kLtsSymbols) * geometry.carriers);
    const auto carried = std::ranges::count_if(std::span(roles).first(cells),
                                               [](std::int32_t role) { return role >= 0; });
    return static_cast<std::size_t>(carried) *
           static_cast<std::size_t>(bitsPerSymbol(rung.modulation));
}

// Whether a member stopped `sent` samples after its start can still decode: as many coded bits on
// the air as it holds information bits.
bool mayDecodeStopped(Band band, RungCode code, SampleTime sent) {
    const Rung* rung = rungOfCode(code);
    return rung != nullptr && sent > 0 &&
           codedBitsSent(band, *rung, sent) >= rx::dataShapeOf(*rung).code.info_bits;
}

// The engine reports its planned slots even when playout stops early. Only frames through their
// last sample are sent members, on the renderer's frame boundaries; one stopped later than its
// information needs still counts in what the calls can deliver.
void addBurst(SentData& result, const AuditCall& call, std::size_t index,
              const FileCoverage& known) {
    const auto records = call.sender.records;
    const auto& burst = records[index];
    if (burst.count == 0 || burst.count > link::kMaxWindow ||
        burst.count >= records.size() - index || burst.chirp_at < 0)
        throw std::invalid_argument("invalid DATA report");
    const auto [first, stride] = layoutOf(call.band, burst);
    if (burst.chirp_at > std::numeric_limits<SampleTime>::max() - first - burst.count * stride)
        throw std::invalid_argument("invalid DATA time");
    const auto capacity =
        wire::dataCapacityBytes(wire::contentBytes(engine::dataBlockBytes(call.band, burst.rung)));
    for (std::size_t slot = 0; slot < burst.count; ++slot) {
        const auto& member = records[index + slot + 1];
        if (member.kind != TraceKind::Member || member.turn != burst.turn ||
            member.call != burst.call || member.slot != slot || member.at != burst.at ||
            member.length == 0 || member.length > capacity ||
            member.offset >= call.stream.bytes() ||
            member.length > call.stream.bytes() - member.offset)
            throw std::invalid_argument("invalid DATA member");
        const auto begin = burst.chirp_at + first + static_cast<SampleTime>(slot) * stride;
        const auto end = begin + stride;
        result.planned.push_back(
            {index, index + slot + 1, std::min(end, burst.at), begin < burst.at});
        const auto on_air = std::min(end, burst.at);
        if (airSeconds(on_air, call.sender.clock_ppm) > call.elapsed_s) continue;
        if (end > burst.at) {
            if (mayDecodeStopped(call.band, burst.rung, on_air - begin))
                result.capacity_bytes += capacity;
            continue;
        }
        result.members.push_back(
            {index, index + slot + 1, begin, end, known.holds(member.offset, member.length)});
        result.capacity_bytes += capacity;
    }
}

}  // namespace

bool completeDelivery(const AuditCall& call) {
    const auto complete = [&call](const StationTrace& station, TraceKind kind) {
        FileCoverage file(call.stream);
        for (const auto& row : station.records)
            if (row.kind == kind && airSeconds(row.at, station.clock_ppm) <= call.elapsed_s &&
                !file.acknowledge(row.offset, row.length))
                return false;
        return file.holds(0, call.stream.bytes());
    };
    return complete(call.sender, TraceKind::Acknowledged) &&
           complete(call.receiver, TraceKind::Covered);
}

SentData sentData(const AuditCall& call, bool delivered, const Ceilings& limits) {
    if (!call.stream.valid() || (delivered && call.stream.bytes() == 0) ||
        !std::isfinite(call.elapsed_s) || call.elapsed_s <= 0 ||
        !std::isfinite(limits.shannon_bps) || limits.shannon_bps <= 0)
        throw std::invalid_argument("invalid call bounds");
    SentData result;
    const auto records = call.sender.records;
    FileCoverage known(call.stream);
    std::size_t next = 0;
    for (std::size_t i = 0; i < records.size(); ++i) {
        const auto& burst = records[i];
        // A completed DATA report in the scored interval always names its burst,
        // even after the call ends. A card can also report a key past the cutoff.
        if (burst.kind == TraceKind::KeyedSpan && burst.key == engine::TraceKey::Data &&
            (i + 1 == records.size() || records[i + 1].kind != TraceKind::DataKeyDown) &&
            airSeconds(burst.begin, call.sender.clock_ppm) < call.elapsed_s &&
            airSeconds(burst.at, call.sender.clock_ppm) <= call.elapsed_s)
            throw std::invalid_argument("missing DATA burst");
        if (burst.kind == TraceKind::Member &&
            airSeconds(burst.at, call.sender.clock_ppm) <= call.elapsed_s)
            throw std::invalid_argument("unexpected DATA member");
        if (burst.kind != TraceKind::DataKeyDown) continue;
        if (i == 0 || records[i - 1].kind != TraceKind::KeyedSpan ||
            records[i - 1].key != engine::TraceKey::Data || records[i - 1].at != burst.at ||
            records[i - 1].call != burst.call || records[i - 1].begin < 0)
            throw std::invalid_argument("missing DATA span");
        const SampleTime start = records[i - 1].begin;
        if (airSeconds(start, call.sender.clock_ppm) >= call.elapsed_s) break;
        while (next < i && records[next].at < start) {
            const auto& record = records[next++];
            if (record.kind == TraceKind::Acknowledged &&
                !known.acknowledge(record.offset, record.length))
                throw std::invalid_argument("invalid acknowledged range");
        }
        addBurst(result, call, i, known);
        i += burst.count;  // addBurst consumes exactly the declared members
    }
    // Both physical ceilings include the callsign item and file header.
    const auto bytes = delivered ? call.stream.bytes() : 0;
    result.over_capacity = bytes > result.capacity_bytes;
    result.over_shannon = 8.0 * static_cast<double>(bytes) / call.elapsed_s > limits.shannon_bps;
    return result;
}

}  // namespace ultra::sweep
