#include "robust_fer/traffic.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

#include "robust_fer/frame.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sweep_common/stations.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"
#include "tx/tx_job.hpp"
#include "wire/data_frame.hpp"
#include "wire/station.hpp"

namespace ultra::robustfer {
namespace {

// Keep only complete sets of tickets from a 32-bit draw. Even when the count
// does not divide 2^32, each ticket then has exactly the same probability.
unsigned below(sim::Random& stream, unsigned count) {
    constexpr auto kRange = std::uint64_t{1} << 32;
    const auto limit = kRange - kRange % count;
    for (;;) {
        const auto draw = stream.next() >> 32;
        if (draw < limit) return static_cast<unsigned>(draw % count);
    }
}

wire::Callsign foreignCall(sim::Random stream, wire::StationHash other) {
    const auto listener = wire::hashCallsign(stationCall(kReceiver));
    const auto peer = wire::hashCallsign(stationCall(kSender));
    for (;;) {
        wire::Callsign call{};
        call.chars[0] = 'K';
        call.chars[1] = static_cast<char>('0' + below(stream, 10));
        for (unsigned i = 2; i < 7; ++i)
            call.chars[i] = static_cast<char>('A' + below(stream, 26));
        const auto hash = wire::hashCallsign(call);
        if (hash != listener && hash != peer && hash != other) return call;
    }
}

FullControl control(unsigned kind, const wire::Callsign& caller, const wire::Callsign& callee,
                    std::uint16_t seq) {
    wire::ControlFrame frame{seq, wire::hashCallsign(caller), wire::hashCallsign(callee),
                             wire::Disconnect{}};
    if (kind == 0) {
        frame.body = wire::Connect{caller, robustWaveformMask(), kNoRung, 0, 100};
    } else if (kind == 1) {
        std::swap(frame.from, frame.to);
        frame.body =
            wire::ConnectAck{callee, kNoRung, 0, 0.0F, wire::ChannelVerdict::Unmeasured, 100};
    } else if (kind == 3) {
        frame.body = wire::Ident{caller};
    }
    return {frame, wire::callsignKey(callee)};
}

// 42/60 DATA (14 each), 12/60 full controls (3 each), 6/60 signatures (3 each).
Traffic drawTraffic(const sim::Random& trial, const TrialStations& stations) {
    auto type = trial.child("traffic type");
    const auto ticket = below(type, 60);
    const auto& [caller, callee] = stations;
    const auto from = wire::hashCallsign(caller);
    const auto to = wire::hashCallsign(callee);
    const auto seq = static_cast<std::uint16_t>(trial.child("call sequence").next() >> 48U);
    if (ticket < 42) {
        const auto pair = wire::callPairKey(from, to, wire::callsignKey(callee));
        const RungCode rung{static_cast<std::uint8_t>(1 + ticket / 14)};
        return DataMember{rung, trial.child("data").next(), wire::dataKey(pair, seq)};
    }
    if (ticket < 54) return control((ticket - 42) / 3, caller, callee, seq);
    const auto deaf = static_cast<std::uint8_t>(trial.child("signature class").next() >> 60U);
    if (ticket < 57) return wire::Signature{wire::SignatureKind::Call, to, deaf, std::nullopt};
    const auto code = (trial.child("answer code").next() >> 63U) != 0 ? wire::ControlCode::Bits224
                                                                      : wire::ControlCode::Bits336;
    return wire::Signature{wire::SignatureKind::Answer, to, deaf, code};
}

std::optional<tx::TxFrame> encode(const Traffic& traffic) {
    if (const auto* full = std::get_if<FullControl>(&traffic))
        return tx::controlTxFrame(full->frame, tx::kControlModulation, std::nullopt,
                                  full->callee_key);
    return tx::signatureTxFrame(std::get<wire::Signature>(traffic));
}

}  // namespace

TrialStations drawStations(std::uint64_t seed) {
    const sim::Random trial(seed);
    const auto caller = foreignCall(trial.child("caller"), wire::kNoStation);
    return {caller, foreignCall(trial.child("callee"), wire::hashCallsign(caller))};
}

Opportunity drawMixture(std::uint64_t seed) {
    constexpr std::array<std::optional<sim::FadingProfile>, 4> kChannels{
        std::nullopt, sim::kItuGood, sim::kItuModerate, sim::kItuPoor};
    const sim::Random trial(seed);
    const auto channel = trial.child("channel").next() >> 62U;
    const double snr = -10.0 + 2.0 * static_cast<double>(trial.child("snr").next() >> 60U);
    Listening listener{kReceiver, std::nullopt, kChannels[channel]};
    if ((trial.child("mode").next() >> 63U) != 0) listener.peer = stationCall(kSender);
    return {listener, snr, drawTraffic(trial, drawStations(seed))};
}

std::vector<float> trafficAudio(const Traffic& traffic) {
    if (const auto* data = std::get_if<DataMember>(&traffic)) {
        FrameSetup setup{};
        setup.rung = data->rung;
        return FrameRunner(setup).dataAudio(data->seed, data->key);
    }
    auto frame = encode(traffic);
    if (!frame) throw std::runtime_error("invalid foreign traffic frame");
    tx::TxJob job;
    job.frames.push_back(std::move(*frame));
    return tx::renderJob(job, sweep::kPeak, 0);
}

}  // namespace ultra::robustfer
