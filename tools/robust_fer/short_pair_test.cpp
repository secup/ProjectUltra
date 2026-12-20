#include "robust_fer/short_pair.hpp"

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <vector>

#include "engine/station_impl.hpp"
#include "fec/rs16.hpp"
#include "robust_fer/frame.hpp"
#include "rx/rx_event.hpp"
#include "tx/control_tx.hpp"
#include "tx/signature_tx.hpp"

namespace ultra::robustfer {
namespace {

void require(bool ok, const char* reason) {
    if (!ok) throw std::runtime_error(reason);
}

void checkDeadline() {
    constexpr SampleTime kPeriod = 480;
    constexpr auto kCode = fec::kCallSignatureCode;
    const std::vector<std::uint8_t> sent{0x12, 0x34, 0x56, 0x30};
    Reception capture;
    capture.chirp_start = kPeriod;
    rx::RxEvent frame{};
    frame.kind = rx::RxEventKind::FrameDecoded;
    frame.evidence.start = kPeriod;
    frame.code = kCode;
    frame.modulation = tx::kControlModulation;
    frame.info = sent;
    capture.events.push_back(frame);
    const auto scored = [&] { return shortDecoded(capture, kCode, sent, kPeriod); };
    require(!scored(), "a finish-only signature is late");
    const auto due = kPeriod + tx::signatureSamples(Band::Wide, wire::SignatureKind::Call) +
                     engine::kReceiverStep + engine::kAnalyticDelayBound + kPeriod;
    capture.live.push_back({due, 0.0, {}});
    require(scored(), "a live signature exactly at the bound counts");
    ++capture.live.front().at;
    require(!scored(), "a signature one sample past the bound is late");
    --capture.live.front().at;
    capture.events.front().code = fec::kAnswerSignatureCode;
    require(!scored(), "the other role has the same air length");
    capture.events.front() = frame;
    capture.events.front().evidence.start += static_cast<SampleTime>(kFoundToleranceSamples) + 1;
    require(!scored(), "another chirp cannot supply the answer");
    capture.events.front() = frame;
    capture.events.front().info.back() ^= 0x10;
    capture.events.push_back(frame);
    capture.live.push_back({due, 0.0, {}});
    require(!scored(), "a later copy cannot cure the wrong first acceptance");
    capture.events.front().kind = rx::RxEventKind::FrameFailed;
    require(scored(), "a refusal is not an acceptance");
}

// A frame behind the short chirp is due when its own frame ends, 39,456 samples before the same
// frame behind the full chirp (Codex: the full deadline let a short frame decode that late).
void checkShortDeadline() {
    constexpr SampleTime kPeriod = 480;
    const std::optional<fec::CodeSpec> assigned = tx::shortCallCode(wire::ControlCode::Bits336);
    if (!assigned) throw std::runtime_error("frame 3's code");
    const fec::CodeSpec code = *assigned;
    const std::vector<std::uint8_t> sent{0x5A, 0xA5};
    Reception capture;
    capture.chirp_start = kPeriod;
    rx::RxEvent frame{};
    frame.kind = rx::RxEventKind::FrameDecoded;
    frame.evidence.start = kPeriod;
    frame.code = code;
    frame.modulation = tx::kControlModulation;
    frame.info = sent;
    capture.events.push_back(frame);
    const auto due = [&](sync::ChirpLength chirp) {
        return kPeriod +
               tx::robustFrameSamples(Band::Wide, tx::kControlModulation, code.air_bits, chirp) +
               engine::kReceiverStep + engine::kAnalyticDelayBound + kPeriod;
    };
    require(due(sync::ChirpLength::Full) - due(sync::ChirpLength::Short) == 39456,
            "the short chirp is 39,456 samples shorter");
    capture.live.push_back({due(sync::ChirpLength::Short), 0.0, {}});
    require(shortDecoded(capture, code, sent, kPeriod, sync::ChirpLength::Short),
            "a short frame at its own bound counts");
    ++capture.live.front().at;
    require(!shortDecoded(capture, code, sent, kPeriod, sync::ChirpLength::Short),
            "a short frame past its own bound is late");
    require(shortDecoded(capture, code, sent, kPeriod), "the full frame's bound is later");
}

}  // namespace

void checkShortPair() {
    checkShortDeadline();
    checkDeadline();
    for (const auto code : {wire::ControlCode::Bits224, wire::ControlCode::Bits336}) {
        ShortPoint point{
            .role = std::nullopt, .code = code, .fading = std::nullopt, .snr_db = 10.0};
        const auto pilot = ShortRunner(point).run(1);
        require(pilot.frame3 && !pilot.signature.has_value(), "pilot needs just frame 3");
        for (const auto role : {wire::SignatureKind::Call, wire::SignatureKind::Answer}) {
            point.role = role;
            const auto pair = ShortRunner(point).run(1);
            require(pair.frame3 && pair.signature.value_or(false), "clean pair must decode both");
        }
    }
}

}  // namespace ultra::robustfer
