#include "tx/signature_tx.hpp"

#include <vector>

#include "fec/codec.hpp"
#include "fec/rs16.hpp"
#include "tx/control_tx.hpp"

namespace ultra::tx {

fec::CodeSpec signatureCode(wire::SignatureKind kind) {
    return kind == wire::SignatureKind::Call ? fec::kCallSignatureCode : fec::kAnswerSignatureCode;
}

std::optional<TxFrame> signatureTxFrame(const wire::Signature& signature) {
    if (!wire::validSignature(signature)) return std::nullopt;
    const fec::CodeSpec spec = signatureCode(signature.kind);
    const auto info = wire::packSignature(signature);
    TxFrame frame{.modulation = kControlModulation,
                  .air = std::vector<std::uint8_t>(fec::airBytes(spec)),
                  .air_bits = spec.air_bits};
    fec::Codec(spec).encode(info, frame.air);
    return frame;
}

SampleTime signatureSamples(Band band, wire::SignatureKind kind, sync::ChirpLength length) {
    return robustFrameSamples(band, kControlModulation, signatureCode(kind).air_bits, length);
}

}  // namespace ultra::tx
