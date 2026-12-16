#include "tx/signature_tx.hpp"

#include <cstddef>

#include "phy/spread.hpp"
#include "tx/control_tx.hpp"

namespace ultra::tx {

namespace {

// 14 GF(16) symbols, each sent as its 14-bit inner simplex word, for both kinds: 14 spread blocks.
constexpr std::size_t kSignatureCodeBits = 14 * 14;

}  // namespace

// PROVISIONAL until fec's RS16 encoder lands (Mac) and tx renders it (Codex): the info in the
// first 32 bits, the parity zero. Only session's timing depends on it.
std::optional<TxFrame> signatureTxFrame(const wire::Signature& signature) {
    if (!wire::validSignature(signature)) return std::nullopt;
    TxFrame frame{.modulation = Modulation::Spread,
                  .air = {},
                  .air_bits = phy::spreadAirBits(kSignatureCodeBits)};
    frame.air.assign((frame.air_bits + 7) / 8, 0);
    const auto info = wire::packSignature(signature);
    for (std::size_t i = 0; i < info.size(); ++i)
        frame.air[i] = info[i];
    return frame;
}

// PROVISIONAL: fec::kCallSignatureCode / kAnswerSignatureCode once fec's RS16 lands.
fec::CodeSpec signatureCode(wire::SignatureKind kind) {
    return {.info_bits = kind == wire::SignatureKind::Call ? 28U : 32U,
            .air_bits = kSignatureCodeBits};
}

SampleTime signatureSamples(wire::SignatureKind /*kind*/) {
    return robustFrameSamples(Modulation::Spread, phy::spreadAirBits(kSignatureCodeBits));
}

}  // namespace ultra::tx
