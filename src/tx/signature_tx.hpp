#pragma once

// A short call's signature key-down frame (wire/signature.hpp): the info, coded with fec's
// signature code for its kind, as one spread frame behind the chirp, sent as a control job is
// (RobustFrames, UpDown).

#include <optional>

#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "tx/tx_job.hpp"
#include "wire/signature.hpp"

namespace ultra::tx {

// None for a signature no sender could key (wire::validSignature).
std::optional<TxFrame> signatureTxFrame(const wire::Signature& signature);

// The code a signature of this kind is sent at (fec's RS16 signature codes).
fec::CodeSpec signatureCode(wire::SignatureKind kind);

// A signature's length on the air, its chirp and tail included.
SampleTime signatureSamples(wire::SignatureKind kind);

}  // namespace ultra::tx
