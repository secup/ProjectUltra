#pragma once

// A short call's signature key-down frame (wire/signature.hpp): the info, coded with fec's
// signature code for its kind, as one spread frame behind the chirp, sent as a control job is
// (RobustFrames, UpDown).

#include <optional>

#include "base/band.hpp"
#include "base/sample_time.hpp"
#include "fec/codec.hpp"
#include "sync/chirp.hpp"
#include "tx/tx_job.hpp"
#include "wire/signature.hpp"

namespace ultra::tx {

// None for a signature no sender could key (wire::validSignature).
std::optional<TxFrame> signatureTxFrame(const wire::Signature& signature);

// The code a signature of this kind is sent at (fec's RS16 signature codes).
fec::CodeSpec signatureCode(wire::SignatureKind kind);

// A signature's length on `band`'s air, its chirp at `length` and tail included.
SampleTime signatureSamples(Band band, wire::SignatureKind kind,
                            sync::ChirpLength length = sync::ChirpLength::Full);

}  // namespace ultra::tx
