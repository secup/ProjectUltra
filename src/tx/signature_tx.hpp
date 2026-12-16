#pragma once

// A short call's signature key-down frame (wire/signature.hpp): the info, coded with fec's
// signature code for its kind, as one spread frame behind the chirp, sent as a control job is
// (RobustFrames, UpDown).

#include "base/sample_time.hpp"
#include "tx/tx_job.hpp"
#include "wire/signature.hpp"

namespace ultra::tx {

TxFrame signatureTxFrame(const wire::Signature& signature);

// A signature's length on the air, its chirp and tail included.
SampleTime signatureSamples(wire::SignatureKind kind);

}  // namespace ultra::tx
