#pragma once

// Soft bits: the log-likelihood ratio ln(P(bit = 0) / P(bit = 1)) of one coded bit. Positive means
// 0. Both decoders are invariant to a uniform scale of their input (max-log-MAP and normalised
// min-sum compare sums of LLRs), so a demodulator's calibration error moves no decision as long as
// it is the same on every bit of a frame; no clip is applied here.

namespace ultra::fec {

using Llr = float;

}  // namespace ultra::fec
