#pragma once

#include "types.hpp"
#include <memory>

namespace ultra {

/**
 * LDPC Encoder
 *
 * Low-Density Parity-Check codes for near-Shannon-limit performance.
 * Uses codes optimized for our block sizes and rate adaptivity.
 *
 * Why LDPC:
 * - Approaches Shannon limit within 0.5 dB
 * - Parallelizable decoding
 * - Well-suited for soft-decision input
 * - Proven in DVB-S2, WiFi, 5G
 */
class LDPCEncoder {
public:
    // lifting_size Z selects the codeword length: Z=27 -> n=648 (default; every
    // production codeword). Any other Z lifts the same base matrix and shifts
    // (Z=81 -> n=1944); no production path constructs one since 2026-12-04, the
    // LongLiftLDPC CTest still verifies the lift.
    explicit LDPCEncoder(CodeRate rate, int lifting_size = 27);
    ~LDPCEncoder();

    // Encode data block, returns coded bits
    Bytes encode(ByteSpan data);

    // Get code rate
    CodeRate getRate() const;

    // Set code rate (for rate adaptation)
    void setRate(CodeRate rate);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/**
 * LDPC Decoder
 *
 * Iterative belief-propagation decoder.
 * Accepts soft bits for best performance.
 */
class LDPCDecoder {
public:
    // lifting_size Z must match the encoder (Z=27 -> n=648, the production code).
    explicit LDPCDecoder(CodeRate rate, int lifting_size = 27);
    ~LDPCDecoder();

    // Decode from hard bits
    Bytes decode(ByteSpan coded_data);

    // Decode from soft bits (LLRs) - much better performance
    Bytes decodeSoft(std::span<const float> llrs);

    // Check if last decode succeeded (CRC/parity check)
    bool lastDecodeSuccess() const;

    // Get number of iterations used in last decode
    int lastIterations() const;

    // Get the final LDPC syndrome weight from the last decode attempt.
    // Zero means all parity checks were satisfied; positive values are
    // unsatisfied checks after the final BP/min-sum iteration.
    int lastUnsatisfiedChecks() const;

    // Set code rate
    void setRate(CodeRate rate);

    // Get current code rate
    CodeRate getRate() const;

    // Set max iterations (tradeoff: more = better correction, slower)
    void setMaxIterations(int max_iter);

    // Set min-sum normalization factor (default 0.75, range 0.5-1.0)
    // Different factors give different message-passing dynamics, useful for decoder diversity
    void setMinSumFactor(float factor);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/**
 * Interleaver
 *
 * Spreads burst errors across multiple code blocks.
 * Critical for HF where fading causes error bursts.
 */
class Interleaver {
public:
    Interleaver(size_t rows, size_t cols);

    Bytes interleave(ByteSpan data);
    Bytes deinterleave(ByteSpan data);

    // Soft bit versions
    std::vector<float> interleave(std::span<const float> soft_bits);
    std::vector<float> deinterleave(std::span<const float> soft_bits);

    // Debug access
    size_t getPermutation(size_t i) const { return i < permutation_.size() ? permutation_[i] : 0; }
    size_t getRows() const { return rows_; }
    size_t getCols() const { return cols_; }

private:
    size_t rows_, cols_;
    std::vector<size_t> permutation_;
};

} // namespace ultra
