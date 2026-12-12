#include "frame_v2.hpp"
#include "ultra/fec.hpp"  // LDPC encoder/decoder
#include "../fec/frame_interleaver.hpp"  // Frame-level interleaving
#include "../fec/ldpc_codec.hpp"  // For getRecommendedIterations
#include "../fec/turbo_codec.hpp"  // One turbo codeword per OFDM data frame
#include "ultra/logging.hpp"  // LOG_MODEM
#include "ultra/timing_profiler.hpp"
#include <cstring>
#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <memory>
#include <random>

namespace ultra {
namespace protocol {

namespace {

constexpr float kFixedFrameDefaultMinSumFactor = 0.9375f;
constexpr std::array<float, 4> kFixedFrameRetryFactors = {
    0.875f, 0.75f, 0.625f, 0.5f};
constexpr std::array<float, 5> kFixedFramePerturbSigmas = {
    0.3f, 0.7f, 1.0f, 1.5f, 2.0f};
constexpr std::array<float, 5> kFixedFramePerturbFactors = {
    0.75f, 0.625f, 0.875f, 0.75f, 0.625f};

int codeRateCacheIndex(CodeRate rate) {
    switch (rate) {
        case CodeRate::R1_4: return 0;
        case CodeRate::R1_3: return 1;
        case CodeRate::R1_2: return 2;
        case CodeRate::R2_3: return 3;
        case CodeRate::R3_4: return 4;
        case CodeRate::R5_6: return 5;
        case CodeRate::R7_8: return 6;
        default: return 2;
    }
}

LDPCEncoder& fixedFrameEncoderForRate(CodeRate rate) {
    struct EncoderCacheEntry {
        CodeRate rate = CodeRate::AUTO;
        std::unique_ptr<LDPCEncoder> encoder;
    };

    // Expanding the QC-LDPC matrix is expensive (tens of milliseconds on the Pi).
    // Keep one encoder per rate and reuse it on this worker thread.
    thread_local std::array<EncoderCacheEntry, 7> cache;
    EncoderCacheEntry& entry = cache[static_cast<size_t>(codeRateCacheIndex(rate))];
    if (!entry.encoder || entry.rate != rate) {
        entry.encoder = std::make_unique<LDPCEncoder>(rate);
        entry.rate = rate;
    }

    LDPCEncoder& encoder = *entry.encoder;
    encoder.setRate(rate);
    return encoder;
}

LDPCDecoder& fixedFrameDecoderForRate(CodeRate rate) {
    struct DecoderCacheEntry {
        CodeRate rate = CodeRate::AUTO;
        std::unique_ptr<LDPCDecoder> decoder;
    };

    // Matrix expansion is expensive (tens of milliseconds on the Pi).  Rebuilding
    // the graph for every logical frame pushes the receive worker behind real
    // time and causes sync load-shedding.  Cache one decoder per rate; retry code
    // may mutate only runtime knobs, which are reset below on every checkout.
    thread_local std::array<DecoderCacheEntry, 7> cache;
    DecoderCacheEntry& entry = cache[static_cast<size_t>(codeRateCacheIndex(rate))];
    if (!entry.decoder || entry.rate != rate) {
        entry.decoder = std::make_unique<LDPCDecoder>(rate);
        entry.rate = rate;
    }

    LDPCDecoder& decoder = *entry.decoder;
    decoder.setRate(rate);
    decoder.setMaxIterations(fec::LDPCCodec::getRecommendedIterations(rate));
    decoder.setMinSumFactor(kFixedFrameDefaultMinSumFactor);
    return decoder;
}

uint32_t fixedFramePerturbationSeed(const std::vector<float>& llrs) {
    uint32_t data_hash = 0;
    for (size_t j = 0; j < std::min(llrs.size(), size_t(16)); ++j) {
        const uint32_t bits = std::bit_cast<uint32_t>(llrs[j]);
        data_hash ^=
            bits + 0x9e3779b9u + (data_hash << 6) + (data_hash >> 2);
    }
    return data_hash;
}

struct FullScheduleDecodeResult {
    std::vector<uint8_t> decoded;
    bool success = false;
    int iterations = 0;
    int unsatisfied_checks = -1;
    bool used_perturbation = false;
    float winning_factor = kFixedFrameDefaultMinSumFactor;
    float winning_sigma = 0.0f;
    int attempts = 1;
};

// Decode one observation with the production search budget: primary, four
// deterministic factor retries, then five deterministic perturbations.
FullScheduleDecodeResult decodeWithFullFixedFrameSchedule(
    LDPCDecoder& decoder, const std::vector<float>& llrs) {
    FullScheduleDecodeResult result;
    auto decode_once = [&](const std::vector<float>& input) {
        ultra::timing::ScopedTimer timer(
            ultra::timing::globalDecoderProfile().ldpc_cw_total);
        return decoder.decodeSoft(input);
    };

    decoder.setMinSumFactor(kFixedFrameDefaultMinSumFactor);
    result.decoded = decode_once(llrs);
    result.success = decoder.lastDecodeSuccess();
    result.iterations = decoder.lastIterations();
    result.unsatisfied_checks = decoder.lastUnsatisfiedChecks();

    for (float factor : kFixedFrameRetryFactors) {
        if (result.success) {
            break;
        }
        decoder.setMinSumFactor(factor);
        result.decoded = decode_once(llrs);
        ++result.attempts;
        result.success = decoder.lastDecodeSuccess();
        result.iterations = decoder.lastIterations();
        result.unsatisfied_checks = decoder.lastUnsatisfiedChecks();
        if (result.success) {
            result.winning_factor = factor;
        }
    }

    if (!result.success) {
        const uint32_t data_hash = fixedFramePerturbationSeed(llrs);
        for (size_t retry = 0; retry < kFixedFramePerturbSigmas.size(); ++retry) {
            decoder.setMinSumFactor(kFixedFramePerturbFactors[retry]);
            std::mt19937 rng(data_hash + static_cast<uint32_t>(retry) * 997u +
                             static_cast<uint32_t>(retry) * 31u);
            std::normal_distribution<float> noise(
                0.0f, kFixedFramePerturbSigmas[retry]);
            auto perturbed = llrs;
            for (float& llr : perturbed) {
                llr += noise(rng);
            }
            result.decoded = decode_once(perturbed);
            ++result.attempts;
            result.success = decoder.lastDecodeSuccess();
            result.iterations = decoder.lastIterations();
            result.unsatisfied_checks = decoder.lastUnsatisfiedChecks();
            if (result.success) {
                result.used_perturbation = true;
                result.winning_factor = kFixedFramePerturbFactors[retry];
                result.winning_sigma = kFixedFramePerturbSigmas[retry];
                break;
            }
        }
    }

    decoder.setMinSumFactor(kFixedFrameDefaultMinSumFactor);
    return result;
}

bool fixedFramePayloadIsValid(const Bytes& frame_data) {
    if (frame_data.empty()) {
        return false;
    }
    const auto header = v2::parseHeader(frame_data);
    if (!header.valid) {
        return false;
    }
    return header.is_control
               ? v2::ControlFrame::deserialize(frame_data).has_value()
               : v2::DataFrame::deserialize(frame_data).has_value();
}

// A codeword's pre-FEC |LLR| distribution, for decodeFixedFrame's per-codeword log line.
struct LlrAbsSummary {
    float mean = 0.0f;
    float p10 = 0.0f;
    float p50 = 0.0f;
    float p90 = 0.0f;
};

LlrAbsSummary summarizeAbsLlrs(const std::vector<float>& llrs) {
    LlrAbsSummary out;
    if (llrs.empty()) {
        return out;
    }

    std::vector<float> abs_values;
    abs_values.reserve(llrs.size());
    double sum = 0.0;
    for (float llr : llrs) {
        const float a = std::abs(llr);
        abs_values.push_back(a);
        sum += static_cast<double>(a);
    }

    std::sort(abs_values.begin(), abs_values.end());
    auto percentile = [&](float q) -> float {
        if (abs_values.empty()) {
            return 0.0f;
        }
        const float pos = q * static_cast<float>(abs_values.size() - 1);
        const size_t idx = static_cast<size_t>(std::round(pos));
        return abs_values[std::min(idx, abs_values.size() - 1)];
    };

    out.mean = static_cast<float>(sum / static_cast<double>(llrs.size()));
    out.p10 = percentile(0.10f);
    out.p50 = percentile(0.50f);
    out.p90 = percentile(0.90f);
    return out;
}

} // namespace

namespace v2 {

// ============================================================================
// Codeword helpers
// ============================================================================

std::vector<Bytes> splitIntoCodewords(const Bytes& frame_data) {
    return splitIntoCodewords(frame_data, CodeRate::R1_4);
}

std::vector<Bytes> splitIntoCodewords(const Bytes& frame_data, CodeRate rate) {
    std::vector<Bytes> codewords;
    const size_t bytes_per_cw = getBytesPerCodeword(rate);
    const size_t data_payload_size = bytes_per_cw - DATA_CW_HEADER_SIZE;

    // CW0: First 20 bytes of frame data (contains header with 0x554C magic)
    // No modification needed - the magic already identifies it
    {
        Bytes cw0(bytes_per_cw, 0);  // Zero-pad if needed
        size_t cw0_data = std::min(bytes_per_cw, frame_data.size());
        std::memcpy(cw0.data(), frame_data.data(), cw0_data);
        codewords.push_back(std::move(cw0));
    }

    // CW1+: Add marker + index header before payload data
    size_t offset = bytes_per_cw;  // Start after CW0's data
    uint8_t cw_index = 1;

    while (offset < frame_data.size()) {
        Bytes cw(bytes_per_cw, 0);  // Zero-pad if needed

        // Add marker and index
        cw[0] = DATA_CW_MARKER;
        cw[1] = cw_index;

        // Copy payload data (up to 18 bytes)
        size_t remaining = frame_data.size() - offset;
        size_t chunk_size = std::min(data_payload_size, remaining);
        std::memcpy(cw.data() + DATA_CW_HEADER_SIZE, frame_data.data() + offset, chunk_size);

        codewords.push_back(std::move(cw));
        offset += data_payload_size;  // Each CW1+ consumes payload bytes after marker
        cw_index++;
    }

    return codewords;
}

Bytes reassembleCodewords(const std::vector<Bytes>& codewords, size_t expected_size) {
    Bytes result;
    result.reserve(expected_size);

    for (size_t i = 0; i < codewords.size(); i++) {
        size_t remaining = expected_size - result.size();
        if (remaining == 0) break;

        if (i == 0) {
            // CW0: All 20 bytes are frame data (header + payload start)
            size_t to_copy = std::min(remaining, codewords[i].size());
            result.insert(result.end(), codewords[i].begin(), codewords[i].begin() + to_copy);
        } else {
            // CW1+: Skip marker (0xD5) and index, copy payload portion
            // Verify marker byte (optional - for robustness)
            if (codewords[i].size() >= DATA_CW_HEADER_SIZE && codewords[i][0] == DATA_CW_MARKER) {
                size_t payload_size = codewords[i].size() - DATA_CW_HEADER_SIZE;
                size_t to_copy = std::min(remaining, payload_size);
                result.insert(result.end(),
                              codewords[i].begin() + DATA_CW_HEADER_SIZE,
                              codewords[i].begin() + DATA_CW_HEADER_SIZE + to_copy);
            } else {
                // Fallback: old format without marker (backward compatibility during transition)
                size_t to_copy = std::min(remaining, codewords[i].size());
                result.insert(result.end(), codewords[i].begin(), codewords[i].begin() + to_copy);
            }
        }
    }

    return result;
}

Bytes reassembleFixedCodewords(const std::vector<Bytes>& codewords, size_t expected_size) {
    Bytes result;
    result.reserve(expected_size);

    for (const auto& cw : codewords) {
        size_t remaining = expected_size - result.size();
        if (remaining == 0) break;

        size_t to_copy = std::min(remaining, cw.size());
        result.insert(result.end(), cw.begin(), cw.begin() + to_copy);
    }

    return result;
}

bool CodewordStatus::allSuccess() const {
    for (bool d : decoded) {
        if (!d) return false;
    }
    return true;
}

Bytes CodewordStatus::reassemble() const {
    if (decoded.empty() || !decoded[0] || data.empty()) {
        LOG_MODEM(WARN, "reassemble: early return (decoded=%zu, data=%zu)",
                  decoded.size(), data.size());
        return {};
    }

    // Parse header to know total size
    auto info = parseHeader(data[0]);
    if (!info.valid) {
        // Log all 20 bytes to diagnose LDPC false positives vs bit errors
        if (data[0].size() >= 17) {
            LOG_MODEM(WARN, "reassemble: header invalid, CW0[0..16]: "
                      "%02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X %02X (size=%zu)",
                      data[0][0], data[0][1], data[0][2], data[0][3],
                      data[0][4], data[0][5], data[0][6], data[0][7],
                      data[0][8], data[0][9], data[0][10], data[0][11],
                      data[0][12], data[0][13], data[0][14], data[0][15],
                      data[0][16], data[0].size());
        }
        return {};
    }

    // Calculate expected frame size
    size_t expected_size;
    if (info.is_control) {
        expected_size = ControlFrame::SIZE;  // 20 bytes
    } else {
        expected_size = DataFrame::HEADER_SIZE + info.payload_len + DataFrame::CRC_SIZE;
    }

    // Fixed OFDM frames pack raw info bytes contiguously across all fixed CWs.
    // Do not run them through the marker-aware variable-CW reassembler: a real
    // payload byte of 0xD5 at a CW boundary would be mistaken for a marker.
    if (!info.is_control && fixed_frame &&
        info.total_cw >= kMinFixedFrameCodewords &&
        info.total_cw <= kMaxFixedFrameCodewords) {
        return reassembleFixedCodewords(data, expected_size);
    }

    return reassembleCodewords(data, expected_size);
}

// ============================================================================
// LDPC Integration Implementation
// ============================================================================

std::vector<Bytes> encodeFrameWithLDPC(const Bytes& frame_data) {
    // Default to R1/4 for control frames
    return encodeFrameWithLDPC(frame_data, CodeRate::R1_4);
}

std::vector<Bytes> encodeFrameWithLDPC(const Bytes& frame_data, CodeRate rate) {
    std::vector<Bytes> chunks = splitIntoCodewords(frame_data, rate);

    // Create LDPC encoder with specified rate
    LDPCEncoder encoder(rate);

    std::vector<Bytes> encoded_codewords;
    encoded_codewords.reserve(chunks.size());

    for (const auto& chunk : chunks) {
        auto encoded = encoder.encode(chunk);
        encoded_codewords.push_back(std::move(encoded));
    }

    return encoded_codewords;
}

const std::vector<KnownCodewordBit>& burstDescriptorKnownBits() {
    static const std::vector<KnownCodewordBit> bits = [] {
        // Any descriptor: the fixed fields do not depend on the geometry it declares.
        const Bytes frame = whitenControlFrame(
            ControlFrame::makeBurstHeader(kBurstDescriptorIdentity, kBurstDescriptorIdentity,
                                          /*seq=*/0, /*group_size=*/2, /*cw_per_frame=*/1,
                                          Modulation::QPSK, CodeRate::R1_4,
                                          /*interleave_flags=*/0)
                .serialize());
        std::vector<KnownCodewordBit> out;
        // bytes 0-3: magic, type, flags; bytes 6-11: source and destination hashes.
        for (size_t byte : {0u, 1u, 2u, 3u, 6u, 7u, 8u, 9u, 10u, 11u}) {
            for (int b = 7; b >= 0; --b) {
                out.push_back({static_cast<uint16_t>(byte * 8 + static_cast<size_t>(7 - b)),
                               static_cast<uint8_t>((frame[byte] >> b) & 1u)});
            }
        }
        // The R1/4 codeword carries 162 information bits; the frame's 160 come first and the
        // encoder pads the last two with zeros (LDPCEncoder::encode).
        for (size_t pos = ControlFrame::SIZE * 8; pos < LDPC_INFO_BITS; ++pos) {
            out.push_back({static_cast<uint16_t>(pos), 0});
        }
        return out;
    }();
    return bits;
}

// ============================================================================
// Fixed-Codeword Frame Implementation
// ============================================================================

namespace {
constexpr int kLdpcCodewordBits = static_cast<int>(LDPC_CODEWORD_BITS);  // n = 648 (Z=27)
}  // namespace

Bytes padFixedFrameInfo(const Bytes& frame_data, size_t total_info_bytes) {
    Bytes padded = frame_data;
    if (padded.size() < total_info_bytes) {
        // WHITEN THE PAD with a deterministic PRBS, NOT zeros. A zero pad makes a mostly-
        // empty frame (e.g. the ~90%-padding FILE_START) LDPC-encode to long runs of the
        // SAME 16QAM constellation point; a systematic channel-estimate error then hits all
        // of them the same way -> correlated symbol errors that LDPC (built for RANDOM
        // errors) cannot fix. Measured: an unwhitened FILE_START fails with biased LLRs
        // (llr_avg≈4-6, high unsat) while random-data frames in the SAME group decode clean
        // -- purely a payload-entropy effect. Whitening the pad gives every frame diverse
        // symbols. RX-transparent: the receiver reads payload_len bytes and ignores the pad,
        // so no de-whitening and no compat bit are needed. (The turbo data frame whitens
        // the WHOLE info block on top of this; see fec/turbo_codec.hpp.)
        const size_t pad_start = padded.size();
        padded.resize(total_info_bytes);
        uint32_t r = 0x9E3779B9u;  // fixed nonzero seed -> deterministic xorshift32 PRBS
        for (size_t i = pad_start; i < total_info_bytes; ++i) {
            r ^= r << 13; r ^= r >> 17; r ^= r << 5;
            padded[i] = static_cast<uint8_t>(r);
        }
    } else if (padded.size() > total_info_bytes) {
        padded.resize(total_info_bytes);  // Truncate (caller should have chunked)
    }
    return padded;
}

size_t ofdmFixedFrameInfoBytes(CodeRate rate, int cw_count) {
    return static_cast<size_t>(sanitizeFixedFrameCodewords(cw_count)) * getBytesPerCodeword(rate);
}

size_t ofdmSessionPayloadCapacity(CodeRate rate, int cw_count) {
    const size_t info = ofdmFixedFrameInfoBytes(rate, cw_count);
    return info > kOfdmCompactHeaderBytes ? info - kOfdmCompactHeaderBytes : 0;
}

Bytes encodeTurboFixedFrame(const Bytes& frame_data, CodeRate rate, int cw_count) {
    cw_count = sanitizeFixedFrameCodewords(cw_count);
    const size_t total_info_bytes = ofdmFixedFrameInfoBytes(rate, cw_count);
    const int air_bits = cw_count * kLdpcCodewordBits;
    return fec::turbo::encode(padFixedFrameInfo(frame_data, total_info_bytes), air_bits);
}

CodewordStatus turboFrameStatusShell(int cw_count) {
    const size_t n = static_cast<size_t>(sanitizeFixedFrameCodewords(cw_count));

    CodewordStatus status;
    status.fixed_frame = true;
    status.decoded.assign(n, false);
    status.data.assign(n, Bytes{});
    status.iterations.assign(n, 0);
    status.unsatisfied_checks.assign(n, 1);
    status.used_perturbation.assign(n, 0);
    status.harq_attempts.assign(n, 1);
    return status;
}

CodewordStatus decodeTurboFixedFrame(const std::vector<float>& air_soft, CodeRate rate,
                                     int cw_count, Bytes* hard_info_bytes) {
    cw_count = sanitizeFixedFrameCodewords(cw_count);
    const size_t air_bits = static_cast<size_t>(cw_count * kLdpcCodewordBits);
    const size_t n = static_cast<size_t>(cw_count);
    CodewordStatus status = turboFrameStatusShell(cw_count);
    if (air_soft.size() < air_bits) {
        return status;
    }

    const size_t total_info_bytes = n * getBytesPerCodeword(rate);
    const auto r = fec::turbo::decode(std::span<const float>(air_soft.data(), air_bits),
                                      total_info_bytes);
    std::fill(status.iterations.begin(), status.iterations.end(), r.iterations);
    if (hard_info_bytes) {
        *hard_info_bytes = r.info_bytes;  // de-whitened hard decisions (valid or not)
    }
    if (r.crc_ok) {
        status.data[0] = r.info_bytes;
        std::fill(status.decoded.begin(), status.decoded.end(), true);
        // Defense in depth: CRC-32C passed, the frame's own header/frame CRCs must too.
        if (!fixedFramePayloadIsValid(status.reassemble())) {
            LOG_MODEM(WARN, "turbo: CRC-32C ok but frame header/CRC invalid (cw=%d) — rejected", cw_count);
            std::fill(status.decoded.begin(), status.decoded.end(), false);
            status.data[0].clear();
        } else {
            std::fill(status.unsatisfied_checks.begin(), status.unsatisfied_checks.end(), 0);
        }
    }
    LOG_MODEM(DEBUG, "turbo: cw=%d K=%d N=%zu iters=%d crc=%d stop=%d |llr|=%.2f clip=%.3f",
              cw_count, fec::turbo::infoBitsForBytes(total_info_bytes), air_bits, r.iterations,
              r.crc_ok ? 1 : 0, static_cast<int>(r.stop), r.mean_abs_llr, r.clip_fraction);
    return status;
}

Bytes encodeFixedFrame(const Bytes& frame_data, CodeRate rate, int cw_count) {
    using namespace fec;

    cw_count = sanitizeFixedFrameCodewords(cw_count);
    const int codeword_bits = kLdpcCodewordBits;
    const size_t bytes_per_cw = getBytesPerCodeword(rate);
    const size_t total_info_bytes = static_cast<size_t>(cw_count) * bytes_per_cw;

    // Pad frame data to exactly N CWs worth of info bytes.
    Bytes padded = padFixedFrameInfo(frame_data, total_info_bytes);

    // Split into fixed-size info chunks and LDPC encode each
    LDPCEncoder& encoder = fixedFrameEncoderForRate(rate);
    std::vector<std::vector<uint8_t>> coded_codewords;
    coded_codewords.reserve(static_cast<size_t>(cw_count));
    for (int cw = 0; cw < cw_count; ++cw) {
        Bytes info_chunk(padded.begin() + cw * bytes_per_cw,
                         padded.begin() + (cw + 1) * bytes_per_cw);
        coded_codewords.push_back(encoder.encode(info_chunk));  // 81 bytes (648 bits)
    }

    // Frame-level interleaving spreads bits ACROSS the frame's codewords. When
    // cw_count==1 there is no other codeword to spread bits across, so the step
    // is omitted (the result is just the lone codeword's coded bytes).
    if (cw_count == 1) {
        return coded_codewords.empty() ? Bytes{} : coded_codewords[0];
    }
    return FrameInterleaver::interleave(coded_codewords, cw_count, codeword_bits);
}

CodewordStatus decodeFixedFrame(const std::vector<float>& interleaved_soft, CodeRate rate,
                                int cw_count) {
    using namespace fec;
    ultra::timing::ScopedTimer _profile_(
        ultra::timing::globalDecoderProfile().decode_fixed_frame_total);

    cw_count = sanitizeFixedFrameCodewords(cw_count);
    const int codeword_bits = kLdpcCodewordBits;
    const size_t total_frame_bits =
        static_cast<size_t>(FrameInterleaver::totalFrameBits(cw_count, codeword_bits));

    CodewordStatus status;
    status.fixed_frame = true;
    status.decoded.resize(static_cast<size_t>(cw_count), false);
    status.data.resize(static_cast<size_t>(cw_count));
    status.iterations.assign(static_cast<size_t>(cw_count), 0);
    status.unsatisfied_checks.assign(static_cast<size_t>(cw_count), -1);
    status.used_perturbation.assign(static_cast<size_t>(cw_count), 0);
    status.harq_attempts.assign(static_cast<size_t>(cw_count), 0);

    // Check we have enough soft bits
    if (interleaved_soft.size() < total_frame_bits) {
        return status;  // All failed - not enough data
    }

    // Deinterleave to restore original CW order (frame-level), symmetric with the
    // encoder — when cw_count==1 the frame-level interleaver is skipped, so the
    // incoming soft bits ARE the lone codeword's soft bits.
    std::vector<std::vector<float>> cw_soft_bits;
    if (cw_count == 1) {
        cw_soft_bits.emplace_back(interleaved_soft.begin(),
                                  interleaved_soft.begin() + std::min(
                                      interleaved_soft.size(),
                                      static_cast<size_t>(codeword_bits)));
    } else {
        cw_soft_bits = FrameInterleaver::deinterleave(interleaved_soft, cw_count, codeword_bits);
    }

    // Decode each codeword. Min-sum factor 0.9375 (closer to BP) is the default. The
    // decoder comes from a rate-keyed thread-local cache; rebuilding the matrix per
    // frame is too expensive for the live audio deadline.
    LDPCDecoder& decoder = fixedFrameDecoderForRate(rate);
    const size_t bytes_per_cw = getBytesPerCodeword(rate);

    for (int cw = 0; cw < cw_count; ++cw) {
        const auto& cw_bits = cw_soft_bits[static_cast<size_t>(cw)];

        float llr_sum = 0.0f;
        for (float llr : cw_bits) {
            llr_sum += llr;
        }
        const float llr_avg = cw_bits.empty() ? 0.0f : llr_sum / cw_bits.size();
        const auto llr_summary = summarizeAbsLlrs(cw_bits);

        auto result = decodeWithFullFixedFrameSchedule(decoder, cw_bits);
        const bool success = result.success && result.decoded.size() >= bytes_per_cw;
        if (success && result.attempts > 1) {
            LOG_MODEM(INFO,
                      "CW[%d]: RETRY OK (factor=%.4f sigma=%.1f attempts=%d iters=%d)",
                      cw, result.winning_factor, result.winning_sigma, result.attempts,
                      result.iterations);
        }
        LOG_MODEM(INFO, "CW[%d]: %s (iters=%d, unsat=%d, llr_avg=%.2f, |llr|=mean %.2f p10 %.2f p50 %.2f p90 %.2f)",
                  cw, success ? "OK" : "FAIL", result.iterations, result.unsatisfied_checks,
                  llr_avg, llr_summary.mean, llr_summary.p10,
                  llr_summary.p50, llr_summary.p90);

        const size_t i = static_cast<size_t>(cw);
        status.decoded[i] = success;
        status.iterations[i] = result.iterations;
        status.unsatisfied_checks[i] = result.unsatisfied_checks;
        status.used_perturbation[i] = result.used_perturbation ? 1 : 0;
        status.harq_attempts[i] = 1;
        if (success) {
            status.data[i].assign(result.decoded.begin(), result.decoded.begin() + bytes_per_cw);
        }
    }

    // ========================================================================
    // FRAME-VALIDATED FALSE-POSITIVE RECOVERY
    // ========================================================================
    // LDPC syndrome success is not payload correctness: the verdict is gated by
    // the complete header and frame CRC.
    if (!status.allSuccess() || fixedFramePayloadIsValid(status.reassemble())) {
        return status;
    }

    int perturbed_cws = 0;
    for (uint8_t used : status.used_perturbation) {
        perturbed_cws += used != 0 ? 1 : 0;
    }
    LOG_MODEM(WARN,
              "LDPC false positive: all CW syndromes passed but frame CRC failed "
              "(perturbed_cws=%d)",
              perturbed_cws);

    // A perturbation-produced wrong codeword is random code-space output; never
    // search around it.
    if (perturbed_cws == 0) {
        // Deliberately no bit-flip salvage: a syndrome-valid wrong LDPC codeword
        // differs by at least the code distance, so a CRC-syndrome search around
        // it delivers a byte-corrupt file. Re-decoding an entire CW under four
        // deterministic factors is the only fallback.
        static constexpr std::array<float, 4> recovery_factors = {
            0.75f, 0.625f, 0.5f, 0.875f};
        for (float factor : recovery_factors) {
            for (int cw = 0; cw < cw_count; ++cw) {
                const auto& candidate_bits = cw_soft_bits[static_cast<size_t>(cw)];
                const auto original_data = status.data[static_cast<size_t>(cw)];
                decoder.setMinSumFactor(factor);
                std::vector<uint8_t> re_decoded;
                {
                    ultra::timing::ScopedTimer timer(
                        ultra::timing::globalDecoderProfile().ldpc_cw_total);
                    re_decoded = decoder.decodeSoft(candidate_bits);
                }
                if (!decoder.lastDecodeSuccess() || re_decoded.size() < bytes_per_cw) {
                    continue;
                }
                Bytes replacement(re_decoded.begin(), re_decoded.begin() + bytes_per_cw);
                if (replacement == original_data) {
                    continue;
                }
                status.data[static_cast<size_t>(cw)] = std::move(replacement);
                if (fixedFramePayloadIsValid(status.reassemble())) {
                    decoder.setMinSumFactor(kFixedFrameDefaultMinSumFactor);
                    LOG_MODEM(INFO, "CW[%d]: FALSE POSITIVE RECOVERED (factor=%.3f)",
                              cw, factor);
                    return status;
                }
                status.data[static_cast<size_t>(cw)] = original_data;
            }
        }
        decoder.setMinSumFactor(kFixedFrameDefaultMinSumFactor);
        LOG_MODEM(WARN, "LDPC false positive: recovery FAILED, marking frame as decode failure");
    } else {
        LOG_MODEM(WARN, "LDPC false positive: perturbation involved; marking frame failed");
    }
    for (auto&& decoded_ok : status.decoded) {
        decoded_ok = false;
    }
    return status;
}

DataFrame makeFixedDataFrame(const std::string& src, const std::string& dst,
                              uint16_t seq, const Bytes& payload, CodeRate rate,
                              int cw_count, size_t payload_capacity) {
    cw_count = sanitizeFixedFrameCodewords(cw_count);
    const size_t capacity = payload_capacity > 0 ? payload_capacity
        : getFixedFramePayloadCapacity(rate, cw_count);

    // Truncate or use as-is
    Bytes actual_payload = payload;
    if (actual_payload.size() > capacity) {
        actual_payload.resize(capacity);
    }

    // Create frame with explicit fixed-frame total_cw
    DataFrame frame;
    frame.type = FrameType::DATA;
    frame.flags = Flags::VERSION_V2;
    frame.seq = seq;
    frame.src_hash = hashCallsign(src);
    frame.dst_hash = hashCallsign(dst);
    frame.payload = actual_payload;
    frame.payload_len = static_cast<uint16_t>(actual_payload.size());
    frame.total_cw = static_cast<uint8_t>(cw_count);

    return frame;
}

} // namespace v2

} // namespace protocol
} // namespace ultra
