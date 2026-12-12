// Compact OFDM DATA frame — see ofdm_data_frame.hpp.
#include "ofdm_data_frame.hpp"

#include "fec/turbo_codec.hpp"
#include "ultra/timing_profiler.hpp"

#include <algorithm>

namespace ultra {
namespace protocol {
namespace ofdm_frame {

namespace {
constexpr int kAirBlockBits = static_cast<int>(v2::LDPC_CODEWORD_BITS);  // 648 air bits per codeword
}  // namespace

size_t infoBytesFor(CodeRate rate, int cw_count) {
    return v2::ofdmFixedFrameInfoBytes(rate, cw_count);
}

bool fits(ByteSpan v2_data_frame, CodeRate rate, int cw_count) {
    const auto frame = v2::DataFrame::deserialize(v2_data_frame);
    if (!frame || frame->type != v2::FrameType::DATA) {
        return false;
    }
    const size_t info = infoBytesFor(rate, v2::sanitizeFixedFrameCodewords(cw_count));
    return info > kHeaderBytes && frame->payload.size() <= info - kHeaderBytes;
}

std::optional<Bytes> encode(ByteSpan v2_data_frame, CodeRate rate, int cw_count,
                            const Position& position) {
    const auto frame = v2::DataFrame::deserialize(v2_data_frame);
    if (!frame || frame->type != v2::FrameType::DATA) {
        return std::nullopt;
    }
    cw_count = v2::sanitizeFixedFrameCodewords(cw_count);
    const size_t info = infoBytesFor(rate, cw_count);
    if (info <= kHeaderBytes || frame->payload.size() > info - kHeaderBytes) {
        return std::nullopt;
    }
    const uint32_t seed = sessionCrcSeed(frame->src_hash, frame->dst_hash);
    Bytes block(kHeaderBytes);
    // payload.size() <= info - kHeaderBytes (< 16 x 81 bytes): the 16-bit length holds it.
    writeHeader(block.data(), frame->flags, frame->seq, packPosition(position),
                static_cast<uint16_t>(frame->payload.size()), seed);
    block.insert(block.end(), frame->payload.begin(), frame->payload.end());
    return fec::turbo::encode(v2::padFixedFrameInfo(block, info),
                              cw_count * kAirBlockBits, seed);
}

std::optional<Header> parseHeader(const Bytes& info, CodeRate rate, int cw_count,
                                  uint32_t src_hash, uint32_t dst_hash) {
    return parseHeaderWithSeed(info, rate, cw_count, sessionCrcSeed(src_hash, dst_hash));
}

DecodeResult decode(std::span<const float> air_llrs, CodeRate rate, int cw_count,
                    uint32_t src_hash, uint32_t dst_hash, bool session_known) {
    DecodeResult out;
    cw_count = v2::sanitizeFixedFrameCodewords(cw_count);
    const size_t info = infoBytesFor(rate, cw_count);
    const size_t air_bits = static_cast<size_t>(cw_count * kAirBlockBits);
    if (info <= kHeaderBytes || air_llrs.size() < air_bits) {
        return out;
    }
    fec::turbo::DecodeOptions opts;
    if (session_known) {
        opts.crc_seed = sessionCrcSeed(src_hash, dst_hash);
        opts.check_alt_crc_seed = true;  // the v2 layout: the plain CRC
        opts.alt_crc_seed = 0;
    }
    const auto r = fec::turbo::decode(air_llrs.first(air_bits), info, opts);
    out.iterations = r.iterations;
    out.hard_info = r.info_bytes;
    if (!r.crc_ok) {
        return out;
    }
    const bool compact = session_known && !r.alt_crc_seed_matched;
    if (!compact) {
        out.ok = true;
        out.frame = r.info_bytes;  // the v2 frame as sent (+ pad); the caller validates it
        return out;
    }
    const auto h = parseHeader(r.info_bytes, rate, cw_count, src_hash, dst_hash);
    if (!h) {
        return out;  // CRC-32C passed but the header is inconsistent: reject
    }
    v2::DataFrame frame;
    frame.type = v2::FrameType::DATA;
    frame.flags = h->flags;
    frame.seq = h->seq;
    frame.src_hash = src_hash & 0xFFFFFFu;
    frame.dst_hash = dst_hash & 0xFFFFFFu;
    frame.total_cw = static_cast<uint8_t>(cw_count);
    frame.payload_len = h->length;
    frame.payload.assign(r.info_bytes.begin() + kHeaderBytes,
                         r.info_bytes.begin() + kHeaderBytes + h->length);
    out.frame = frame.serialize();
    out.position = h->position;
    out.compact = true;
    out.ok = true;
    return out;
}

std::optional<Header> parseHeaderWithSeed(const Bytes& info, CodeRate rate, int cw_count,
                                          uint32_t seed) {
    auto h = readHeader(info, seed);
    if (!h) return std::nullopt;
    const size_t capacity = infoBytesFor(rate, v2::sanitizeFixedFrameCodewords(cw_count));
    if (capacity <= kHeaderBytes || h->length > capacity - kHeaderBytes) return std::nullopt;
    return h;
}

bool padMatches(const Bytes& info, const Header& header) {
    const size_t used = kHeaderBytes + header.length;
    if (used > info.size()) return false;
    const Bytes expected =
        v2::padFixedFrameInfo(Bytes(info.begin(), info.begin() + static_cast<std::ptrdiff_t>(used)),
                              info.size());
    return std::equal(expected.begin() + static_cast<std::ptrdiff_t>(used), expected.end(),
                      info.begin() + static_cast<std::ptrdiff_t>(used));
}

std::optional<Bytes> rebuildFrame(const Bytes& info, const Header& header, int cw_count,
                                  uint32_t src_hash, uint32_t dst_hash) {
    // decode()'s rebuild: the v2 frame the protocol above the modem would have seen. Until
    // 2026-12-12 an `info` shorter than its header read past the end, and one shorter than the
    // announced payload serialized a payload_len the payload did not have.
    const size_t end = kHeaderBytes + static_cast<size_t>(header.length);
    if (info.size() < end) return std::nullopt;
    v2::DataFrame frame;
    frame.type = v2::FrameType::DATA;
    frame.flags = header.flags;
    frame.seq = header.seq;
    frame.src_hash = src_hash & 0xFFFFFFu;
    frame.dst_hash = dst_hash & 0xFFFFFFu;
    frame.total_cw = static_cast<uint8_t>(v2::sanitizeFixedFrameCodewords(cw_count));
    frame.payload_len = header.length;
    frame.payload.assign(info.begin() + kHeaderBytes, info.begin() + static_cast<std::ptrdiff_t>(end));
    return frame.serialize();
}

SeedSearchResult decodeSeedSearch(std::span<const float> air_llrs, CodeRate rate, int cw_count,
                                  std::span<const SeedHypothesis> hypotheses, bool solve) {
    SeedSearchResult out;
    cw_count = v2::sanitizeFixedFrameCodewords(cw_count);
    const size_t info = infoBytesFor(rate, cw_count);
    const size_t air_bits = static_cast<size_t>(cw_count * kAirBlockBits);
    if (info <= kHeaderBytes || air_llrs.size() < air_bits) {
        return out;
    }
    std::vector<uint32_t> seeds;
    seeds.reserve(hypotheses.size());
    for (const auto& h : hypotheses) seeds.push_back(h.seed);
    fec::turbo::DecodeOptions opts;
    opts.crc_seed = 0;  // the v2 layout: the plain CRC (decode() without a session)
    opts.extra_crc_seeds = std::span<const uint32_t>(seeds.data(), seeds.size());
    opts.solve_crc_seed = solve;
    const auto r = fec::turbo::decode(air_llrs.first(air_bits), info, opts);
    out.decoded.iterations = r.iterations;
    out.decoded.hard_info = r.info_bytes;
    if (r.crc_ok && r.matched_extra_seed < 0) {
        out.decoded.ok = true;  // v2 layout: the caller validates the v2 frame (decodeStatus)
        out.decoded.frame = r.info_bytes;
        return out;
    }
    if (r.crc_ok) {
        const auto& hyp = hypotheses[static_cast<size_t>(r.matched_extra_seed)];
        const auto h = parseHeaderWithSeed(r.info_bytes, rate, cw_count, hyp.seed);
        if (!h) return out;  // CRC-32C passed, the header did not: reject (decode()'s rule)
        auto frame = rebuildFrame(r.info_bytes, *h, cw_count, hyp.src_hash, hyp.dst_hash);
        if (!frame) return out;
        out.matched = r.matched_extra_seed;
        out.decoded.ok = true;
        out.decoded.compact = true;
        out.decoded.position = h->position;
        out.decoded.frame = std::move(*frame);
        return out;
    }
    if (!r.seed_solved) return out;
    const auto h = parseHeaderWithSeed(r.info_bytes, rate, cw_count, r.solved_crc_seed);
    if (!h || !padMatches(r.info_bytes, *h)) return out;
    out.candidate = true;
    out.candidate_seed = r.solved_crc_seed;
    out.candidate_header = *h;
    out.candidate_info = r.info_bytes;
    return out;
}

v2::CodewordStatus decodeStatus(const std::vector<float>& air_soft, CodeRate rate, int cw_count,
                                uint32_t src_hash, uint32_t dst_hash,
                                bool session_known, DecodeResult* detail) {
    // One OFDM DATA-frame decode: the receiver's fixed-frame decode bucket (one sample per frame
    // decode attempt, as decodeFixedFrame counts the LDPC fixed frames).
    ultra::timing::ScopedTimer _profile_(
        ultra::timing::globalDecoderProfile().decode_fixed_frame_total);
    v2::CodewordStatus status = v2::turboFrameStatusShell(cw_count);
    DecodeResult d = decode(std::span<const float>(air_soft.data(), air_soft.size()), rate,
                            cw_count, src_hash, dst_hash, session_known);
    std::fill(status.iterations.begin(), status.iterations.end(), d.iterations);
    if (d.ok) {
        status.data[0] = d.frame;
        std::fill(status.decoded.begin(), status.decoded.end(), true);
        // Defense in depth for the v2 layout (CRC-32C passed): its own header/frame CRCs must too.
        // A compact frame was rebuilt from a header that passed its own CRC.
        if (!d.compact && !v2::DataFrame::deserialize(status.reassemble()).has_value()) {
            std::fill(status.decoded.begin(), status.decoded.end(), false);
            status.data[0].clear();
            d.ok = false;
        } else {
            std::fill(status.unsatisfied_checks.begin(), status.unsatisfied_checks.end(), 0);
        }
    }
    if (detail) *detail = std::move(d);
    return status;
}

v2::CodewordStatus decodeStatusSeedSearch(const std::vector<float>& air_soft, CodeRate rate,
                                          int cw_count, std::span<const SeedHypothesis> hypotheses,
                                          bool solve, SeedSearchResult* detail) {
    ultra::timing::ScopedTimer _profile_(
        ultra::timing::globalDecoderProfile().decode_fixed_frame_total);
    v2::CodewordStatus status = v2::turboFrameStatusShell(cw_count);
    SeedSearchResult d = decodeSeedSearch(std::span<const float>(air_soft.data(), air_soft.size()),
                                          rate, cw_count, hypotheses, solve);
    std::fill(status.iterations.begin(), status.iterations.end(), d.decoded.iterations);
    if (d.decoded.ok) {
        status.data[0] = d.decoded.frame;
        std::fill(status.decoded.begin(), status.decoded.end(), true);
        if (!d.decoded.compact && !v2::DataFrame::deserialize(status.reassemble()).has_value()) {
            std::fill(status.decoded.begin(), status.decoded.end(), false);
            status.data[0].clear();
            d.decoded.ok = false;
        } else {
            std::fill(status.unsatisfied_checks.begin(), status.unsatisfied_checks.end(), 0);
        }
    }
    if (detail) *detail = std::move(d);
    return status;
}

}  // namespace ofdm_frame
}  // namespace protocol
}  // namespace ultra
