#pragma once
// INV-MCDPSK-DATA-COMBINE-001: soft combining of failed compact MC-DPSK DATA frames.
//
// A compact DATA frame (protocol/mcdpsk_frame) is ONE turbo codeword whose sequence number rides
// inside the codeword, so a frame that fails does not know which frame it is, and the existing
// sequence-keyed buffer (fec::SoftCombineBuffer, used by OFDM) cannot hold it. Guessing the number
// from the ARQ state was tried on OFDM and fed a fade's confidently wrong LLRs back into later
// decodes. Here a failed frame is matched by its CONTENT:
//
//   - Identity. Two receptions of one codeword agree in sign far beyond chance; two different
//     codewords do not. The statistic z = sum(t_a t_b) / sqrt(sum(t_a^2 t_b^2)), t = tanh(LLR/2),
//     runs over the air positions of the SECOND constituent encoder's parity only:
//       * not the systematic bits: frames of one session share header bits, and a file of constant
//         bytes shares every one of them;
//       * not encoder 1's parity: it reads the information in field order, and the 8-state RSC's
//         response to one input bit is periodic (period 7, closed under addition), so two
//         differences early in the frame (the end-of-turn flag at bit 6, a sequence number's low
//         bits at 22-23) leave the SAME parity difference over the whole frame once in ~7 pairs:
//         measured z 5-8 between different frames under the flag-flip hypothesis;
//       * encoder 2 reads the bits through the S-random interleaver, and any difference also moves
//         the CRC-32C (~16 bits at scattered positions), so its parity differences break up.
//     ~N(0,1) for different frames; ~sqrt(N) x mean(t_a t_b) for the same one.
//   - The end-of-turn flag. A resend may carry another PHYSICAL_BURST_END bit than the first send
//     (the marker goes on whatever frame ends the turn); every other byte of a sequence number's
//     frame is fixed. The turbo code (two RSC encoders, terminated, whitening, CRC-32C, rate
//     matching) is affine over GF(2), so the two codewords differ by ONE fixed pattern,
//     encode(x ^ d) ^ encode(x), d = the flag bit. A copy is matched both as sent and with the
//     pattern flipped (DPSK: negated LLRs; 16-FSK: tone index XOR, jointMfskSoftBits' tone_masks).
//   - Combining. Matched copies form a cluster in its first copy's codeword. DPSK adds LLRs
//     (calibrated, so the sum is the joint likelihood); 16-FSK demodulates the copies jointly (the
//     shared tone posterior; summing bit LLRs lost ~2 dB at four copies on the handshake). The
//     32-bit session CRC judges every combined decode: a wrong match costs one failed decode, never
//     a false frame.
//   - Identity only PROPOSES. On a constant-byte file even encoder 2's parity reaches z 6-7 for a
//     few frame pairs out of ~1000 at a strong SNR (frames that differ in a few information bits
//     share parity stretches), so nothing is decided on z alone: a copy is tried against the
//     likeliest clusters (z >= kTryZ) and the 32-bit session CRC judges; a decode stands only when
//     the NEW copy carries the decoded codeword (kCopyCarriesZ, the handshake combiner's guard);
//     a copy that decodes nothing joins a cluster only at kJoinZ (a wrong join costs that cluster
//     some gain, never a frame). A failed resend of a frame decoded before is NOT recognised by z:
//     with no CRC to check it, a different frame of a constant file could be taken for it over
//     and over.
//
// Copies age out (kWindowSamples), a re-demodulation of the same reception replaces its copy (no
// self-combining), and the session's end clears everything. ULTRA_MCDPSK_DATA_COMBINE=0 = off (A/B).
#include "protocol/mcdpsk_frame.hpp"
#include "psk/multi_carrier_dpsk.hpp"
#include "ultra/types.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace ultra {

class McDpskDataCombiner {
public:
    // The session geometry a compact DATA frame was received at, and the direction it travelled.
    struct Geometry {
        int codewords = 0;
        CodeRate rate = CodeRate::R1_4;
        Modulation modulation = Modulation::DBPSK;
        uint32_t src_hash = 0;
        uint32_t dst_hash = 0;
        bool operator==(const Geometry& o) const {
            return codewords == o.codewords && rate == o.rate && modulation == o.modulation &&
                   src_hash == o.src_hash && dst_hash == o.dst_hash;
        }
    };

    struct Outcome {
        bool ok = false;
        Bytes v2_frame;  // the rebuilt v2 DATA frame (mcdpsk_frame::decode's), the new copy's flag
        int copies = 0;  // receptions combined
        double z = 0.0;  // the new copy's identity statistic against its likeliest held frame
        bool stored = false;  // not recovered: the copy is held (false: not a usable copy)
        bool joined = false;  // ... with copies of the same frame (else alone)
    };

    // A combined decode is tried with the kTryClusters likeliest clusters at z >= kTryZ (the CRC
    // judges; a miss costs one decode). A copy that decodes nothing joins a cluster at kJoinZ, above
    // every different-frame z measured at the SNRs where frames fail (max 3.3 in 60 pairs at 2 dB
    // under one copy's threshold, random and constant-byte payloads). kCopyCarriesZ: the new copy
    // must carry a combined decode's codeword. kDropZ: a decoded frame retires its held copies.
    static constexpr double kTryZ = 2.5;
    static constexpr size_t kTryClusters = 3;
    static constexpr double kJoinZ = 4.0;
    static constexpr double kCopyCarriesZ = 3.0;
    static constexpr double kDropZ = 5.0;
    static constexpr size_t kMaxCopies = 24;             // all clusters together
    static constexpr size_t kMaxCopiesPerCluster = 8;    // +9 dB at most
    // Five minutes: several resend rounds at the slowest rung (a 16-FSK frame ~5 s, its RTO ~40 s).
    static constexpr uint64_t kWindowSamples = 300ULL * 48000ULL;
    // Re-demodulations of one reception (the first frame's rung/CFO/look-ahead retries) share its
    // sync position; frames of a burst are a frame length (>= 0.5 s) apart.
    static constexpr uint64_t kSameReceptionSamples = 4800;

    // A compact DATA frame failed alone. soft: its air LLRs (at least airBitsFor(codewords,
    // modulation); positive = bit 0); mfsk: the 16-FSK observation behind them (nullptr, or no
    // symbols, at a DPSK rung); stream_pos: the frame's position on a monotonic sample clock.
    // Returns the frame when combining recovers it; otherwise the copy is held for later.
    Outcome onFailed(const Geometry& g, const std::vector<float>& soft,
                     const MultiCarrierDPSKDemodulator::MfskObservation* mfsk, uint64_t stream_pos);

    // A compact DATA frame decoded (alone or combined): held copies of it are dropped.
    void noteDecoded(const Geometry& g, const Bytes& v2_frame, uint64_t stream_pos);

    void clear();
    size_t heldCopies() const;

    // ULTRA_MCDPSK_DATA_COMBINE: anything but "0" (or unset) = on.
    static bool enabled();

    // Exposed for tests.
    // The air-bit pattern by which a frame with PHYSICAL_BURST_END differs from the same frame
    // without it (1 = differs), air order, airBitsFor(codewords, modulation) long.
    static const std::vector<uint8_t>& turnEndFlipPattern(int codewords, CodeRate rate,
                                                          Modulation modulation);
    // Air positions of encoder 2's parity (decoder slots [2K, 3K)), ascending.
    static const std::vector<uint32_t>& parityPositions(int codewords, CodeRate rate,
                                                        Modulation modulation);
    // The identity statistic over `positions`; flip (may be empty) negates b where set.
    static double identityZ(const std::vector<float>& a, const std::vector<float>& b,
                            const std::vector<uint8_t>& flip,
                            const std::vector<uint32_t>& positions);

private:
    struct Copy {
        std::vector<float> soft;  // this copy's own air LLRs
        MultiCarrierDPSKDemodulator::MfskObservation mfsk;  // symbols == 0: none
        bool flipped = false;     // its end-of-turn flag differs from copies[0]'s
        uint64_t pos = 0;
    };
    struct Cluster {
        Geometry g;
        std::vector<Copy> copies;     // copies[0]'s codeword is the cluster's
        std::vector<float> combined;  // all copies, in copies[0]'s codeword
    };

    // The cluster's copies (all, or all but `skip`) plus an optional extra copy, as soft bits in
    // copies[0]'s codeword.
    static std::vector<float> combine(const Cluster& c, const Copy* extra, size_t skip);
    static void rebase(Cluster& c);
    void expire(uint64_t now);
    // A re-demodulation of this reception at the same geometry replaces its copy (another rung is
    // another hypothesis and stays).
    void dropSameReception(const Geometry& g, uint64_t now);
    void enforceCapacity();

    std::vector<Cluster> clusters_;
};

}  // namespace ultra
