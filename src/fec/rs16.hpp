#pragma once

// Reed-Solomon over GF(16): the codes of the short call's signatures (docs/design/fec.md, The
// signatures' code). GF(16) is GF(2)[x] / (x^4 + x + 1) with alpha = 2. An (n, k) code is the
// (15, 15 - n + k) code shortened by its 15 - n leading zero symbols, C(n - k): generator g(n - k)
// with roots alpha^1 .. alpha^(n - k), systematic, the k information symbols first and the n - k
// parity symbols last, its minimum distance n - k + 1. Each symbol rides the air as a 14-bit word
// of an inner (14, 4) code, the simplex code without its last column: bit j of nibble v is the
// parity of v & (j + 1), j = 0 .. 13, two words differing in at least 7 bits. So a signature
// carries its 4-bit symbols at 14 air bits each (the energy the reply's report lag already spends:
// docs/design/fec.md).
// Every word is then offset by the coset g(n - k - 1), a word of C(n - k - 1) outside C(n - k)
// that touches the parity only. The codes nest (C(7) inside C(6)): without the offset every call
// word (14, 7) would also be an answer word (14, 8). With it, a word of a code with k info symbols
// and one of a code with k' > k differ by a nonzero word of C(n - k' - 1): in at least n - k'
// symbols (6 between the two signatures), whatever their information.

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "fec/codec.hpp"
#include "fec/llr.hpp"

namespace ultra::fec {

inline constexpr std::size_t kRs16SymbolBits = 4;
inline constexpr std::size_t kRs16SymbolAirBits = 14;  // the inner code's
inline constexpr std::size_t kRs16MaxSymbols = 15;
// The family's largest k: an answer's 8 symbols. A decode guards against every word of every
// code of the family, so its bound takes guardDistance() symbols.
inline constexpr std::size_t kRs16MaxInfoSymbols = 8;

// The most information bits a decode leaves free: a signature's receiver knows the station hash
// it expects, so a call leaves 4 (its deaf-after class) and an answer 8. More is not a search.
inline constexpr std::size_t kRs16MaxFreeBits = 8;

// The most a decode accepts a signature that is not one of its candidates (another station's,
// or another of the candidates themselves), union over the candidates it tried, when the soft
// bits are log-likelihood ratios in nats. The decision's threshold follows from it (decode).
// The operator's target sets it. A false call keys the callee's transmitter uninvited: at most one
// a day for a station taking calls beside a busy QSO, one chirp every 10 s (360 an hour, each read
// as a signature), is 1 / (24 x 360) = 1.2e-4 a decode.
inline constexpr double kRs16FalseAcceptance = 1e-4;

// The short call's signatures (wire/signature.hpp): a call, RS(14, 7), the callee's hash and its
// deaf-after class; an answer, RS(14, 8), the answerer's hash, its class and frame 3's code.
inline constexpr CodeSpec kCallSignatureCode{
    .info_bits = 28, .air_bits = 196, .family = CodeFamily::ReedSolomon16};
inline constexpr CodeSpec kAnswerSignatureCode{
    .info_bits = 32, .air_bits = 196, .family = CodeFamily::ReedSolomon16};

// A ReedSolomon16 spec: info_bits whole symbols (k of 4 bits), air_bits whole inner words (n of
// 14 bits), 0 < k <= kRs16MaxInfoSymbols < n <= 15.
bool isValidRs16(const CodeSpec& spec);

class Rs16Code {
   public:
    explicit Rs16Code(const CodeSpec& spec);  // isValidRs16
    const CodeSpec& spec() const { return spec_; }
    // n - k + 1: two of the code's words differ in at least this many symbols.
    std::size_t distance() const { return n_ - k_ + 1; }
    // The least number of symbols a word of this code differs in from any other word of any code
    // of the family: distance(), or n - kRs16MaxInfoSymbols across codes (the coset's).
    std::size_t guardDistance() const;
    // The information symbols' inner words (codec.hpp): the rest follow from them.
    std::size_t systematicAirBits() const { return k_ * kRs16SymbolAirBits; }

    // info: infoBytes(spec) bytes, MSB-first (bits past info_bits ignored). air: airBytes(spec)
    // bytes, MSB-first, the symbols' inner words in order.
    void encode(std::span<const std::uint8_t> info, std::span<std::uint8_t> air) const;

    // A known-bit soft decode (Codec::decode's contract). Every candidate block (the known bits,
    // each value of the free ones) that `check` accepts is scored by the log-likelihood of its
    // codeword; the best is accepted when no other word of the family, of any information or code,
    // can score within T of it: any other differs from it in at least guardDistance() symbols, so
    // none scores more than its own score plus the sum of the guardDistance() largest per-symbol
    // gaps (a symbol's best other value less its own, and every positive gap beyond those). T =
    // ln(tried / kRs16FalseAcceptance): a codeword c is accepted when another, r, was sent only if
    // p(y | c) / p(y | r) >= e^T, which has probability at most e^-T under r. A decode that cannot
    // tell, a signature faded in guardDistance() symbols, refuses. More than kRs16MaxFreeBits free
    // bits, or no candidate the check accepts: Converged, info the known bits. All soft bits zero
    // (or not finite): NoEnergy. air_posterior, when asked, is air_llrs: the decode adds no
    // extrinsic evidence. half_agreement is 0.5 (not a turbo measure).
    DecodeOutcome decode(std::span<const Llr> air_llrs, InfoCheck check,
                         std::span<std::uint8_t> info, KnownBits known,
                         std::span<Llr> air_posterior);

   private:
    void encodeSymbols(std::span<const std::uint8_t> info) const;
    void readSymbols(std::span<const Llr> air_llrs);
    std::size_t searchCandidates(std::span<const std::uint8_t> info, InfoCheck check,
                                 std::size_t free);
    double bestOtherBound() const;

    CodeSpec spec_;
    std::size_t n_;
    std::size_t k_;
    std::vector<std::uint8_t> generator_;  // monic, highest degree first, n - k + 1 coefficients
    std::array<std::uint8_t, kRs16MaxSymbols> coset_{};  // g(n - k - 1) in the last n - k symbols
    // Workspaces: encode and decode allocate nothing.
    mutable std::array<std::uint8_t, kRs16MaxSymbols> symbols_{};
    std::array<std::array<double, 16>, kRs16MaxSymbols> metric_{};  // symbol x value, nats
    std::array<std::uint8_t, kRs16MaxSymbols> best_symbols_{};
    std::vector<std::uint8_t> candidate_;
    std::vector<std::uint8_t> best_;
    std::array<std::size_t, kRs16MaxFreeBits> free_{};
};

}  // namespace ultra::fec
