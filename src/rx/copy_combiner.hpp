#pragma once

// Recovery: receptions of one frame that each failed, joined (docs/design/rx.md). A frame sent
// again unchanged (a retried Connect) is the same codeword, so adding the receptions' hypothesis
// metrics gives what one reception at their combined SNR would.

#include <cstddef>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "phy/soft_bits.hpp"

namespace ultra::rx {

// How strongly two receptions' soft bits agree: sum(t_a t_b) / sqrt(sum(t_a^2 t_b^2)) with
// t = tanh(llr / 2). Receptions of different codewords (independent bits) give z ~ N(0, 1);
// receptions of one codeword give z growing with the length and both SNRs. 0 without evidence.
double copyMatchZ(std::span<const float> a, std::span<const float> b);

// Whether two receptions read as one codeword, a test of identity rather than of any relation.
// With S = sum(t_a t_b) and M = sum((t_a t_b)^2): S / sqrt(M) (copyMatchZ) must stand out of what
// unrelated codewords give, and S must pass the midpoint between what two receptions of one
// codeword give and what two of related codewords do. Calibrated soft bits agree with their
// codeword's bit with probability (1 + |t|) / 2, so one codeword's receptions give E[S] = M; two
// codewords sharing a fraction f of their bits give (2f - 1) M, and the midpoint is f M.
// `related`: what a codeword of this shape shares with another frame's (relatedAgreement); one
// sharing the most measured (0.8, 2f - 1 = 0.6) stays about 2 spreads under the midpoint at the
// two-copy threshold (M about 100), the typical one 4.
// Frames of one call with the same payload come that close (Codex on #133); a copy whose soft
// bits are overconfident by up to 1 / related (DPSK on fading, docs/design/phy.md) still passes.
// A codeword known for sure is a reception with |t| = 1. A join's test: tentative, the CRC judges
// what it decodes. Weak receptions (M under (kMatchZ / related)^2, about 25) pass on the z test
// alone and cannot tell a related frame from a copy (Codex on #133): two seq-differing Connects at
// mean |LLR| 0.77 join about 3 % of the time.
bool sameCodeword(std::span<const float> a, std::span<const float> b, double related);

// Whether `b` is proven a reception of `a`'s codeword: S stands kMatchZ spreads (S's spread is at
// most sqrt(M) under any codeword) above f M, the mean S of a codeword sharing (1 + f) / 2 of its
// bits, halfway to a copy. Real frames of one call share up to 0.85 (seq 63/64 and 16383/16384,
// whose 7 and 14 flipped bits one constituent encoder absorbs; most 0.70-0.74), past f, so the
// midpoint alone is no proof. A release's test: what it drops is gone, so a reception too weak to
// prove itself (M under (kMatchZ / (1 - f))^2, about 216; more if its soft bits are
// overconfident) stays held until its epoch's capacity pushes it out.
bool provenSameCodeword(std::span<const float> a, std::span<const float> b, double related);

// What a codeword shares on average with another of its code whose information block differs in
// a few bits, the seq first: every air bit carrying an information bit, and half the parity.
// Single pairs spread around it (0.70-0.80 at rate 1/2, mean 0.73 against 0.75).
double relatedAgreement(std::size_t systematic_air_bits, std::size_t air_bits);

struct JoinedCopies {
    phy::SoftSymbols symbols;           // the new reception plus every matching held one
    std::vector<std::size_t> held_ids;  // the held receptions it used
};

class CopyCombiner {
   public:
    // Codewords of unrelated content share half their bits.
    static constexpr double kUnrelated = 0.5;
    // related[shape]: relatedAgreement of each shape's code; kUnrelated for a shape not given.
    explicit CopyCombiner(std::vector<double> related = {});

    // The new reception joined with every held reception of the same shape that reads as its
    // codeword (sameCodeword); nullopt when none does.
    std::optional<JoinedCopies> join(std::size_t shape, std::size_t epoch,
                                     const phy::SoftSymbols& symbols,
                                     std::span<const float> llrs) const;
    // Holds a reception refused as `shape` under acceptance `epoch` (receptions join only within
    // one), provisionally: its frame may still decode as a longer shape, and a later copy may need
    // it before then. Returns its id.
    std::size_t hold(std::size_t shape, std::size_t epoch, phy::SoftSymbols symbols,
                     std::vector<float> llrs);
    // Every shape refused these receptions' frame: they stay, the oldest confirmed beyond
    // kHeldCopies of their shape and epoch dropped. A misreading held provisionally never pushes
    // a real copy out.
    void confirm(std::span<const std::size_t> held_ids);
    // Forgets held receptions: a decoded frame's misreadings. Ids already gone are ignored. The
    // receptions a decoded join used are not forgotten for it: the release decides
    // (forgetCopiesOf), so one that only resembled the frame survives.
    void forget(std::span<const std::size_t> held_ids);
    // Forgets the receptions of `shape` in `epoch` proven to be `codeword` (provenSameCodeword),
    // a decoded frame's air bits as certain soft bits: copies of a frame already decoded would
    // push live ones out. Another frame's held reception stays, however much the two share.
    void forgetCopiesOf(std::size_t shape, std::size_t epoch, std::span<const float> codeword);
    // Confirmed receptions `epoch` keeps per shape: kHeldCopies unless set. A burst's epoch keeps
    // kHeldCopies per place of its window: every frame in flight may need its copies.
    void setCapacity(std::size_t epoch, std::size_t copies);
    // Receptions held, provisional or confirmed.
    std::size_t size() const { return held_.size(); }
    // Whether the reception `id` is still held.
    bool holds(std::size_t id) const;
    // Forgets the receptions of epochs before `epoch`.
    void forgetEpochsBefore(std::size_t epoch);
    // Confirmed receptions kept per shape and epoch. Each further copy adds less (two give up to 3
    // dB, four 6 dB) while every held one costs a match test per failure, and a call that is not
    // through after four sends of its Connect is better retried by its operator.
    static constexpr std::size_t kHeldCopies = 3;
    // Independent codewords reach this z with probability 1e-4 (the N(0, 1) tail). A match only
    // proposes a join: the CRC judges what is decoded, and receptions join only within the
    // acceptance (epoch) they were judged under (RobustReceiver::setAcceptance).
    static constexpr double kMatchZ = 3.72;

   private:
    struct Held {
        std::size_t id;
        std::size_t shape;
        std::size_t epoch;
        phy::SoftSymbols symbols;
        std::vector<float> llrs;
        bool confirmed = false;
    };
    std::size_t capacityOf(std::size_t epoch) const;
    double relatedOf(std::size_t shape) const;
    std::vector<double> related_;
    std::vector<Held> held_;                                       // oldest first
    std::vector<std::pair<std::size_t, std::size_t>> capacities_;  // epoch, copies: those set
    std::size_t next_id_ = 0;
};

}  // namespace ultra::rx
