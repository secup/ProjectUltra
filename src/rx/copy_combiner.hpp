#pragma once

// Recovery: receptions of one frame that each failed, joined (docs/design/rx.md). A frame sent
// again unchanged (a retried Connect) is the same codeword, so adding the receptions' hypothesis
// metrics gives what one reception at their combined SNR would.

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "fec/codec.hpp"
#include "phy/soft_bits.hpp"
#include "wire/data_frame.hpp"

namespace ultra::rx {

// A reception's t = tanh(LLR / 2) a bit, what the codeword tests multiply: kept where one reception
// is compared with many, so a comparison is products alone.
class SoftSigns {
   public:
    explicit SoftSigns(std::span<const float> llrs);
    std::span<const float> bits() const { return bits_; }

   private:
    std::vector<float> bits_;
};

// Whether two receptions read as one codeword, a test of identity rather than of any relation. With
// S = sum(t_a t_b) and M = sum((t_a t_b)^2): S / sqrt(M) must stand out of what unrelated codewords
// give, and S must pass the midpoint between what two receptions of one codeword give and what two
// of related codewords do. Calibrated soft bits agree with their codeword's bit with probability (1
// + |t|) / 2, so one codeword's receptions give E[S] = M; two codewords sharing a fraction f of
// their bits give (2f - 1) M, and the midpoint is f M. `related`: f, what a codeword of this shape
// shares with another frame's on average (relatedAgreement). A copy whose soft bits are
// overconfident by up to 1 / f (DPSK on fading, docs/design/phy.md) still passes. A codeword known
// for sure is a reception with |t| = 1. A join's test: tentative, the CRC judges what it decodes.
// Weak receptions (M under (kMatchZ / related)^2, about 25) pass on the z test alone and cannot
// tell a related frame from a copy: two seq-differing Connects at mean |LLR| 0.77 join about 3 % of
// the time.
bool sameCodeword(std::span<const float> a, std::span<const float> b, double related);
bool sameCodeword(const SoftSigns& a, const SoftSigns& b, double related);

// The same for two OFDM DATA members, whose M must also reach kMemberFloor. Members misread at a
// wrong CFO share a faint pattern the data does not set: at a tiny M, S / sqrt(M) passes on it. A
// copy's calibrated soft bits give S a mean of M and, if their errors are independent and spread
// over many bits, a spread of sqrt(M): under the floor about 1 % of true copies passed the z test,
// and the floor costs those. It is no bound on false matches: a strong shared pattern passes, and
// the CRC judges the join.
inline constexpr double kMemberFloor = 1.93;  // (kMatchZ - 2.33)^2, 2.33 the 1 % tail
bool sameMember(const SoftSigns& a, const SoftSigns& b);

// Whether `b` is proven a reception of `a`'s codeword: S stands kMatchZ spreads (S's spread is at
// most sqrt(M) under any codeword) above f M, the mean S of a codeword sharing (1 + f) / 2 of its
// bits, halfway to a copy. Under v2's fixed whitening real frames of one call shared up to 0.85
// (seq 63/64 and 16383/16384), past f, so the midpoint alone is no proof. A release's test: what it
// drops is gone. So M must also reach (kMatchZ / (1 - f))^2 (about 216 at f 0.75), what a copy
// needs to pass on its mean: every product (t_a t_b)^2 is at most 1, so M that large spreads the
// evidence over at least as many bits, and a reception whose few informative bits happen to fall
// where a related codeword agrees with `a` cannot pass on z alone (16 such bits at |t| 0.05 did). A
// reception too weak to prove itself stays held until its epoch's capacity or its age pushes it
// out.
bool provenSameCodeword(std::span<const float> a, std::span<const float> b, double related);
bool provenSameCodeword(const SoftSigns& a, const SoftSigns& b, double related);
// The M a proof needs at least, (kMatchZ / (1 - related))^2: a reception whose M is under it is
// never proven, whatever the codeword.
double proofFloor(double related);

// What a codeword shares on average with another of its code whose information block differs in a
// few bits, the seq first: every air bit carrying an information bit, and half the parity. Under
// v2's fixed whitening real frames of one call shared 0.70-0.74, and up to 0.85; wire's head
// whitening brings them to about 0.5.
double relatedAgreement(std::size_t systematic_air_bits, std::size_t air_bits);

// The codeword of an accepted block as certain soft bits, |t| = 1: what a release proves the held
// receptions against.
std::vector<float> codewordLlrs(const fec::Codec& codec, std::span<const std::uint8_t> info);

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

    // Whether join would add a held reception to one read as `llrs`.
    bool holdsCopyOf(std::size_t shape, std::size_t epoch, std::span<const float> llrs) const;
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
    // A burst proven to be `shape` (a frame of it decoded at that shape) has had its every
    // member's event. A reception of that shape is forgotten at the kMaxSends-th such closure
    // counted from its own burst's, inclusive: a hold is taken before its burst closes. A frame
    // known missing goes in every burst, holes first, so one sent kMaxSends times has had them all
    // by then, its last copy's join done at that closure's events; a frame past the ACK's mask
    // waits (docs/design/link.md, The reach) and may lose a join. A hold from a burst not proven
    // ages from the next proven one: one burst longer.
    void noteBurst(std::size_t shape);
    // A frame has decoded: a reception held kHoldDecodes decodes ago is forgotten, so none
    // outlives the data seq's wrap (a later frame of the same seq is another frame).
    void noteDecoded();
    // Half the data seq space: within one call the seq can come round again only after every seq
    // between has been acknowledged, each a decoded frame (the selective-repeat ambiguity bound,
    // with the window's margin).
    static constexpr std::size_t kHoldDecodes =
        std::size_t{1} << (std::numeric_limits<decltype(wire::DataHeader::seq)>::digits - 1);
    // Confirmed receptions kept per shape and epoch. Each further copy adds less (two give up to 3
    // dB, four 6 dB) while every held one costs a match test per failure, and a call that is not
    // through after four sends of its Connect is better retried by its operator.
    static constexpr std::size_t kHeldCopies = 3;
    // Independent codewords reach this z with probability 1e-4 (the N(0, 1) tail). A match only
    // proposes a join: the CRC judges what is decoded, and receptions join only within the
    // acceptance (epoch) they were judged under (RobustReceiver::setExpectation).
    static constexpr double kMatchZ = 3.72;

   private:
    struct Held {
        std::size_t id;
        std::size_t shape;
        std::size_t epoch;
        phy::SoftSymbols symbols;
        std::vector<float> llrs;
        bool confirmed = false;
        std::size_t bursts_then = 0;   // bursts_[shape] when held
        std::size_t decoded_then = 0;  // decoded_ when held
    };
    std::size_t burstsOf(std::size_t shape) const;
    std::size_t capacityOf(std::size_t epoch) const;
    double relatedOf(std::size_t shape) const;
    std::vector<double> related_;
    std::vector<Held> held_;                                       // oldest first
    std::vector<std::pair<std::size_t, std::size_t>> capacities_;  // epoch, copies: those set
    std::size_t next_id_ = 0;
    std::vector<std::size_t> bursts_;  // per shape: bursts that have had their every event
    std::size_t decoded_ = 0;          // frames decoded
};

}  // namespace ultra::rx
