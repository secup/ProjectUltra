#pragma once

// A short transfer's tail (docs/design/link.md, The tail): once every frame still due fits one
// burst, the burst carries those m frames and copies of them, n slots in all, from the floor (or
// m, if more) up to W, instead of always W. The copies go round-robin, oldest first, so a piece's
// copies sit as far apart as the burst allows. n minimises the burst's air plus the chance that
// some piece is lost in every copy times the cost of another round, with the member losses the
// session measured.

#include <cstddef>
#include <functional>
#include <vector>

#include "base/sample_time.hpp"

namespace ultra::link {

// Member losses along a burst as a two-state chain: p the chance a member is lost, q the chance it
// is lost when the member before it was. A fade spans several members (seconds on a fading path),
// so q exceeds p there and copies side by side share it; on a flat channel q is p.
struct LossChain {
    double p;
    double q;
};

// What the sender measured at its rung, from the bursts whose answer was usable: each member sent
// once in its burst, lost if the answer still names it missing, and each pair of neighbouring
// such members. The prior is the operating point's: a rung runs where its decode odds are 9
// (rate's operating SNR, x50 plus width ln 9), so p0 = 1 / (1 + 9), and q0 = p0 (independent
// losses until the masks show otherwise), each weighted as one burst of W members, the controller's
// unit of evidence.
class MemberLoss {
   public:
    static constexpr double kOperatingLoss = 0.1;

    // One answered burst: each slot's outcome where its member went once (`known`), and lost.
    void count(const std::vector<bool>& known, const std::vector<bool>& lost);
    void reset() { *this = MemberLoss{}; }
    // The estimate with each prior weighted as `window` observations.
    LossChain chain(std::size_t window) const;

   private:
    std::size_t members_ = 0;
    std::size_t lost_ = 0;
    std::size_t after_lost_ = 0;  // known members whose known neighbour before was lost
    std::size_t lost_after_lost_ = 0;
};

// The chance that some piece of `due` is lost in every copy, `slots` holding them round-robin
// (slot j carries piece j mod due), the losses along the burst the chain `loss`: exact for that
// chain (a pass over the slots with the last slot's state and the pieces kept so far).
double tailLoss(std::size_t due, std::size_t slots, LossChain loss);

// A tail burst's bounds: `due` distinct frames, every one the transfer still owes; its window W;
// the fewest slots it may carry (a floor above W means W).
struct TailBounds {
    std::size_t due;
    std::size_t window;
    std::size_t floor;
};

// The tail burst's slots: max(due, floor) up to W, the one minimising burst(n) +
// tailLoss(due, n, loss) x round. Ties go to fewer slots. `burst` is a burst's air at n slots,
// `round` what one more round costs.
std::size_t tailSlots(TailBounds bounds, LossChain loss,
                      const std::function<SampleTime(std::size_t)>& burst, SampleTime round);

}  // namespace ultra::link
