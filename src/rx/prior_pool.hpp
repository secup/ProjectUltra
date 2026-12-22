#pragma once

// The call's channel evidence on one path (docs/design/rx.md, OFDM frames, the prior's pool): each
// OFDM frame's leave-one-out evidence on the prior ladder (phy::choosePrior), kept while the
// channel's second-order statistics may be taken as the same, so a frame's choice rests on the
// call's earlier frames as well as its own. One pool per call and geometry: every sender-receiver
// pair is its own path, and a pool never passes to another call or to a monitored one. The path's
// CFO across bursts is the call's too (sync::CfoTracker: what a chirpless burst is read at), kept
// beside it and dropped with it, and so are its failed DATA members' soft bits (MemberCopies).

#include <array>
#include <cstddef>
#include <deque>
#include <memory>
#include <utility>

#include "phy/ofdm_prior_choice.hpp"
#include "rx/member_copies.hpp"
#include "rx/rx_event.hpp"
#include "sync/cfo_tracker.hpp"
#include "wire/station.hpp"

namespace ultra::rx {

// How long a frame's evidence stays in the pool, in seconds of stream: the ionosphere's Doppler
// and delay spreads hold for minutes (ITU-R F.1487's channel is a stationary one, over a
// measurement's minutes). A change sooner is the frame's own evidence's to catch: the pool
// decides only what a frame cannot (phy::choosePrior).
inline constexpr double kPriorMemoryS = 60.0;

struct PriorPath {
    wire::StationHash from;
    wire::StationHash to;
    std::size_t carriers;

    bool operator==(const PriorPath&) const = default;
};

class PriorPool {
   public:
    explicit PriorPool(PriorPath path) : path_(path) {}

    const PriorPath& path() const { return path_; }
    std::size_t size() const { return frames_.size(); }
    // The evidence of the frames kept within kPriorMemoryS before `at` (stream samples).
    phy::PriorEvidence before(double at) const;
    // A frame's evidence at `at` (stream samples).
    void add(double at, const phy::PriorEvidence& frame);
    sync::CfoTracker& cfo() { return cfo_; }
    const sync::CfoTracker& cfo() const { return cfo_; }
    MemberCopies& copies() { return copies_; }

   private:
    struct Frame {
        double at;
        phy::PriorEvidence evidence;
    };

    PriorPath path_;
    std::deque<Frame> frames_;
    sync::CfoTracker cfo_;
    MemberCopies copies_;
};

// A receiver's pools: a call's one path, or the two of a call a monitor hears, the latest kept.
class PathPools {
   public:
    // The path's pool, a new one on a path not held.
    std::shared_ptr<PriorPool> at(const PriorPath& path);
    // The path's pool as it stands; null: none.
    const PriorPool* find(const PriorPath& path) const;
    // The pool a new caller's burst opened (rx.md, A burst from a new caller): kept apart, with the
    // last kFirstBursts, until the call that burst makes takes it.
    FirstBurstId open(std::shared_ptr<PriorPool> first);
    // A new call learns its channel anew: every call's pool goes. One made by `first` keeps that
    // burst's, once. Other new callers' wait on.
    void newCall(FirstBurstId first = FirstBurstId::None);
    // The sender's DATA came on another waveform (MemberCopies::clear).
    void clearCopies();
    // The frames the latest path's pool holds.
    std::size_t evidenceFrames() const { return pools_[0] ? pools_[0]->size() : 0; }

   private:
    std::array<std::shared_ptr<PriorPool>, 2> pools_{};  // the latest first
    struct First {
        FirstBurstId id;
        std::shared_ptr<PriorPool> pool;
    };
    // More than can decode before their events are handled: a burst outlasts the engine's step.
    static constexpr std::size_t kFirstBursts = 4;
    std::deque<First> firsts_;  // oldest first
    std::uint32_t last_first_ = 0;
};

}  // namespace ultra::rx
