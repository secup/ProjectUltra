#pragma once

// The OFDM constellation the station is receiving, ready to draw (docs/design/app.md, The
// constellation): the points of the recent members with their ages, and the ideal points of their
// modulation. No window: a frontend draws the points as it likes.

#include <cstdint>
#include <deque>

#include "base/sample_time.hpp"
#include "engine/member_points.hpp"
#include "engine/station_core.hpp"
#include "phy/constellation.hpp"

namespace ultra::app {

class ReceivedConstellation {
   public:
    struct Member {
        engine::MemberPoints received;
        SampleTime shown_from = 0;  // when it came to be shown
        std::uint64_t number = 0;   // of the members added here
    };

    // What the station did, and its clock. A robust frame carries no constellation: one decoded
    // ends what an earlier OFDM member left.
    void heard(const engine::StationEvent& event);
    // The same for a robust frame decoded, by its end.
    void robustFrame(SampleTime end);
    void add(const engine::MemberPoints& points, SampleTime now);
    void advance(SampleTime now);
    void clear();

    // Those still to be seen, the newest last, all of one modulation. None: no member yet, a robust
    // frame since, or the last one faded.
    const std::deque<Member>& members() const { return members_; }
    // The newest one's points and measurements, or null.
    const engine::MemberPoints* latest() const {
        return members_.empty() ? nullptr : &members_.back().received;
    }

    // How long ago a member ended.
    double ageSeconds(const Member& member) const;
    // How far it has come up since it was first shown, 0 to 1.
    double risenBy(const Member& member) const;
    // How brightly it shows for its age, 0 to 1: it comes up over a moment, then fades.
    double strength(const Member& member) const;
    bool risen(const Member& member) const { return risenBy(member) == 1.0; }

    // With a member to show:
    const phy::Constellation& ideal() const { return ideal_; }
    // The square to draw: I and Q from -reach to +reach, on the ideal points' scale. A point may
    // lie outside it.
    double reach() const { return reach_; }

   private:
    double fade(const Member& member) const;

    std::deque<Member> members_;
    std::uint64_t added_ = 0;
    phy::Constellation ideal_;
    double reach_ = 1.0;
    SampleTime now_ = 0;
    SampleTime robust_end_ = 0;  // the last robust frame's
};

}  // namespace ultra::app
