#pragma once

// The OFDM constellation the station is receiving, ready to draw (docs/design/app.md, The
// constellation): the newest member's points, the ideal points of its modulation, and a smooth
// density of the recent members' that fades with time. No window: a frontend shows density() as a
// texture, or draws the points itself.

#include <cstddef>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "engine/member_points.hpp"
#include "engine/station_core.hpp"
#include "phy/constellation.hpp"

namespace ultra::app {

class ReceivedConstellation {
   public:
    // The density's side in cells. Its narrowest dot is about three cells wide, so a square of 300
    // to 600 pixels shows it smooth with linear filtering.
    static constexpr std::size_t kSide = 256;

    ReceivedConstellation();

    // What the station did, and its clock. A robust frame carries no constellation: one decoded
    // ends what an earlier OFDM member left.
    void heard(const engine::StationEvent& event);
    void add(const engine::MemberPoints& points, SampleTime now);
    void advance(SampleTime now);
    void clear();

    // The newest member's points and measurements; null when there are none to show: no member yet,
    // a robust frame since, or the last one faded.
    const engine::MemberPoints* latest() const { return showing_ ? &latest_ : nullptr; }

    // For latest()'s modulation, and only with one:
    const phy::Constellation& ideal() const { return ideal_; }
    // The square drawn: I and Q from -reach to +reach, on the ideal points' scale.
    double reach() const { return reach_; }

    // kSide x kSide values in [0, 1], row by row from the top (+Q), I rising to the right. A
    // member's own peak is 1, whatever its modulation; recent members average, and with none coming
    // it fades. All zero without latest().
    std::span<const float> density() const { return shown_; }

   private:
    // What is left at `now` of a density that was whole at `since`.
    double fade(SampleTime since, SampleTime now) const;
    double historyKept(SampleTime now) const;
    double newestWeight(SampleTime now) const;
    void foldNewest(SampleTime now);
    double kernelCells(std::span<const engine::ReceivedPoint> points) const;
    void drawNewest();

    bool showing_ = false;  // latest_ is there to show
    engine::MemberPoints latest_;
    phy::Constellation ideal_;
    double reach_ = 1.0;
    std::vector<float> newest_;   // latest_'s density
    SampleTime newest_from_ = 0;  // when it came to be shown
    // The members' before it, added up: `history_weight_` of them, as of `history_at_`.
    std::vector<float> history_;
    double history_weight_ = 0.0;
    SampleTime history_at_ = 0;
    std::vector<float> shown_;
    std::vector<float> scratch_;
    SampleTime robust_end_ = 0;  // the last robust frame's
};

}  // namespace ultra::app
