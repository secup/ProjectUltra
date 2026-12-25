#include "app/received_constellation.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

#include "base/units.hpp"
#include "phy/robust_family.hpp"

namespace ultra::app {

namespace {

// A member fades by e in this many of its own lengths, so a slow band's stay as long, in members,
// as a fast one's.
constexpr double kFadeMembers = 2.0;
// A new member's points come up over this long, not at once.
constexpr double kRiseSeconds = 0.25;
// Below one step of an 8-bit screen nothing is left to show.
constexpr double kFaded = 1.0 / 256.0;

// Past the outermost ideal point by as far as its nearest neighbour stands: a scatter still worth
// decoding stays inside.
double reachOf(const phy::Constellation& ideal) {
    float outermost = 0.0F;
    float nearest = std::numeric_limits<float>::infinity();
    for (std::size_t p = 0; p < ideal.points.size(); ++p) {
        const dsp::Complex point = ideal.points[p];
        outermost = std::max({outermost, std::abs(point.real()), std::abs(point.imag())});
        for (std::size_t other = 0; other < p; ++other)
            nearest = std::min(nearest, std::abs(point - ideal.points[other]));
    }
    return static_cast<double>(outermost + nearest);
}

}  // namespace

void ReceivedConstellation::clear() {
    members_.clear();
    robust_end_ = 0;
}

void ReceivedConstellation::heard(const engine::StationEvent& event) {
    if (event.kind != engine::StationEventKind::FrameHeard ||
        event.frame_kind != rx::RxEventKind::FrameDecoded || !phy::robustModemRow(event.modulation))
        return;
    robustFrame(event.evidence.end);
}

void ReceivedConstellation::robustFrame(SampleTime end) {
    if (end <= robust_end_) return;
    if (!members_.empty() && latest()->end < end) clear();
    robust_end_ = end;
}

void ReceivedConstellation::add(const engine::MemberPoints& points, SampleTime now) {
    if (points.end <= robust_end_) return;
    if (members_.empty() || latest()->modulation != points.modulation) {
        members_.clear();
        ideal_ = phy::constellationOf(points.modulation);
        reach_ = reachOf(ideal_);
    }
    members_.push_back({.received = points, .shown_from = now, .number = added_++});
    advance(now);
}

void ReceivedConstellation::advance(SampleTime now) {
    now_ = now;
    while (!members_.empty() && fade(members_.front()) < kFaded)
        members_.pop_front();
}

double ReceivedConstellation::ageSeconds(const Member& member) const {
    return secondsFromSamples(now_ - member.received.end);
}

double ReceivedConstellation::fade(const Member& member) const {
    const double lasts =
        kFadeMembers * static_cast<double>(std::max<SampleTime>(member.received.samples, 1));
    return std::exp(-static_cast<double>(std::max<SampleTime>(now_ - member.received.end, 0)) /
                    lasts);
}

double ReceivedConstellation::risenBy(const Member& member) const {
    return std::clamp(secondsFromSamples(now_ - member.shown_from) / kRiseSeconds, 0.0, 1.0);
}

double ReceivedConstellation::strength(const Member& member) const {
    return risenBy(member) * fade(member);
}

}  // namespace ultra::app
