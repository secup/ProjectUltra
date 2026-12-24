#include "app/received_constellation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include "base/units.hpp"
#include "phy/robust_family.hpp"

namespace ultra::app {

namespace {

constexpr std::size_t kSide = ReceivedConstellation::kSide;

// A member fades by e in this many of its own lengths, so a slow band's stay as long, in members,
// as a fast one's.
constexpr double kFadeMembers = 2.0;
// A new member's points come up over this long, not at once.
constexpr double kRiseSeconds = 0.25;
// Below one step of an 8-bit screen nothing is left to show.
constexpr double kFaded = 1.0 / 256.0;
// The narrowest dot's standard deviation, in cells: narrower ones show the grid.
constexpr double kNarrowestKernel = 1.25;
constexpr double kKernelReach = 3.5;  // in standard deviations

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

double nearestErrorPower(const phy::Constellation& ideal, const engine::ReceivedPoint& received) {
    float best = std::numeric_limits<float>::infinity();
    for (const dsp::Complex point : ideal.points)
        best = std::min(best, std::norm(dsp::Complex(received.i, received.q) - point));
    return best;
}

// out += scale * in, a row at a time.
void addScaled(std::span<const float> in, float scale, std::span<float> out) {
    for (std::size_t i = 0; i < out.size(); ++i)
        out[i] += scale * in[i];
}

// Blurs `cells` by a Gaussian of `sigma` cells, one axis after the other.
void blur(std::vector<float>& cells, std::vector<float>& scratch, double sigma) {
    const auto reach =
        std::min(kSide - 1, static_cast<std::size_t>(std::ceil(kKernelReach * sigma)));
    std::vector<float> kernel(reach + 1);
    for (std::size_t d = 0; d <= reach; ++d)
        kernel[d] =
            static_cast<float>(std::exp(-0.5 * std::pow(static_cast<double>(d) / sigma, 2)));
    // Along `step`: 1 blurs the rows, kSide the columns.
    const auto along = [&](std::span<const float> in, std::span<float> out, std::size_t step) {
        std::ranges::fill(out, 0.0F);
        const std::size_t lines = step == 1 ? kSide : 1;
        const std::size_t length = in.size() / lines;
        for (std::size_t line = 0; line < lines; ++line) {
            const auto from = in.subspan(line * length, length);
            const auto to = out.subspan(line * length, length);
            addScaled(from, kernel[0], to);
            for (std::size_t d = 1; d <= reach; ++d) {
                const std::size_t shift = d * step;
                addScaled(from.subspan(shift), kernel[d], to.first(length - shift));
                addScaled(from.first(length - shift), kernel[d], to.subspan(shift));
            }
        }
    };
    along(cells, scratch, 1);
    along(scratch, cells, kSide);
}

}  // namespace

ReceivedConstellation::ReceivedConstellation()
    : newest_(kSide * kSide),
      history_(kSide * kSide),
      shown_(kSide * kSide),
      scratch_(kSide * kSide) {}

void ReceivedConstellation::clear() {
    showing_ = false;
    history_weight_ = 0.0;
    robust_end_ = 0;
    std::ranges::fill(shown_, 0.0F);
}

void ReceivedConstellation::heard(const engine::StationEvent& event) {
    if (event.kind != engine::StationEventKind::FrameHeard ||
        event.frame_kind != rx::RxEventKind::FrameDecoded || !phy::robustModemRow(event.modulation))
        return;
    const SampleTime end = event.evidence.end;
    if (showing_ && latest_.end < end) clear();
    robust_end_ = end;
}

void ReceivedConstellation::add(const engine::MemberPoints& points, SampleTime now) {
    if (points.end <= robust_end_) return;
    if (showing_ && latest_.modulation == points.modulation) {
        foldNewest(now);
    } else {
        ideal_ = phy::constellationOf(points.modulation);
        reach_ = reachOf(ideal_);
        history_weight_ = 0.0;
    }
    latest_ = points;
    showing_ = true;
    newest_from_ = now;
    drawNewest();
}

double ReceivedConstellation::fade(SampleTime since, SampleTime now) const {
    const double lasts =
        kFadeMembers * static_cast<double>(std::max<SampleTime>(latest_.samples, 1));
    return std::exp(-static_cast<double>(std::max<SampleTime>(now - since, 0)) / lasts);
}

double ReceivedConstellation::historyKept(SampleTime now) const {
    return history_weight_ > 0.0 ? fade(history_at_, now) : 0.0;
}

double ReceivedConstellation::newestWeight(SampleTime now) const {
    const double risen = static_cast<double>(now - newest_from_) / (kRiseSeconds * kSampleRateHz);
    return std::clamp(risen, 0.0, 1.0) * fade(latest_.end, now);
}

// The newest member joins the history just as it is shown at `now`, so nothing jumps.
void ReceivedConstellation::foldNewest(SampleTime now) {
    const double kept = historyKept(now);
    const double joins = newestWeight(now);
    for (std::size_t i = 0; i < history_.size(); ++i)
        history_[i] =
            static_cast<float>(kept) * history_[i] + static_cast<float>(joins) * newest_[i];
    history_weight_ = kept * history_weight_ + joins;
    history_at_ = now;
}

void ReceivedConstellation::advance(SampleTime now) {
    if (!showing_) return;
    if (fade(latest_.end, now) < kFaded) {
        clear();
        return;
    }
    const double kept = historyKept(now);
    const double newest = newestWeight(now);
    // The average of a member's worth or more; less than one is what has faded.
    const double members = std::max(1.0, kept * history_weight_ + newest);
    const auto old_share = static_cast<float>(kept / members);
    const auto new_share = static_cast<float>(newest / members);
    for (std::size_t i = 0; i < shown_.size(); ++i)
        shown_[i] = std::min(1.0F, old_share * history_[i] + new_share * newest_[i]);
}

// The kernel's standard deviation: the usual rule for a density from n samples of a round Gaussian
// cloud, its spread times n^(-1/6), n the points an ideal point has on average. The spread is the
// median error's, which the few cells a fade left in noise do not move.
double ReceivedConstellation::kernelCells(std::span<const engine::ReceivedPoint> points) const {
    std::vector<double> errors;
    errors.reserve(points.size());
    for (const engine::ReceivedPoint& point : points)
        errors.push_back(nearestErrorPower(ideal_, point));
    const auto median = errors.begin() + static_cast<std::ptrdiff_t>(errors.size() / 2);
    std::ranges::nth_element(errors, median);
    // A complex Gaussian's error power has its median at ln 2 of its mean, half of it on each axis.
    const double spread = std::sqrt(*median / (2.0 * std::numbers::ln2));
    const double each =
        static_cast<double>(points.size()) / static_cast<double>(ideal_.points.size());
    const double cells_per_unit = static_cast<double>(kSide) / (2.0 * reach_);
    return std::max(kNarrowestKernel,
                    spread * std::pow(std::max(each, 1.0), -1.0 / 6.0) * cells_per_unit);
}

void ReceivedConstellation::drawNewest() {
    std::ranges::fill(newest_, 0.0F);
    const std::span<const engine::ReceivedPoint> points = latest_.points();
    if (points.empty()) return;
    // Cell c's centre stands at c + 1/2; each point is shared among the four centres around it.
    const auto place = [this](float value) {
        return (static_cast<double>(value) / reach_ + 1.0) * 0.5 * static_cast<double>(kSide) - 0.5;
    };
    constexpr double kLast = static_cast<double>(kSide - 1);
    for (const engine::ReceivedPoint& point : points) {
        const double x = place(point.i);
        const double y = place(-point.q);
        if (!(x >= 0.0 && x < kLast && y >= 0.0 && y < kLast)) continue;
        const auto column = static_cast<std::size_t>(x);
        const auto row = static_cast<std::size_t>(y);
        const auto right = static_cast<float>(x - std::floor(x));
        const auto below = static_cast<float>(y - std::floor(y));
        float* const cell = &newest_[row * kSide + column];
        cell[0] += (1.0F - right) * (1.0F - below);
        cell[1] += right * (1.0F - below);
        cell[kSide] += (1.0F - right) * below;
        cell[kSide + 1] += right * below;
    }
    blur(newest_, scratch_, kernelCells(points));
    const float peak = *std::ranges::max_element(newest_);
    if (!(peak > 0.0F)) return;
    for (float& value : newest_)
        value /= peak;
}

}  // namespace ultra::app
