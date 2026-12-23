#include "rate/finish_time.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <vector>

namespace ultra::rate {

namespace {

// Past this many windows a transfer runs at its steady rate: the turns are counted for the rest.
constexpr std::size_t kCountedWindows = 3;

// The chance that k frames fail, k = 0..n, after one more with its own chance `fails`.
void addFrame(std::vector<double>& chance, double fails) {
    chance.push_back(0.0);
    for (std::size_t k = chance.size(); k-- > 0;)
        chance[k] = chance[k] * (1.0 - fails) + (k > 0 ? chance[k - 1] * fails : 0.0);
}

// left[f][h]: the expected seconds from f fresh and h held frames.
using Left = std::vector<std::vector<double>>;

// The same from one state whose next burst repeats its first `repeats` frames (link.md, The tail).
double afterBurst(const RungTurns& rung, const Left& left, FramesOwed owed, std::size_t repeats) {
    const std::size_t again = std::min(owed.held, rung.window);
    const std::size_t first = std::min(owed.fresh, rung.window - again);
    std::vector<double> chance{1.0};
    for (std::size_t i = 0; i < again + first; ++i) {
        const double fails = i < again ? rung.another_fails : rung.first_fails;
        addFrame(chance, i < repeats ? fails * rung.another_fails : fails);
    }
    double seconds = rung.overhead_s + static_cast<double>(again + first + repeats) * rung.member_s;
    // Without a fresh frame sent, all of them failing is this state again.
    const std::size_t outcomes = first == 0 ? again : chance.size();
    for (std::size_t failed = 0; failed < outcomes; ++failed)
        seconds += chance[failed] * left[owed.fresh - first][owed.held - again + failed];
    return first == 0 ? seconds / (1.0 - chance[again]) : seconds;
}

}  // namespace

double finishSeconds(const RungTurns& rung, FramesOwed owed) {
    assert(rung.window > 0);
    if (owed.fresh + owed.held == 0) return 0.0;
    const bool needs_another = owed.held > 0 || rung.first_fails > 0.0;
    if (needs_another && rung.another_fails >= 1.0) return std::numeric_limits<double>::infinity();

    const double per_frame = rung.member_s + rung.overhead_s / static_cast<double>(rung.window);
    const double resends = needs_another ? 1.0 / (1.0 - rung.another_fails) : 0.0;
    double steady = 0.0;
    const std::size_t counted = kCountedWindows * rung.window;
    if (owed.held > counted) {
        steady += static_cast<double>(owed.held - counted) * resends * per_frame;
        owed.held = counted;
    }
    if (owed.fresh > counted - owed.held) {
        const std::size_t kept = counted - owed.held;
        steady +=
            static_cast<double>(owed.fresh - kept) * (1.0 + rung.first_fails * resends) * per_frame;
        owed.fresh = kept;
    }

    // A turn never adds frames, so each state rests on ones already priced.
    const std::size_t total = owed.fresh + owed.held;
    Left left(owed.fresh + 1, std::vector<double>(total + 1, 0.0));
    for (std::size_t f = 0; f <= owed.fresh; ++f)
        for (std::size_t h = 0; h + f <= total; ++h) {
            const std::size_t due = f + h;
            if (due == 0) continue;
            const FramesOwed state{.fresh = f, .held = h};
            left[f][h] = afterBurst(rung, left, state, 0);
            if (due < rung.window)
                left[f][h] = std::min(
                    left[f][h], afterBurst(rung, left, state, std::min(due, rung.window - due)));
        }
    return steady + left[owed.fresh][owed.held];
}

}  // namespace ultra::rate
